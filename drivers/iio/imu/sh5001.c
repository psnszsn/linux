// SPDX-License-Identifier: GPL-2.0-only
/*
 * Senodia SH5001 6-axis IMU (accelerometer + gyroscope), SPI
 *
 * No public datasheet.  The register usage and every value written to the
 * vendor-internal registers come from Senodia's reference driver
 * (SH5001.C/SH5001.h: SH5001_init(), SH5001_O{1,2}_SwitchPowerMode()), as
 * validated on hardware (Unihertz Titan 2 Elite).
 *
 * SPI: 4-wire, read = 0x80 | addr followed by the data (no dummy byte,
 * auto-increment), write = addr followed by the data.  Registers 0x80-0xff
 * are reached through a page register at 0x7f, which is present on both
 * pages: 0x7f = 1 maps 0x80-0xfe onto 0x00-0x7e.  The driver addresses
 * the chip through a regmap range: SH5001_REG(x) for x in 0x00-0xff.
 *
 * Data is read on demand.  Accelerometer and gyroscope run at 110 Hz by
 * default (125 Hz on the "O1" silicon variant), +-16 g and +-2000 dps, the
 * reference driver defaults.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include <linux/iio/iio.h>

/* virtual register address: page = bit 7 of the chip address */
#define SH5001_REG(x)			(0x100 + (x))

#define SH5001_ACC_XL			0x00
#define SH5001_GYRO_XL			0x06
#define SH5001_TEMP_L			0x0c
#define SH5001_CHIP_ID			0x1f
#define SH5001_CHIP_ID_VAL		0xa1
#define SH5001_ACC_CONF0		0x20
#define SH5001_ACC_CONF1		0x21
#define SH5001_ACC_CONF2		0x22
#define SH5001_GYRO_CONF0		0x23
#define SH5001_GYRO_CONF1		0x24
#define SH5001_GYRO_CONF2		0x25
#define SH5001_TEMP_CONF0		0x28
#define SH5001_TEMP_CONF1		0x29
#define SH5001_TEMP_CONF2		0x2a
#define SH5001_SOFT_RESET		0x2b
#define SH5001_POWER_MODE		0x30
#define SH5001_PAGE			0x7f	/* SPI_REG_ACCESS, physical */
#define SH5001_CF_FLAG			0xc4	/* 0x06: Adjust_Cf still due */
#define SH5001_CVA			0xde
#define SH5001_OSC			0xda	/* bits 2:0 == 7: "O2" variant */

#define SH5001_CONF0_FILTER_EN		BIT(0)
#define SH5001_CONF0_BYPASS_EN		BIT(1)
#define SH5001_CONF1_ODR_MASK		GENMASK(3, 0)
#define SH5001_ACC_RANGE_16G		0x30
#define SH5001_GYRO_RANGE_2000DPS	0x60
#define SH5001_ODR_DEFAULT		3	/* 110 Hz (O2) / 125 Hz (O1) */
#define SH5001_TEMP_ODR_63HZ		0x06
#define SH5001_TEMP_EN			BIT(0)

enum sh5001_sensor {
	SH5001_ACCEL,
	SH5001_GYRO,
};

struct sh5001_data {
	struct device *dev;
	struct regmap *regmap;
	struct iio_mount_matrix orientation;
	/* serializes (re)initialization and configuration changes */
	struct mutex lock;
	bool o1;		/* O1 silicon: 1000/500/250/125 Hz ODR set */
	u8 odr[2];		/* ODR code per sensor */
	int temp_ref;		/* 12-bit room-temperature reference */
};

/* ODR codes 0-3 (Senodia reference driver; the O2 variant runs at 0.88x) */
static const int sh5001_odr_o1[] = { 1000, 500, 250, 125 };
static const int sh5001_odr_o2[] = { 880, 440, 220, 110 };

static const int *sh5001_odr_table(const struct sh5001_data *data)
{
	return data->o1 ? sh5001_odr_o1 : sh5001_odr_o2;
}

static int sh5001_rd(struct sh5001_data *data, unsigned int reg, unsigned int *val)
{
	return regmap_read(data->regmap, SH5001_REG(reg), val);
}

static int sh5001_wr(struct sh5001_data *data, unsigned int reg, unsigned int val)
{
	return regmap_write(data->regmap, SH5001_REG(reg), val);
}

/* (reg & keep) | set, always written like the reference driver does */
static int sh5001_rmw(struct sh5001_data *data, unsigned int reg, u8 keep, u8 set)
{
	return regmap_write_bits(data->regmap, SH5001_REG(reg), (u8)~keep, set);
}

#define SH5001_SEQ(r, v)	{ .reg = SH5001_REG(r), .def = (v) }
#define SH5001_SEQ_D(r, v, ms)	{ .reg = SH5001_REG(r), .def = (v), .delay_us = (ms) * 1000 }

/* SH5001_SoftReset() */
static const struct reg_sequence sh5001_soft_reset_seq[] = {
	SH5001_SEQ(SH5001_SOFT_RESET, 0x01),
	SH5001_SEQ(0x00, 0x73),
};

/* SH5001_DriveStart() */
static const struct reg_sequence sh5001_drive_start_seq[] = {
	SH5001_SEQ_D(SH5001_SOFT_RESET, 0x01, 2),
	SH5001_SEQ_D(SH5001_SOFT_RESET, 0x00, 1),
};

/* SH5001_ADCReset(), followed by a 50 ms wait */
static const struct reg_sequence sh5001_adc_reset_seq[] = {
	SH5001_SEQ(SH5001_POWER_MODE, 0x08),
	SH5001_SEQ(0xd2, 0x00),
	SH5001_SEQ(0xd1, 0x6b),
	SH5001_SEQ_D(0xd5, 0x02, 5),
	SH5001_SEQ_D(0xd1, 0x68, 2),
	SH5001_SEQ(0xd5, 0x00),
	SH5001_SEQ(SH5001_POWER_MODE, 0x00),
};

/* second half of SH5001_CVAReset(), after the 0xde pulse */
static const struct reg_sequence sh5001_cva_reset_seq[] = {
	SH5001_SEQ(0xcd, 0x12),
	SH5001_SEQ(0xce, 0x12),
	SH5001_SEQ_D(0xcf, 0x12, 1),
	SH5001_SEQ(0xcd, 0x02),
	SH5001_SEQ(0xce, 0x02),
	SH5001_SEQ(0xcf, 0x02),
};

/* SH5001_O1_SwitchPowerMode(POWERDOWN) */
static const struct reg_sequence sh5001_o1_power_down_seq[] = {
	SH5001_SEQ(0x30, 0x08), SH5001_SEQ(0x20, 0xa1), SH5001_SEQ(0x2b, 0x01),
	SH5001_SEQ(0xbd, 0x0e), SH5001_SEQ(0xd9, 0x98), SH5001_SEQ(0xd1, 0x6b),
	SH5001_SEQ(0xd4, 0xf1), SH5001_SEQ(0xd5, 0xfe), SH5001_SEQ(0xd6, 0xff),
	SH5001_SEQ(0xd7, 0xfc), SH5001_SEQ(0xd8, 0xe2),
};

/* SH5001_O2_SwitchPowerMode(POWERDOWN) */
static const struct reg_sequence sh5001_o2_power_down_seq[] = {
	SH5001_SEQ(0x20, 0xa5), SH5001_SEQ(0x30, 0x08), SH5001_SEQ(0x2b, 0x01),
	SH5001_SEQ(0xbd, 0x0e), SH5001_SEQ(0xd1, 0x6b), SH5001_SEQ(0xd4, 0xf1),
	SH5001_SEQ(0xd5, 0xfe), SH5001_SEQ(0xd6, 0xff), SH5001_SEQ(0xd7, 0xfc),
	SH5001_SEQ(0xd8, 0xe2), SH5001_SEQ(0xd9, 0x98), SH5001_SEQ(0x69, 0x0c),
	SH5001_SEQ(0x74, 0x0c), SH5001_SEQ(0x80, 0x0c),
};

/* SH5001_CVAReset() */
static int sh5001_cva_reset(struct sh5001_data *data)
{
	unsigned int de;
	int ret;

	ret = sh5001_rd(data, SH5001_CVA, &de);
	if (ret)
		return ret;

	ret = sh5001_wr(data, SH5001_CVA, de & 0xc7);
	if (ret)
		return ret;
	fsleep(5000);
	ret = sh5001_wr(data, SH5001_CVA, de | 0x38);
	if (ret)
		return ret;
	fsleep(5000);
	ret = sh5001_wr(data, SH5001_CVA, de);
	if (ret)
		return ret;
	fsleep(5000);

	return regmap_multi_reg_write(data->regmap, sh5001_cva_reset_seq,
				      ARRAY_SIZE(sh5001_cva_reset_seq));
}

/* SH5001_OSC_FREQ(): detect the silicon variant */
static int sh5001_osc_freq(struct sh5001_data *data)
{
	unsigned int val;
	int ret;

	ret = sh5001_rd(data, SH5001_OSC, &val);
	if (ret)
		return ret;

	data->o1 = (val & 0x07) != 0x07;
	if (data->o1)
		return sh5001_wr(data, SH5001_OSC, val | 0x07);

	return 0;
}

/*
 * SH5001_Adjust_Cf(): one-time rescaling of six trim words, flagged by
 * 0xc4 = 0x06 (0x04 once applied).  The reference driver scales in floating
 * point and truncates; this is the same computation in integers.
 */
static int sh5001_adjust_cf(struct sh5001_data *data)
{
	static const u8 regs[15] = {
		0x8c, 0x8d, 0x8e, 0x8f, 0x98, 0x99, 0x9a, 0x9b,
		0xa4, 0xa5, 0xa6, 0xa7, 0xc4, 0xc5, 0xc6,
	};
	static const int mul[6] = { 1693, 588, 1693, 585, 1679, 590 };
	static const int add[6] = { 0, -91000, 0, -313000, 0, -143000 };
	unsigned int val;
	u8 buf[15];
	int i, ret;

	ret = sh5001_rd(data, SH5001_CF_FLAG, &val);
	if (ret)
		return ret;
	if (val != 0x06)
		return 0;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = sh5001_rd(data, regs[i], &val);
		if (ret)
			return ret;
		buf[i] = val;
	}

	for (i = 0; i < 6; i++) {
		s16 od = get_unaligned_le16(&buf[2 * i]);
		u16 nd = (od * mul[i] + add[i]) / 1000;

		put_unaligned_le16(nd, &buf[2 * i]);
	}
	memset(&buf[12], 0x04, 3);

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = sh5001_wr(data, regs[i], buf[i]);
		if (ret)
			return ret;
	}

	return 0;
}

/* SH5001_SoftReset(); the page register is re-read on every access (no cache) */
static int sh5001_soft_reset(struct sh5001_data *data)
{
	unsigned int val;
	int ret;

	ret = regmap_multi_reg_write(data->regmap, sh5001_soft_reset_seq,
				     ARRAY_SIZE(sh5001_soft_reset_seq));
	if (ret)
		return ret;
	msleep(50);

	/* a CS edge to re-latch the SPI interface after the reset */
	return sh5001_rd(data, SH5001_CHIP_ID, &val);
}

/* SH5001_init() with the configured ODRs */
static int sh5001_init(struct sh5001_data *data)
{
	unsigned int val;
	u8 tref[2];
	int ret;

	ret = sh5001_soft_reset(data);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(data->regmap, sh5001_drive_start_seq,
				     ARRAY_SIZE(sh5001_drive_start_seq));
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(data->regmap, sh5001_adc_reset_seq,
				     ARRAY_SIZE(sh5001_adc_reset_seq));
	if (ret)
		return ret;
	msleep(50);

	ret = sh5001_cva_reset(data);
	if (ret)
		return ret;
	msleep(200);

	ret = sh5001_osc_freq(data);
	if (ret)
		return ret;

	/* SH5001_Acc_Config(): ODR, +-16 g, LPF ODR x 0.40, filter + bypass */
	ret = sh5001_rmw(data, SH5001_ACC_CONF0, 0xfc,
			 SH5001_CONF0_FILTER_EN | SH5001_CONF0_BYPASS_EN) ?:
	      sh5001_rmw(data, SH5001_ACC_CONF1, 0x80,
			 data->odr[SH5001_ACCEL] | SH5001_ACC_RANGE_16G) ?:
	      sh5001_rmw(data, SH5001_ACC_CONF2, 0xf0, 0x00);
	if (ret)
		return ret;

	/* SH5001_Gyro_Config(): ODR, +-2000 dps, LPF ODR x 0.40, filter + bypass */
	ret = sh5001_rmw(data, SH5001_GYRO_CONF0, 0x7c,
			 SH5001_CONF0_FILTER_EN | SH5001_CONF0_BYPASS_EN) ?:
	      sh5001_rmw(data, SH5001_GYRO_CONF1, 0x80,
			 data->odr[SH5001_GYRO] | SH5001_GYRO_RANGE_2000DPS) ?:
	      sh5001_rmw(data, SH5001_GYRO_CONF2, 0xf0, 0x00);
	if (ret)
		return ret;

	/* SH5001_IMU_Data_Stablize(): toggle the filter enables */
	ret = sh5001_rd(data, SH5001_ACC_CONF0, &val);
	if (ret)
		return ret;
	val &= ~SH5001_CONF0_FILTER_EN;
	ret = sh5001_wr(data, SH5001_ACC_CONF0, val) ?:
	      sh5001_wr(data, SH5001_ACC_CONF0, val | SH5001_CONF0_FILTER_EN);
	if (ret)
		return ret;

	ret = sh5001_rd(data, SH5001_GYRO_CONF0, &val);
	if (ret)
		return ret;
	val &= ~SH5001_CONF0_FILTER_EN;
	ret = sh5001_wr(data, SH5001_GYRO_CONF0, val) ?:
	      sh5001_wr(data, SH5001_GYRO_CONF0, val | SH5001_CONF0_FILTER_EN);
	if (ret)
		return ret;

	/* SH5001_Temp_Config(): 63 Hz, enabled */
	ret = sh5001_rmw(data, SH5001_TEMP_CONF0, 0xf8,
			 SH5001_TEMP_ODR_63HZ | SH5001_TEMP_EN);
	if (ret)
		return ret;

	ret = sh5001_adjust_cf(data);
	if (ret)
		return ret;

	/* let the filters produce the first samples */
	msleep(100);

	ret = regmap_bulk_read(data->regmap, SH5001_REG(SH5001_TEMP_CONF1),
			       tref, sizeof(tref));
	if (ret)
		return ret;
	data->temp_ref = (tref[1] & 0x0f) << 8 | tref[0];

	return 0;
}

static int sh5001_power_down(struct sh5001_data *data)
{
	if (data->o1)
		return regmap_multi_reg_write(data->regmap, sh5001_o1_power_down_seq,
					      ARRAY_SIZE(sh5001_o1_power_down_seq));

	return regmap_multi_reg_write(data->regmap, sh5001_o2_power_down_seq,
				      ARRAY_SIZE(sh5001_o2_power_down_seq));
}

static const struct iio_mount_matrix *
sh5001_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct sh5001_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info sh5001_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, sh5001_get_mount_matrix),
	{ }
};

#define SH5001_IMU_CHANNEL(_type, _axis, _addr) {			\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.address = _addr,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |		\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_type_available =				\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.ext_info = sh5001_ext_info,					\
}

static const struct iio_chan_spec sh5001_channels[] = {
	SH5001_IMU_CHANNEL(IIO_ACCEL, X, SH5001_ACC_XL),
	SH5001_IMU_CHANNEL(IIO_ACCEL, Y, SH5001_ACC_XL + 2),
	SH5001_IMU_CHANNEL(IIO_ACCEL, Z, SH5001_ACC_XL + 4),
	SH5001_IMU_CHANNEL(IIO_ANGL_VEL, X, SH5001_GYRO_XL),
	SH5001_IMU_CHANNEL(IIO_ANGL_VEL, Y, SH5001_GYRO_XL + 2),
	SH5001_IMU_CHANNEL(IIO_ANGL_VEL, Z, SH5001_GYRO_XL + 4),
	{
		.type = IIO_TEMP,
		.address = SH5001_TEMP_L,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_OFFSET),
	},
};

static int sh5001_read_sample(struct sh5001_data *data,
			      const struct iio_chan_spec *chan, int *val)
{
	__le16 raw;
	int ret;

	ret = pm_runtime_resume_and_get(data->dev);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, SH5001_REG(chan->address),
			       &raw, sizeof(raw));
	pm_runtime_put_autosuspend(data->dev);
	if (ret)
		return ret;

	if (chan->type == IIO_TEMP)
		*val = le16_to_cpu(raw) & 0x0fff;
	else
		*val = (s16)le16_to_cpu(raw);

	return IIO_VAL_INT;
}

static int sh5001_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan,
			   int *val, int *val2, long mask)
{
	struct sh5001_data *data = iio_priv(indio_dev);
	enum sh5001_sensor s = chan->type == IIO_ACCEL ? SH5001_ACCEL : SH5001_GYRO;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		return sh5001_read_sample(data, chan, val);
	case IIO_CHAN_INFO_SCALE:
		switch (chan->type) {
		case IIO_ACCEL:
			/* +-16 g: 2048 LSB/g, in m/s^2 */
			*val = 0;
			*val2 = 4788403;
			return IIO_VAL_INT_PLUS_NANO;
		case IIO_ANGL_VEL:
			/* +-2000 dps: 16.384 LSB/dps, in rad/s */
			*val = 0;
			*val2 = 1065264;
			return IIO_VAL_INT_PLUS_NANO;
		case IIO_TEMP:
			/* 14 LSB/degree C, in milli degrees C */
			*val = 1000;
			*val2 = 14;
			return IIO_VAL_FRACTIONAL;
		default:
			return -EINVAL;
		}
	case IIO_CHAN_INFO_OFFSET: {
		/* T = (raw - ref) / 14 + 25 */
		guard(mutex)(&data->lock);
		*val = 25 * 14 - data->temp_ref;
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SAMP_FREQ: {
		guard(mutex)(&data->lock);
		*val = sh5001_odr_table(data)[data->odr[s]];
		return IIO_VAL_INT;
	}
	default:
		return -EINVAL;
	}
}

static int sh5001_read_avail(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan,
			     const int **vals, int *type, int *length,
			     long mask)
{
	struct sh5001_data *data = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = sh5001_odr_table(data);
		*length = ARRAY_SIZE(sh5001_odr_o2);
		*type = IIO_VAL_INT;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static int sh5001_write_raw(struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan,
			    int val, int val2, long mask)
{
	struct sh5001_data *data = iio_priv(indio_dev);
	enum sh5001_sensor s = chan->type == IIO_ACCEL ? SH5001_ACCEL : SH5001_GYRO;
	unsigned int reg = s == SH5001_ACCEL ? SH5001_ACC_CONF1 : SH5001_GYRO_CONF1;
	const int *odr = sh5001_odr_table(data);
	int i, ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(sh5001_odr_o2); i++)
		if (odr[i] == val && val2 == 0)
			break;
	if (i == ARRAY_SIZE(sh5001_odr_o2))
		return -EINVAL;

	ret = pm_runtime_resume_and_get(data->dev);
	if (ret)
		return ret;

	scoped_guard(mutex, &data->lock) {
		ret = regmap_update_bits(data->regmap, SH5001_REG(reg),
					 SH5001_CONF1_ODR_MASK, i);
		if (!ret)
			data->odr[s] = i;
	}

	pm_runtime_put_autosuspend(data->dev);

	return ret;
}

static const struct iio_info sh5001_info = {
	.read_raw = sh5001_read_raw,
	.read_avail = sh5001_read_avail,
	.write_raw = sh5001_write_raw,
};

static bool sh5001_reg_access(struct device *dev, unsigned int reg)
{
	return reg == SH5001_PAGE || reg >= SH5001_REG(0);
}

static const struct regmap_range_cfg sh5001_ranges[] = {
	{
		.range_min = SH5001_REG(0x00),
		.range_max = SH5001_REG(0xff),
		.selector_reg = SH5001_PAGE,
		.selector_mask = 0x01,
		.selector_shift = 0,
		.window_start = 0x00,
		.window_len = 0x80,
	},
};

static const struct regmap_config sh5001_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SH5001_REG(0xff),
	.readable_reg = sh5001_reg_access,
	.writeable_reg = sh5001_reg_access,
	.ranges = sh5001_ranges,
	.num_ranges = ARRAY_SIZE(sh5001_ranges),
	.read_flag_mask = 0x80,
	.cache_type = REGCACHE_NONE,
};

static void sh5001_power_down_action(void *arg)
{
	struct sh5001_data *data = arg;

	sh5001_power_down(data);
}

static int sh5001_probe(struct spi_device *spi)
{
	static const char * const supplies[] = { "vdd", "vddio" };
	struct device *dev = &spi->dev;
	struct iio_dev *indio_dev;
	struct sh5001_data *data;
	unsigned int val;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	spi_set_drvdata(spi, indio_dev);
	data = iio_priv(indio_dev);
	data->dev = dev;
	data->odr[SH5001_ACCEL] = SH5001_ODR_DEFAULT;
	data->odr[SH5001_GYRO] = SH5001_ODR_DEFAULT;

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies), supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	data->regmap = devm_regmap_init_spi(spi, &sh5001_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to init regmap\n");

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	/*
	 * The first CS edge switches the chip to SPI; only then does the page
	 * register read back 0 or 1.  Check it before the first paged access
	 * read-modify-writes it.
	 */
	ret = regmap_read(data->regmap, SH5001_PAGE, &val) ?:
	      regmap_read(data->regmap, SH5001_PAGE, &val);
	if (ret)
		return ret;
	if (val > 1)
		return dev_err_probe(dev, -ENODEV,
				     "page register reads 0x%02x\n", val);

	ret = sh5001_rd(data, SH5001_CHIP_ID, &val);
	if (ret)
		return ret;
	if (val != SH5001_CHIP_ID_VAL)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%02x\n", val);

	ret = sh5001_init(data);
	if (ret)
		return dev_err_probe(dev, ret, "initialization failed\n");

	ret = devm_add_action_or_reset(dev, sh5001_power_down_action, data);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 5000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_set_active_enabled(dev);
	if (ret)
		return ret;

	indio_dev->name = "sh5001";
	indio_dev->info = &sh5001_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = sh5001_channels;
	indio_dev->num_channels = ARRAY_SIZE(sh5001_channels);

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return ret;

	/* powered down again once idle for the autosuspend delay */
	pm_runtime_mark_last_busy(dev);
	pm_request_autosuspend(dev);

	return 0;
}

static int sh5001_runtime_suspend(struct device *dev)
{
	struct sh5001_data *data = iio_priv(dev_get_drvdata(dev));

	guard(mutex)(&data->lock);

	return sh5001_power_down(data);
}

static int sh5001_runtime_resume(struct device *dev)
{
	struct sh5001_data *data = iio_priv(dev_get_drvdata(dev));

	guard(mutex)(&data->lock);

	return sh5001_init(data);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sh5001_pm_ops, sh5001_runtime_suspend,
				 sh5001_runtime_resume, NULL);

static const struct of_device_id sh5001_of_match[] = {
	{ .compatible = "senodia,sh5001" },
	{ }
};
MODULE_DEVICE_TABLE(of, sh5001_of_match);

static const struct spi_device_id sh5001_spi_id[] = {
	{ "sh5001" },
	{ }
};
MODULE_DEVICE_TABLE(spi, sh5001_spi_id);

static struct spi_driver sh5001_driver = {
	.driver = {
		.name = "sh5001",
		.of_match_table = sh5001_of_match,
		.pm = pm_ptr(&sh5001_pm_ops),
	},
	.probe = sh5001_probe,
	.id_table = sh5001_spi_id,
};
module_spi_driver(sh5001_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("Senodia SH5001 6-axis IMU driver");
MODULE_LICENSE("GPL");
