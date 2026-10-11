// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * GlobalMEMS GMP102 barometric pressure and temperature sensor
 *
 * Polled one-shot measurements over I2C (7-bit address 0x6c, or 0x6d with
 * SA0 high).  The chip returns a calibrated temperature and a raw pressure
 * ADC code; the pressure is compensated in the driver with the nine
 * coefficients stored in the calibration registers 0xaa..0xbb.
 *
 * Register map and initialisation sequence: GMP102 datasheet V1.3.
 * Compensation: fixed-point (s64) port of gmp102_compensation_fixed_point_s64()
 * from the GlobalMEMS reference code (GPL-2.0-or-later),
 * https://github.com/GlobalMEMS/GMP102-Ref-Code
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <linux/iio/iio.h>

#define GMP102_REG_RESET	0x00
#define  GMP102_RESET_SOFT	0x24	/* both RST bits */
#define GMP102_REG_PID		0x01
#define  GMP102_PID		0x02
#define GMP102_REG_STATUS	0x02
#define  GMP102_STATUS_DRDY	BIT(0)
#define GMP102_REG_PRESS	0x06	/* 24-bit big endian, 2's complement */
#define GMP102_REG_TEMP		0x09	/* 16-bit big endian, 256 LSB/degC */
#define GMP102_REG_CMD		0x30
#define  GMP102_CMD_T_FORCED	0x08
#define  GMP102_CMD_P_FORCED	0x09
#define GMP102_REG_CONFIG1	0xa5
#define  GMP102_CONFIG1_RAW	BIT(1)
#define GMP102_REG_CONFIG2	0xa6
#define  GMP102_CONFIG2_OSR	GENMASK(2, 0)
#define GMP102_REG_CALIB	0xaa
#define GMP102_CALIB_LEN	18
#define GMP102_CALIB_CLEAR_LEN	4	/* 0xaa..0xad are cleared after readout */
#define GMP102_REG_MAX		0xbb

/*
 * Pressure OSR 16384 (21.7 ms conversion, ~19.4 effective bits).
 */
#define GMP102_P_OSR_16384	0x6
#define GMP102_P_CONV_US	21700

#define GMP102_DRDY_POLL_US	2000
#define GMP102_DRDY_TIMEOUT_US	200000
#define GMP102_RESET_WAIT_MS	100

#define GMP102_NUM_COEFFS	(GMP102_CALIB_LEN / 2)

struct gmp102_data {
	struct regmap *regmap;
	struct mutex lock;	/* serialises measurement sequences */
	s16 coef[GMP102_NUM_COEFFS];
	u8 pow[GMP102_NUM_COEFFS];
};

static bool gmp102_is_writeable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case GMP102_REG_RESET:
	case GMP102_REG_CMD:
	case GMP102_REG_CONFIG1:
	case GMP102_REG_CONFIG2:
	case GMP102_REG_CALIB ... GMP102_REG_CALIB + GMP102_CALIB_CLEAR_LEN - 1:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config gmp102_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = GMP102_REG_MAX,
	.writeable_reg = gmp102_is_writeable,
	.cache_type = REGCACHE_NONE,
};

static s64 gmp102_div_round(s64 v, s64 d)
{
	return div64_s64(v + d / 2, d);
}

static s64 gmp102_shr_round(s64 v, unsigned int s)
{
	return (v + (1LL << (s - 1))) >> s;
}

/*
 * P = b0 + b1*T + b2*T^2 + b3*P + b4*P*T + b5*P*T^2 + b6*P^2 + b7*P^2*T
 *     + b8*P^2*T^2
 * with T the calibrated temperature code (256/degC), P the raw pressure
 * code and bi = coef[i] * 10^pow[i] * {1, 1e-5, 1e-10, 1e-5, 1e-10, 1e-15,
 * 1e-12, 1e-17, 1e-21}[i].  The result is in units of 0.1 Pa.
 */
static s64 gmp102_compensate(const struct gmp102_data *data, s16 t_code,
			     s32 p_code)
{
	static const s64 scale[] = { 1, 10, 100, 1000 };
	const s16 *c = data->coef;
	const u8 *pw = data->pow;
	s64 t = t_code, p = p_code, tmp, val;

	val = (s64)c[0] * scale[pw[0]] * 10;

	tmp = t * c[1] * scale[pw[1]];
	val += gmp102_div_round(tmp, 10000);

	tmp = t * c[2] * t * scale[pw[2]];
	val += gmp102_div_round(tmp, 1000000000);

	tmp = p * c[3] * scale[pw[3]];
	val += gmp102_div_round(tmp, 10000);

	tmp = p * c[4] * t * scale[pw[4]];
	val += gmp102_div_round(tmp, 1000000000);

	tmp = p * c[5] * t;
	tmp = gmp102_shr_round(tmp, 10) * t;
	tmp = gmp102_shr_round(tmp, 10) * scale[pw[5]];
	val += gmp102_div_round(tmp, 95367432);

	tmp = p * c[6] * p;
	tmp = gmp102_shr_round(tmp, 7) * scale[pw[6]];
	val += gmp102_div_round(tmp, 781250000);

	tmp = p * c[7] * p;
	tmp = gmp102_shr_round(tmp, 10) * t;
	tmp = gmp102_shr_round(tmp, 10) * scale[pw[7]];
	val += gmp102_div_round(tmp, 9536743164LL);

	tmp = p * c[8] * p;
	tmp = gmp102_shr_round(tmp, 9) * gmp102_shr_round(t, 1);
	tmp = gmp102_shr_round(tmp, 12) * gmp102_shr_round(t, 3);
	tmp = gmp102_shr_round(tmp, 7) * scale[pw[8]];
	val += gmp102_div_round(tmp, 23283064365LL);

	return val;
}

static int gmp102_measure(struct gmp102_data *data, bool pressure,
			  u8 *buf, size_t len)
{
	unsigned int status;
	int ret;

	ret = regmap_write(data->regmap, GMP102_REG_CONFIG1,
			   pressure ? GMP102_CONFIG1_RAW : 0);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, GMP102_REG_CMD,
			   pressure ? GMP102_CMD_P_FORCED : GMP102_CMD_T_FORCED);
	if (ret)
		return ret;

	if (pressure)
		fsleep(GMP102_P_CONV_US);

	ret = regmap_read_poll_timeout(data->regmap, GMP102_REG_STATUS, status,
				       status & GMP102_STATUS_DRDY,
				       GMP102_DRDY_POLL_US,
				       GMP102_DRDY_TIMEOUT_US);
	if (ret)
		return ret;

	return regmap_bulk_read(data->regmap,
				pressure ? GMP102_REG_PRESS : GMP102_REG_TEMP,
				buf, len);
}

static int gmp102_read_temp(struct gmp102_data *data, s16 *t_code)
{
	u8 buf[2];
	int ret;

	ret = gmp102_measure(data, false, buf, sizeof(buf));
	if (ret)
		return ret;

	*t_code = (s16)get_unaligned_be16(buf);
	return 0;
}

static int gmp102_read_press(struct gmp102_data *data, s32 *p_code)
{
	u8 buf[3];
	int ret;

	ret = gmp102_measure(data, true, buf, sizeof(buf));
	if (ret)
		return ret;

	*p_code = sign_extend32(get_unaligned_be24(buf), 23);
	return 0;
}

static int gmp102_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct gmp102_data *data = iio_priv(indio_dev);
	s16 t_code;
	s32 p_code;
	s64 p_dpa;
	int ret;

	if (mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;

	guard(mutex)(&data->lock);

	/* The pressure compensation needs a fresh temperature, too. */
	ret = gmp102_read_temp(data, &t_code);
	if (ret)
		return ret;

	switch (chan->type) {
	case IIO_TEMP:
		/* 256 LSB/degC -> millidegrees Celsius */
		*val = t_code * 1000;
		*val2 = 256;
		return IIO_VAL_FRACTIONAL;
	case IIO_PRESSURE:
		ret = gmp102_read_press(data, &p_code);
		if (ret)
			return ret;
		p_dpa = gmp102_compensate(data, t_code, p_code);
		if (p_dpa < 0 || p_dpa > INT_MAX)
			return -ERANGE;
		/* 0.1 Pa -> kPa */
		*val = p_dpa;
		*val2 = 10000;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_chan_spec gmp102_channels[] = {
	{
		.type = IIO_PRESSURE,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
	{
		.type = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
};

static const struct iio_info gmp102_info = {
	.read_raw = gmp102_read_raw,
};

static int gmp102_init(struct device *dev, struct gmp102_data *data)
{
	static const u8 zeros[GMP102_CALIB_CLEAR_LEN];
	u8 calib[GMP102_CALIB_LEN];
	unsigned int pid;
	int i, ret;

	ret = regmap_read(data->regmap, GMP102_REG_PID, &pid);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read PID\n");
	if (pid != GMP102_PID)
		return dev_err_probe(dev, -ENODEV,
				     "unknown PID 0x%02x (expected 0x%02x)\n",
				     pid, GMP102_PID);

	/*
	 * Soft reset reloads the calibration registers, which a previous user
	 * (e.g. a sensor hub firmware) may already have partially cleared.
	 * The chip resets while the command is still being clocked in and
	 * does not acknowledge it, so the write error is ignored: the PID read
	 * below tells whether the chip came back.
	 */
	regmap_write(data->regmap, GMP102_REG_RESET, GMP102_RESET_SOFT);
	msleep(GMP102_RESET_WAIT_MS);

	ret = regmap_read(data->regmap, GMP102_REG_PID, &pid);
	if (ret)
		return dev_err_probe(dev, ret, "no response after reset\n");
	if (pid != GMP102_PID)
		return dev_err_probe(dev, -ENODEV,
				     "PID 0x%02x after reset\n", pid);

	ret = regmap_bulk_read(data->regmap, GMP102_REG_CALIB, calib,
			       sizeof(calib));
	if (ret)
		return dev_err_probe(dev, ret, "failed to read calibration\n");

	if (!memchr_inv(calib, 0, GMP102_CALIB_CLEAR_LEN))
		return dev_err_probe(dev, -EIO,
				     "calibration 0xaa..0xad still zero after reset\n");

	for (i = 0; i < GMP102_NUM_COEFFS; i++) {
		s16 raw = (s16)get_unaligned_be16(&calib[2 * i]);

		data->coef[i] = raw >> 2;
		data->pow[i] = raw & 0x3;
	}

	/* Datasheet init step 3: clear 0xaa..0xad after reading them. */
	ret = regmap_bulk_write(data->regmap, GMP102_REG_CALIB, zeros,
				sizeof(zeros));
	if (ret)
		return dev_err_probe(dev, ret, "calibration setup failed\n");

	ret = regmap_update_bits(data->regmap, GMP102_REG_CONFIG2,
				 GMP102_CONFIG2_OSR,
				 FIELD_PREP(GMP102_CONFIG2_OSR,
					    GMP102_P_OSR_16384));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set OSR\n");

	return 0;
}

static int gmp102_probe(struct i2c_client *client)
{
	static const char * const supplies[] = { "vdd", "vddio" };
	struct device *dev = &client->dev;
	struct gmp102_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	data->regmap = devm_regmap_init_i2c(client, &gmp102_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to init regmap\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies),
					     supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	ret = gmp102_init(dev, data);
	if (ret)
		return ret;

	indio_dev->name = "gmp102";
	indio_dev->info = &gmp102_info;
	indio_dev->channels = gmp102_channels;
	indio_dev->num_channels = ARRAY_SIZE(gmp102_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id gmp102_of_match[] = {
	{ .compatible = "globalmems,gmp102" },
	{ }
};
MODULE_DEVICE_TABLE(of, gmp102_of_match);

static const struct i2c_device_id gmp102_id[] = {
	{ "gmp102" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, gmp102_id);

static struct i2c_driver gmp102_driver = {
	.driver = {
		.name = "gmp102",
		.of_match_table = gmp102_of_match,
	},
	.probe = gmp102_probe,
	.id_table = gmp102_id,
};
module_i2c_driver(gmp102_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("GlobalMEMS GMP102 pressure and temperature sensor");
MODULE_LICENSE("GPL");
