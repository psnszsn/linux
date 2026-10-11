// SPDX-License-Identifier: GPL-2.0-only
/*
 * Senodia ST480MS 3-axis magnetometer
 *
 * Unlike the older ST480 parts (MLX90393-style command protocol), the
 * ST480MS is register mapped: an 8-bit register address, auto-incremented
 * on reads.  No datasheet is available; the map below was worked out on
 * hardware (Unihertz Titan 2 Elite), against a sensor hub firmware driving
 * the same chip:
 *
 *   0x00       status, bit 0 = data ready (cleared when read)
 *   0x01-0x06  X, Y, Z, s16 little endian
 *   0x07       status 2
 *   0x10       mode: 0 = power down, 1 = single measurement (self-clearing),
 *              2-4 = continuous
 *   0x60-0x9f  trim / non-volatile shadow
 *
 * Only polled single measurements are used.  A conversion completes in
 * well under 1 ms.
 */

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <linux/iio/iio.h>

#define ST480_REG_STATUS	0x00
#define  ST480_STATUS_DRDY	BIT(0)
#define ST480_REG_DATA		0x01	/* X, Y, Z: s16 LE */
#define ST480_REG_MODE		0x10
#define  ST480_MODE_OFF		0x00
#define  ST480_MODE_SINGLE	0x01
#define ST480_REG_MAX		0x9f

#define ST480_POLL_US		500
#define ST480_TIMEOUT_US	50000

/*
 * 0.15 uT per LSB (4912 uT range), as reported for this part by the vendor
 * sensor HAL.  IIO uses Gauss: 0.0015 G.
 */
#define ST480_SCALE_UG		1500

struct st480_data {
	struct regmap *regmap;
	struct mutex lock;	/* serialises trigger + readout */
	struct iio_mount_matrix orientation;
};

static const struct regmap_config st480_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ST480_REG_MAX,
};

static int st480_measure(struct st480_data *data, s16 xyz[3])
{
	unsigned int status;
	u8 buf[6];
	int ret, i;

	ret = regmap_write(data->regmap, ST480_REG_MODE, ST480_MODE_SINGLE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(data->regmap, ST480_REG_STATUS, status,
				       status & ST480_STATUS_DRDY,
				       ST480_POLL_US, ST480_TIMEOUT_US);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, ST480_REG_DATA, buf, sizeof(buf));
	if (ret)
		return ret;

	for (i = 0; i < 3; i++)
		xyz[i] = (s16)get_unaligned_le16(&buf[2 * i]);

	return 0;
}

static int st480_read_raw(struct iio_dev *indio_dev,
			  struct iio_chan_spec const *chan,
			  int *val, int *val2, long mask)
{
	struct st480_data *data = iio_priv(indio_dev);
	s16 xyz[3];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		guard(mutex)(&data->lock);
		ret = st480_measure(data, xyz);
		if (ret)
			return ret;
		*val = xyz[chan->address];
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = ST480_SCALE_UG;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static const struct iio_mount_matrix *
st480_get_mount_matrix(const struct iio_dev *indio_dev,
		       const struct iio_chan_spec *chan)
{
	struct st480_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info st480_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, st480_get_mount_matrix),
	{ }
};

#define ST480_CHANNEL(axis, idx) {					\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = idx,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = st480_ext_info,					\
}

static const struct iio_chan_spec st480_channels[] = {
	ST480_CHANNEL(X, 0),
	ST480_CHANNEL(Y, 1),
	ST480_CHANNEL(Z, 2),
};

static const struct iio_info st480_info = {
	.read_raw = st480_read_raw,
};

static int st480_init(struct device *dev, struct st480_data *data)
{
	s16 xyz[3];
	int ret;

	ret = regmap_write(data->regmap, ST480_REG_MODE, ST480_MODE_OFF);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set power-down mode\n");

	/*
	 * No ID register is known: one conversion checks that the part
	 * responds like an ST480MS, and leaves no stale data-ready flag.
	 */
	ret = st480_measure(data, xyz);
	if (ret)
		return dev_err_probe(dev, ret, "initial measurement failed\n");

	return 0;
}

static int st480_probe(struct i2c_client *client)
{
	static const char * const supplies[] = { "vdd", "vddio" };
	struct device *dev = &client->dev;
	struct st480_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	data->regmap = devm_regmap_init_i2c(client, &st480_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to init regmap\n");

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies),
					     supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	ret = st480_init(dev, data);
	if (ret)
		return ret;

	indio_dev->name = "st480ms";
	indio_dev->info = &st480_info;
	indio_dev->channels = st480_channels;
	indio_dev->num_channels = ARRAY_SIZE(st480_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id st480_of_match[] = {
	{ .compatible = "senodia,st480ms" },
	{ }
};
MODULE_DEVICE_TABLE(of, st480_of_match);

static const struct i2c_device_id st480_id[] = {
	{ "st480ms" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st480_id);

static struct i2c_driver st480_driver = {
	.driver = {
		.name = "st480ms",
		.of_match_table = st480_of_match,
	},
	.probe = st480_probe,
	.id_table = st480_id,
};
module_i2c_driver(st480_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("Senodia ST480MS 3-axis magnetometer");
MODULE_LICENSE("GPL");
