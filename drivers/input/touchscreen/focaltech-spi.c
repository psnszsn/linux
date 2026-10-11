// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT3xxx/FT8xxx touchscreen controllers on SPI.
 *
 * The bus framing (register, control byte, 16-bit length, three dummy bytes,
 * CRC-16 over the read data) and the touch record layout follow FocalTech's
 * downstream focaltech_touch driver. The controller runs the firmware stored
 * in its flash; firmware upgrade, gestures and test interfaces are not
 * supported.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define FTS_WRITE_CMD		0x00
#define FTS_DATA_CRC_EN		0x20
#define FTS_READ_CMD		(0x80 | FTS_DATA_CRC_EN)
#define FTS_DUMMY_BYTES		3
#define FTS_HDR_LEN		(4 + FTS_DUMMY_BYTES)
#define FTS_CRC_LEN		2
#define FTS_STATUS_ERR		0xa0	/* rx[3] flags: busy / not ready */
#define FTS_CS_HIGH_US		150
#define FTS_RETRIES		3

#define FTS_REG_TOUCH		0x01
#define FTS_REG_CHIP_ID		0xa3
#define FTS_REG_POWER_MODE	0xa5
#define FTS_POWER_MODE_SLEEP	0x03

#define FTS_MAX_POINTS		10
#define FTS_POINT_LEN		6	/* protocol 0: 12-bit coordinates from byte 2 */
#define FTS_POINT_LEN_V2	8	/* protocol 2: 1/16 px coordinates from byte 4 */
#define FTS_TOUCH_LEN		(4 + FTS_MAX_POINTS * FTS_POINT_LEN_V2)
#define FTS_BUF_LEN		(FTS_HDR_LEN + FTS_TOUCH_LEN + FTS_CRC_LEN)

#define FTS_EVENT_DOWN		0
#define FTS_EVENT_UP		1
#define FTS_EVENT_CONTACT	2
#define FTS_ID_NONE		0x0f

#define FTS_PROTO_DEFAULT	0
#define FTS_PROTO_V2		2

#define FTS_DEFAULT_PRESSURE	0x3f
#define FTS_DEFAULT_AREA	0x09

#define FTS_RESET_DELAY_MS	200	/* firmware boot from flash */

struct fts_spi {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *vdd;
	struct gpio_desc *iovcc;
	struct gpio_desc *reset;
	struct mutex bus_lock;	/* protects tx/rx */
	unsigned int max_touch;
	u8 tx[FTS_BUF_LEN] ____cacheline_aligned;
	u8 rx[FTS_BUF_LEN];
};

static u16 fts_crc16(const u8 *data, size_t len)
{
	u16 crc = 0xffff;
	int i;

	while (len--) {
		crc ^= *data++;
		for (i = 0; i < 8; i++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}

	return crc;
}

static int fts_xfer(struct fts_spi *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = len,
	};
	int ret;

	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	/* minimum chip select high time between two commands */
	fsleep(FTS_CS_HIGH_US);

	return ret;
}

static int fts_read(struct fts_spi *ts, u8 reg, u8 *buf, size_t len)
{
	size_t xlen = FTS_HDR_LEN + len + FTS_CRC_LEN;
	int ret = -EIO, i;

	if (xlen > FTS_BUF_LEN)
		return -EINVAL;

	guard(mutex)(&ts->bus_lock);

	for (i = 0; i < FTS_RETRIES; i++) {
		memset(ts->tx, 0, xlen);
		ts->tx[0] = reg;
		ts->tx[1] = FTS_READ_CMD;
		ts->tx[2] = len >> 8;
		ts->tx[3] = len & 0xff;

		ret = fts_xfer(ts, xlen);
		if (ret)
			continue;
		if (ts->rx[3] & FTS_STATUS_ERR) {
			ret = -EIO;
			continue;
		}
		if (fts_crc16(&ts->rx[FTS_HDR_LEN], len) !=
		    get_unaligned_le16(&ts->rx[FTS_HDR_LEN + len])) {
			ret = -EBADMSG;
			continue;
		}
		memcpy(buf, &ts->rx[FTS_HDR_LEN], len);
		return 0;
	}

	return ret;
}

static int fts_write_reg(struct fts_spi *ts, u8 reg, u8 val)
{
	int ret = -EIO, i;

	guard(mutex)(&ts->bus_lock);

	for (i = 0; i < FTS_RETRIES; i++) {
		memset(ts->tx, 0, FTS_HDR_LEN + 1);
		ts->tx[0] = reg;
		ts->tx[1] = FTS_WRITE_CMD;
		ts->tx[2] = 0;
		ts->tx[3] = 1;			/* one data byte */
		ts->tx[FTS_HDR_LEN] = val;

		ret = fts_xfer(ts, FTS_HDR_LEN + 1);
		if (ret)
			continue;
		if (!(ts->rx[3] & FTS_STATUS_ERR))
			return 0;
		ret = -EIO;
	}

	return ret;
}

static void fts_report_point(struct fts_spi *ts, unsigned int id,
			     unsigned int event, unsigned int x,
			     unsigned int y, unsigned int pressure,
			     unsigned int area)
{
	bool down = event == FTS_EVENT_DOWN || event == FTS_EVENT_CONTACT;

	input_mt_slot(ts->input, id);
	if (!input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down))
		return;

	touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
	input_report_abs(ts->input, ABS_MT_PRESSURE,
			 pressure ?: FTS_DEFAULT_PRESSURE);
	input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
			 area ?: FTS_DEFAULT_AREA);
}

static void fts_report(struct fts_spi *ts, const u8 *buf)
{
	unsigned int i, n, id;
	const u8 *p;

	switch (buf[1] >> 4) {
	case FTS_PROTO_DEFAULT:
		/* every slot up to the first unused ID, releases included */
		for (i = 0; i < ts->max_touch; i++) {
			p = &buf[2 + i * FTS_POINT_LEN];
			id = p[2] >> 4;
			if (id == FTS_ID_NONE)
				break;
			if (id >= ts->max_touch)
				continue;

			fts_report_point(ts, id, p[0] >> 6,
					 ((p[0] & 0x0f) << 8) | p[1],
					 ((p[2] & 0x0f) << 8) | p[3],
					 p[4], p[5]);
		}
		break;

	case FTS_PROTO_V2:
		/* only the listed points, the MT core releases the others */
		n = min_t(unsigned int, buf[1] & 0x0f, ts->max_touch);
		for (i = 0; i < n; i++) {
			p = &buf[4 + i * FTS_POINT_LEN_V2];
			id = p[2] >> 4;
			if (id >= ts->max_touch)
				continue;

			fts_report_point(ts, id, p[0] >> 6,
					 (((p[0] & 0x0f) << 12) | (p[1] << 4) |
					  (p[4] >> 4)) / 16,
					 (((p[2] & 0x0f) << 12) | (p[3] << 4) |
					  (p[4] & 0x0f)) / 16,
					 0, p[5]);
		}
		break;

	default:	/* gesture, pen, proximity, ... */
		return;
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static irqreturn_t fts_irq(int irq, void *data)
{
	struct fts_spi *ts = data;
	u8 buf[FTS_TOUCH_LEN];
	int ret;

	ret = fts_read(ts, FTS_REG_TOUCH, buf, sizeof(buf));
	if (ret) {
		dev_err_ratelimited(&ts->spi->dev, "touch read failed: %d\n",
				    ret);
		return IRQ_HANDLED;
	}

	/* 0xef...: firmware (re)booting; all 0xff: not initialised yet */
	if ((buf[1] == 0xef && buf[2] == 0xef && buf[3] == 0xef) ||
	    (buf[1] == 0xff && buf[2] == 0xff && buf[3] == 0xff))
		return IRQ_HANDLED;

	fts_report(ts, buf);

	return IRQ_HANDLED;
}

static void fts_power_off(void *data)
{
	struct fts_spi *ts = data;

	gpiod_set_value_cansleep(ts->reset, 1);
	gpiod_set_value_cansleep(ts->iovcc, 0);
	regulator_disable(ts->vdd);
}

static int fts_power_on(struct fts_spi *ts)
{
	int ret;

	gpiod_set_value_cansleep(ts->reset, 1);
	ret = regulator_enable(ts->vdd);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ts->iovcc, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(FTS_RESET_DELAY_MS);

	return 0;
}

static int fts_identify(struct fts_spi *ts)
{
	u8 id = 0;
	int ret, i;

	/* the firmware may still be booting: retry for a while */
	for (i = 0; i < 5; i++) {
		ret = fts_read(ts, FTS_REG_CHIP_ID, &id, 1);
		if (!ret && id && id != 0xff && id != 0xef)
			break;
		ret = ret ?: -ENODEV;
		msleep(20);
	}
	if (ret)
		return dev_err_probe(&ts->spi->dev, ret,
				     "no FocalTech controller (chip id 0x%02x)\n",
				     id);

	dev_dbg(&ts->spi->dev, "chip id 0x%02x\n", id);

	return 0;
}

static int fts_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fts_spi *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	spi_set_drvdata(spi, ts);

	ret = devm_mutex_init(dev, &ts->bus_lock);
	if (ret)
		return ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "SPI setup failed\n");

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd),
				     "failed to get vdd supply\n");

	ts->iovcc = devm_gpiod_get_optional(dev, "iovcc", GPIOD_OUT_LOW);
	if (IS_ERR(ts->iovcc))
		return dev_err_probe(dev, PTR_ERR(ts->iovcc),
				     "failed to get iovcc GPIO\n");

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset),
				     "failed to get reset GPIO\n");

	ret = fts_power_on(ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = devm_add_action_or_reset(dev, fts_power_off, ts);
	if (ret)
		return ret;

	ret = fts_identify(ts);
	if (ret)
		return ret;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "FocalTech SPI touchscreen";
	ts->input->id.bustype = BUS_SPI;

	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 0xff, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 0xff, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ts->max_touch = FTS_MAX_POINTS;
	device_property_read_u32(dev, "focaltech,max-touch-number",
				 &ts->max_touch);
	ts->max_touch = clamp(ts->max_touch, 1U, FTS_MAX_POINTS);

	ret = input_mt_init_slots(ts->input, ts->max_touch,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, fts_irq,
					IRQF_ONESHOT, dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	return 0;
}

static int fts_spi_suspend(struct device *dev)
{
	struct fts_spi *ts = dev_get_drvdata(dev);

	disable_irq(ts->spi->irq);
	fts_write_reg(ts, FTS_REG_POWER_MODE, FTS_POWER_MODE_SLEEP);

	return 0;
}

static int fts_spi_resume(struct device *dev)
{
	struct fts_spi *ts = dev_get_drvdata(dev);

	/* a reset pulse wakes the controller from sleep mode */
	gpiod_set_value_cansleep(ts->reset, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(FTS_RESET_DELAY_MS);
	enable_irq(ts->spi->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fts_spi_pm, fts_spi_suspend, fts_spi_resume);

static const struct of_device_id fts_spi_of_match[] = {
	{ .compatible = "focaltech,fts-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts_spi_of_match);

static const struct spi_device_id fts_spi_ids[] = {
	{ .name = "fts-spi" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fts_spi_ids);

static struct spi_driver fts_spi_driver = {
	.driver = {
		.name = "focaltech-spi",
		.of_match_table = fts_spi_of_match,
		.pm = pm_sleep_ptr(&fts_spi_pm),
	},
	.id_table = fts_spi_ids,
	.probe = fts_spi_probe,
};
module_spi_driver(fts_spi_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("FocalTech SPI touchscreen driver");
MODULE_LICENSE("GPL");
