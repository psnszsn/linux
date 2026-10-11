// SPDX-License-Identifier: GPL-2.0
/*
 * Awinic AW36404 single-wire LED driver (keyboard backlight on the Unihertz
 * Titan 2 Elite).
 *
 * Brightness is set by pulse counting on the enable line: hold it low for
 * 3 ms to reset, then give N low/high pulses (6 us each) for level N; the line
 * stays high while lit, low turns the output off.  The mode line is held low.
 * Timings and the 19 levels follow the stock driver.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define AW36404_MAX_LEVEL	19
#define AW36404_RESET_US	3000
#define AW36404_PULSE_US	6

struct aw36404 {
	struct led_classdev cdev;
	struct gpio_desc *en;
	struct gpio_desc *mode;
	struct mutex lock;	/* one pulse train at a time */
};

static int aw36404_brightness_set(struct led_classdev *cdev, enum led_brightness level)
{
	struct aw36404 *aw = container_of(cdev, struct aw36404, cdev);
	unsigned long flags;
	unsigned int i;

	mutex_lock(&aw->lock);
	gpiod_set_value_cansleep(aw->en, 0);
	if (level) {
		fsleep(AW36404_RESET_US);
		/* the chip counts edges: keep the pulse train free of interruptions */
		local_irq_save(flags);
		for (i = 0; i < level; i++) {
			gpiod_set_value(aw->en, 0);
			udelay(AW36404_PULSE_US);
			gpiod_set_value(aw->en, 1);
			udelay(AW36404_PULSE_US);
		}
		local_irq_restore(flags);
	}
	mutex_unlock(&aw->lock);

	return 0;
}

static int aw36404_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct led_init_data init_data = {};
	struct aw36404 *aw;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &aw->lock);
	if (ret)
		return ret;

	aw->en = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(aw->en))
		return dev_err_probe(dev, PTR_ERR(aw->en), "enable gpio\n");
	if (gpiod_cansleep(aw->en))
		return dev_err_probe(dev, -EINVAL, "enable gpio must not sleep\n");

	aw->mode = devm_gpiod_get_optional(dev, "mode", GPIOD_OUT_LOW);
	if (IS_ERR(aw->mode))
		return dev_err_probe(dev, PTR_ERR(aw->mode), "mode gpio\n");

	aw->cdev.max_brightness = AW36404_MAX_LEVEL;
	aw->cdev.brightness_set_blocking = aw36404_brightness_set;
	init_data.fwnode = dev_fwnode(dev);

	return devm_led_classdev_register_ext(dev, &aw->cdev, &init_data);
}

static const struct of_device_id aw36404_of_match[] = {
	{ .compatible = "awinic,aw36404" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw36404_of_match);

static struct platform_driver aw36404_driver = {
	.driver = {
		.name = "leds-aw36404",
		.of_match_table = aw36404_of_match,
	},
	.probe = aw36404_probe,
};
module_platform_driver(aw36404_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("Awinic AW36404 single-wire LED driver");
MODULE_LICENSE("GPL");
