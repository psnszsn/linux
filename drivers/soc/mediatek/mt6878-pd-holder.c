// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power domain holders for hardware without a kernel driver on the
 * Unihertz Titan 2 Elite (MediaTek MT6878)
 *
 * The camera SMI common (CAM_VCORE) and the video coprocessor parked by
 * the boot loader (MM_PROC) must stay powered while the system runs. A
 * holder keeps its power domain on at runtime and lets it power off once
 * all other devices have suspended in system sleep.
 */

#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>

static int mt6878_pd_holder_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "no power domain\n");

	/* The power domain was powered on when attached. */
	ret = pm_runtime_set_active(dev);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* Hold the domain at runtime, unless user space allows otherwise. */
	pm_runtime_forbid(dev);

	return 0;
}

static const struct dev_pm_ops mt6878_pd_holder_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id mt6878_pd_holder_of_match[] = {
	{ .compatible = "unihertz,titan2elite-cam-smi" },
	{ .compatible = "unihertz,titan2elite-vcp-park" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6878_pd_holder_of_match);

static struct platform_driver mt6878_pd_holder_driver = {
	.probe = mt6878_pd_holder_probe,
	.driver = {
		.name = "mt6878-pd-holder",
		.of_match_table = mt6878_pd_holder_of_match,
		.pm = pm_sleep_ptr(&mt6878_pd_holder_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mt6878_pd_holder_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 power domain holder");
MODULE_LICENSE("GPL");
