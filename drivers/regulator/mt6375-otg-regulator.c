// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6375 charger: OTG boost (USB VBUS source) regulator.
 *
 * Only the boost output of the charger block, for Type-C source/host mode.
 * The charger converter is shared between charging (buck) and OTG (boost);
 * a few converter parameters in the protected test-mode registers must be
 * switched along with it.  Register layout and values are taken from the
 * downstream mt6375-charger.c.
 */

#include <linux/bits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define MT6375_REG_TM_PAS_CODE1	0x107
#define MT6375_HM_KEY		0x69
#define MT6375_REG_CHG_TOP1	0x120
#define MT6375_OTG_EN		BIT(2)
#define MT6375_REG_CHG_TOP2	0x121
#define MT6375_REG_CHG_VSYS	0x129
#define MT6375_REG_OTG_V	0x131
#define MT6375_OTG_CV_MASK	0x3f
#define MT6375_REG_OTG_C	0x132
#define MT6375_OTG_CC_MASK	0x07
#define MT6375_REG_CHG_DUMY0	0x135
#define MT6375_REG_CHG_HD_BUCK5	0x140

static const struct {
	u16 reg;
	u8 mask;
	u8 buck;
	u8 boost;
} mt6375_boost_params[] = {
	{ MT6375_REG_CHG_TOP2,		0xc0, 0x01, 0x00 },	/* clock frequency */
	{ MT6375_REG_CHG_DUMY0,		0x03, 0x00, 0x03 },	/* compensation clamp */
	{ MT6375_REG_CHG_HD_BUCK5,	0xc0, 0x01, 0x03 },	/* ramp offset */
	{ MT6375_REG_CHG_VSYS,		0x80, 0x01, 0x00 },	/* bleed discharge */
};

/* called with the regulator lock held, which serialises the test-mode access */
static int mt6375_otg_set_params(struct regmap *regmap, bool boost)
{
	int i, ret, ret2;

	ret = regmap_write(regmap, MT6375_REG_TM_PAS_CODE1, MT6375_HM_KEY);
	for (i = 0; !ret && i < ARRAY_SIZE(mt6375_boost_params); i++) {
		u8 val = boost ? mt6375_boost_params[i].boost : mt6375_boost_params[i].buck;
		u8 mask = mt6375_boost_params[i].mask;

		ret = regmap_update_bits(regmap, mt6375_boost_params[i].reg,
					 mask, val << __ffs(mask));
	}
	ret2 = regmap_write(regmap, MT6375_REG_TM_PAS_CODE1, 0);

	return ret ?: ret2;
}

static int mt6375_otg_enable(struct regulator_dev *rdev)
{
	struct regmap *regmap = rdev_get_regmap(rdev);
	int ret;

	ret = mt6375_otg_set_params(regmap, true);
	if (ret)
		return ret;
	ret = regulator_enable_regmap(rdev);
	if (ret)
		mt6375_otg_set_params(regmap, false);
	return ret;
}

static int mt6375_otg_disable(struct regulator_dev *rdev)
{
	int ret;

	ret = regulator_disable_regmap(rdev);
	if (ret)
		return ret;
	return mt6375_otg_set_params(rdev_get_regmap(rdev), false);
}

static const unsigned int mt6375_otg_cc[] = {
	500000, 700000, 1100000, 1300000, 1800000, 2100000, 2400000,
};

static const struct regulator_ops mt6375_otg_ops = {
	.enable = mt6375_otg_enable,
	.disable = mt6375_otg_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
};

static const struct regulator_desc mt6375_otg_desc = {
	.name = "mt6375-otg-vbus",
	.of_match = "usb-otg-vbus-regulator",
	.ops = &mt6375_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4850000,
	.uV_step = 25000,
	.linear_min_sel = 20,
	.n_voltages = 47,
	.curr_table = mt6375_otg_cc,
	.n_current_limits = ARRAY_SIZE(mt6375_otg_cc),
	.csel_reg = MT6375_REG_OTG_C,
	.csel_mask = MT6375_OTG_CC_MASK,
	.vsel_reg = MT6375_REG_OTG_V,
	.vsel_mask = MT6375_OTG_CV_MASK,
	.enable_reg = MT6375_REG_CHG_TOP1,
	.enable_mask = MT6375_OTG_EN,
};

static int mt6375_otg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = {};
	struct regulator_dev *rdev;

	config.regmap = dev_get_regmap(dev->parent, NULL);
	if (!config.regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	config.dev = dev;
	rdev = devm_regulator_register(dev, &mt6375_otg_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev), "otg regulator\n");

	return 0;
}

static const struct of_device_id mt6375_otg_of_match[] = {
	{ .compatible = "mediatek,mt6375-chg" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6375_otg_of_match);

static struct platform_driver mt6375_otg_driver = {
	.driver = {
		.name = "mt6375-otg",
		.of_match_table = mt6375_otg_of_match,
	},
	.probe = mt6375_otg_probe,
};
module_platform_driver(mt6375_otg_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6375 OTG boost regulator");
MODULE_LICENSE("GPL");
