// SPDX-License-Identifier: GPL-2.0
//
// MediaTek MT6369 SPMI PMIC regulator driver
//
// Copyright (c) 2021 MediaTek Inc.

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

/* Buck registers */
#define MT6369_BUCK_TOP_KEY_PROT_LO		0x1421
#define MT6369_RG_BUCK_VBUCK1_EN_ADDR		0x240
#define MT6369_RG_BUCK_VBUCK1_EN_BIT		1
#define MT6369_RG_BUCK_VPA_EN_ADDR		0x243
#define MT6369_RG_BUCK_VPA_EN_BIT		3
#define MT6369_RG_BUCK_VBUCK1_LP_ADDR		0x246
#define MT6369_RG_BUCK_VBUCK1_LP_BIT		1
#define MT6369_RG_BUCK_VPA_LP_ADDR		0x249
#define MT6369_RG_BUCK_VPA_LP_BIT		3
#define MT6369_RG_BUCK_VBUCK1_VOSEL_ADDR	0x24d
#define MT6369_RG_BUCK_VBUCK1_VOSEL_MASK	GENMASK(7, 0)
#define MT6369_RG_BUCK_VPA_VOSEL_ADDR		0x257
#define MT6369_RG_BUCK_VPA_VOSEL_MASK		GENMASK(6, 0)
#define MT6369_RG_VBUCK1_FCCM_ADDR		0x1594
#define MT6369_RG_VBUCK1_FCCM_BIT		0
#define MT6369_RG_VPA_MODESET_ADDR		0x1608
#define MT6369_RG_VPA_MODESET_BIT		1

/* LDO registers: enable and low power bits share one control register */
#define MT6369_RG_LDO_EN_BIT			0
#define MT6369_RG_LDO_LP_BIT			1

#define MT6369_RG_LDO_VSRAM_CORE_VOSEL_ADDR	0x1b3e
#define MT6369_RG_LDO_VDIGRF_VOSEL_ADDR		0x1b3f
#define MT6369_RG_LDO_VSRAM_VOSEL_MASK		GENMASK(6, 0)

#define MT6369_RG_LDO_VIBR_ADDR			0x1bc1
#define MT6369_RG_LDO_VIO28_ADDR		0x1bcf
#define MT6369_RG_LDO_VFP_ADDR			0x1c07
#define MT6369_RG_LDO_VTP_ADDR			0x1c15
#define MT6369_RG_LDO_VUSB_ADDR			0x1c23
#define MT6369_RG_LDO_VAUD28_ADDR		0x1c31
#define MT6369_RG_LDO_VCN33_1_ADDR		0x1c3f
#define MT6369_RG_LDO_VCN33_2_ADDR		0x1c4d
#define MT6369_RG_LDO_VEFUSE_ADDR		0x1c87
#define MT6369_RG_LDO_VMCH_ADDR			0x1c95
#define MT6369_RG_LDO_VMC_ADDR			0x1ca4
#define MT6369_RG_LDO_VANT18_ADDR		0x1cb2
#define MT6369_RG_LDO_VAUX18_ADDR		0x1cc0
#define MT6369_RG_LDO_VSRAM_CORE_ADDR		0x1d07
#define MT6369_RG_LDO_VDIGRF_ADDR		0x1d21

#define MT6369_RG_VAUX18_VOSEL_ADDR		0x1d89
#define MT6369_RG_VUSB_VOSEL_ADDR		0x1d95
#define MT6369_RG_VIBR_VOSEL_ADDR		0x1d99
#define MT6369_RG_VIO28_VOSEL_ADDR		0x1d9d
#define MT6369_RG_VFP_VOSEL_ADDR		0x1da1
#define MT6369_RG_VTP_VOSEL_ADDR		0x1da5
#define MT6369_RG_VMCH_VOSEL_ADDR		0x1da9
#define MT6369_RG_VMC_VOSEL_ADDR		0x1dad
#define MT6369_RG_VCN33_1_VOSEL_ADDR		0x1db1
#define MT6369_RG_VCN33_2_VOSEL_ADDR		0x1db5
#define MT6369_RG_VAUD28_VOSEL_ADDR		0x1db9
#define MT6369_RG_VANT18_VOSEL_ADDR		0x1e09
#define MT6369_RG_VEFUSE_VOSEL_ADDR		0x1e0d
#define MT6369_RG_LDO_VOSEL_MASK		GENMASK(3, 0)

#define MT6369_REGULATOR_MODE_NORMAL	0
#define MT6369_REGULATOR_MODE_FCCM	1
#define MT6369_REGULATOR_MODE_LP	2
#define MT6369_REGULATOR_MODE_ULP	3

#define EN_SET_OFFSET			0x1
#define EN_CLR_OFFSET			0x2

#define MT6369_BUCK_TOP_UNLOCK_VALUE	0x5543

enum {
	MT6369_ID_VBUCK1,
	MT6369_ID_VPA,
	MT6369_ID_VSRAM_CORE,
	MT6369_ID_VDIGRF,
	MT6369_ID_VAUX18,
	MT6369_ID_VUSB,
	MT6369_ID_VIBR,
	MT6369_ID_VIO28,
	MT6369_ID_VFP,
	MT6369_ID_VTP,
	MT6369_ID_VMCH,
	MT6369_ID_VMC,
	MT6369_ID_VCN33_1,
	MT6369_ID_VCN33_2,
	MT6369_ID_VAUD28,
	MT6369_ID_VANT18,
	MT6369_ID_VEFUSE,
};

/**
 * struct mt6369_regulator_info - MT6369 regulator information
 * @desc: Regulator description structure
 * @lp_mode_reg: Low Power mode register (normal/idle)
 * @lp_mode_mask: Low Power mode regulator mask
 * @modeset_reg: AUTO/PWM mode register, bucks only
 * @modeset_mask: AUTO/PWM regulator mask, bucks only
 */
struct mt6369_regulator_info {
	struct regulator_desc desc;
	u16 lp_mode_reg;
	u16 lp_mode_mask;
	u16 modeset_reg;
	u16 modeset_mask;
};

static unsigned int mt6369_map_mode(unsigned int mode)
{
	switch (mode) {
	case MT6369_REGULATOR_MODE_NORMAL:
		return REGULATOR_MODE_NORMAL;
	case MT6369_REGULATOR_MODE_FCCM:
		return REGULATOR_MODE_FAST;
	case MT6369_REGULATOR_MODE_LP:
		return REGULATOR_MODE_IDLE;
	case MT6369_REGULATOR_MODE_ULP:
		return REGULATOR_MODE_STANDBY;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static int mt6369_vreg_enable_setclr(struct regulator_dev *rdev)
{
	return regmap_write(rdev->regmap, rdev->desc->enable_reg + EN_SET_OFFSET,
			    rdev->desc->enable_mask);
}

static int mt6369_vreg_disable_setclr(struct regulator_dev *rdev)
{
	return regmap_write(rdev->regmap, rdev->desc->enable_reg + EN_CLR_OFFSET,
			    rdev->desc->enable_mask);
}

static unsigned int mt6369_regulator_get_mode(struct regulator_dev *rdev)
{
	struct mt6369_regulator_info *info = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	if (info->modeset_reg) {
		ret = regmap_read(rdev->regmap, info->modeset_reg, &val);
		if (ret)
			return REGULATOR_MODE_INVALID;

		if (val & info->modeset_mask)
			return REGULATOR_MODE_FAST;
	}

	ret = regmap_read(rdev->regmap, info->lp_mode_reg, &val);
	if (ret)
		return REGULATOR_MODE_INVALID;

	if (val & info->lp_mode_mask)
		return REGULATOR_MODE_IDLE;

	return REGULATOR_MODE_NORMAL;
}

static int mt6369_buck_unlock(struct regmap *map, bool unlock)
{
	u8 buf[2] = { 0 };

	if (unlock) {
		buf[0] = MT6369_BUCK_TOP_UNLOCK_VALUE & 0xff;
		buf[1] = MT6369_BUCK_TOP_UNLOCK_VALUE >> 8;
	}

	return regmap_bulk_write(map, MT6369_BUCK_TOP_KEY_PROT_LO, buf, sizeof(buf));
}

static int mt6369_set_modeset(struct regulator_dev *rdev, bool fast)
{
	struct mt6369_regulator_info *info = rdev_get_drvdata(rdev);
	int ret;

	ret = mt6369_buck_unlock(rdev->regmap, true);
	if (ret)
		return ret;

	ret = regmap_update_bits(rdev->regmap, info->modeset_reg,
				 info->modeset_mask, fast ? info->modeset_mask : 0);

	mt6369_buck_unlock(rdev->regmap, false);

	return ret;
}

static int mt6369_regulator_set_mode(struct regulator_dev *rdev,
				     unsigned int mode)
{
	struct mt6369_regulator_info *info = rdev_get_drvdata(rdev);
	unsigned int cur_mode;
	int ret;

	switch (mode) {
	case REGULATOR_MODE_FAST:
		if (!info->modeset_reg)
			return -EOPNOTSUPP;

		return mt6369_set_modeset(rdev, true);
	case REGULATOR_MODE_NORMAL:
		cur_mode = mt6369_regulator_get_mode(rdev);
		if (cur_mode == REGULATOR_MODE_FAST)
			return mt6369_set_modeset(rdev, false);

		if (cur_mode == REGULATOR_MODE_IDLE) {
			ret = regmap_clear_bits(rdev->regmap, info->lp_mode_reg,
						info->lp_mode_mask);
			usleep_range(100, 200);
			return ret;
		}

		return 0;
	case REGULATOR_MODE_IDLE:
		return regmap_set_bits(rdev->regmap, info->lp_mode_reg,
				       info->lp_mode_mask);
	default:
		return -EINVAL;
	}
}

static const struct regulator_ops mt6369_buck_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = mt6369_vreg_enable_setclr,
	.disable = mt6369_vreg_disable_setclr,
	.is_enabled = regulator_is_enabled_regmap,
	.set_mode = mt6369_regulator_set_mode,
	.get_mode = mt6369_regulator_get_mode,
};

static const struct regulator_ops mt6369_ldo_linear_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_mode = mt6369_regulator_set_mode,
	.get_mode = mt6369_regulator_get_mode,
};

static const struct regulator_ops mt6369_ldo_table_ops = {
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_mode = mt6369_regulator_set_mode,
	.get_mode = mt6369_regulator_get_mode,
};

#define MT6369_BUCK(match, vreg, min, max, step, mset_reg, mset_bit)	\
[MT6369_ID_##vreg] = {							\
	.desc = {							\
		.name = match,						\
		.of_match = of_match_ptr(match),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.ops = &mt6369_buck_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6369_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = ((max) - (min)) / (step) + 1,		\
		.min_uV = (min),					\
		.uV_step = (step),					\
		.enable_reg = MT6369_RG_BUCK_##vreg##_EN_ADDR,		\
		.enable_mask = BIT(MT6369_RG_BUCK_##vreg##_EN_BIT),	\
		.vsel_reg = MT6369_RG_BUCK_##vreg##_VOSEL_ADDR,		\
		.vsel_mask = MT6369_RG_BUCK_##vreg##_VOSEL_MASK,	\
		.of_map_mode = mt6369_map_mode,				\
	},								\
	.lp_mode_reg = MT6369_RG_BUCK_##vreg##_LP_ADDR,			\
	.lp_mode_mask = BIT(MT6369_RG_BUCK_##vreg##_LP_BIT),		\
	.modeset_reg = (mset_reg),					\
	.modeset_mask = BIT(mset_bit),					\
}

#define MT6369_LDO_LINEAR(match, vreg, min, max, step)			\
[MT6369_ID_##vreg] = {							\
	.desc = {							\
		.name = match,						\
		.of_match = of_match_ptr(match),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.ops = &mt6369_ldo_linear_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6369_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = ((max) - (min)) / (step) + 1,		\
		.min_uV = (min),					\
		.uV_step = (step),					\
		.enable_reg = MT6369_RG_LDO_##vreg##_ADDR,		\
		.enable_mask = BIT(MT6369_RG_LDO_EN_BIT),		\
		.vsel_reg = MT6369_RG_LDO_##vreg##_VOSEL_ADDR,		\
		.vsel_mask = MT6369_RG_LDO_VSRAM_VOSEL_MASK,		\
		.of_map_mode = mt6369_map_mode,				\
	},								\
	.lp_mode_reg = MT6369_RG_LDO_##vreg##_ADDR,			\
	.lp_mode_mask = BIT(MT6369_RG_LDO_LP_BIT),			\
}

#define MT6369_LDO(match, vreg, table)					\
[MT6369_ID_##vreg] = {							\
	.desc = {							\
		.name = match,						\
		.of_match = of_match_ptr(match),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.ops = &mt6369_ldo_table_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6369_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = ARRAY_SIZE(table),			\
		.volt_table = table,					\
		.enable_reg = MT6369_RG_LDO_##vreg##_ADDR,		\
		.enable_mask = BIT(MT6369_RG_LDO_EN_BIT),		\
		.vsel_reg = MT6369_RG_##vreg##_VOSEL_ADDR,		\
		.vsel_mask = MT6369_RG_LDO_VOSEL_MASK,			\
		.of_map_mode = mt6369_map_mode,				\
	},								\
	.lp_mode_reg = MT6369_RG_LDO_##vreg##_ADDR,			\
	.lp_mode_mask = BIT(MT6369_RG_LDO_LP_BIT),			\
}

static const unsigned int ldo_volt_table1[] = {
	1800000, 1900000, 2000000, 2100000, 2200000, 2300000, 2400000, 2500000,
	2600000, 2700000, 2800000, 2900000, 3000000, 3100000, 3200000, 3300000,
};

static const unsigned int ldo_volt_table2[] = {
	1200000, 1300000, 1500000, 1700000, 1800000, 2000000, 2500000, 2600000,
	2700000, 2800000, 2900000, 3000000, 3100000, 3300000, 3400000, 3500000,
};

static const unsigned int ldo_volt_table3[] = {
	600000, 700000, 800000, 900000, 1000000, 1100000, 1200000, 1300000,
	1400000, 1500000, 1600000, 1700000, 1800000, 1900000, 2000000, 2100000,
};

/* The array is indexed by id (MT6369_ID_XXX) */
static const struct mt6369_regulator_info mt6369_regulators[] = {
	MT6369_BUCK("vbuck1", VBUCK1, 0, 1193750, 6250,
		    MT6369_RG_VBUCK1_FCCM_ADDR, MT6369_RG_VBUCK1_FCCM_BIT),
	MT6369_BUCK("vpa", VPA, 500000, 3600000, 50000,
		    MT6369_RG_VPA_MODESET_ADDR, MT6369_RG_VPA_MODESET_BIT),
	MT6369_LDO_LINEAR("vsram-core", VSRAM_CORE, 400000, 1193750, 6250),
	MT6369_LDO_LINEAR("vdigrf", VDIGRF, 400000, 1193750, 6250),
	MT6369_LDO("vaux18", VAUX18, ldo_volt_table1),
	MT6369_LDO("vusb", VUSB, ldo_volt_table2),
	MT6369_LDO("vibr", VIBR, ldo_volt_table2),
	MT6369_LDO("vio28", VIO28, ldo_volt_table2),
	MT6369_LDO("vfp", VFP, ldo_volt_table2),
	MT6369_LDO("vtp", VTP, ldo_volt_table2),
	MT6369_LDO("vmch", VMCH, ldo_volt_table2),
	MT6369_LDO("vmc", VMC, ldo_volt_table2),
	MT6369_LDO("vcn33-1", VCN33_1, ldo_volt_table2),
	MT6369_LDO("vcn33-2", VCN33_2, ldo_volt_table2),
	MT6369_LDO("vaud28", VAUD28, ldo_volt_table1),
	MT6369_LDO("vant18", VANT18, ldo_volt_table3),
	MT6369_LDO("vefuse", VEFUSE, ldo_volt_table2),
};

/*
 * The regmap covers the whole PMIC, including the audio codec block
 * (0x2300..0x26d1) that the codec function uses through this regmap.
 */
static const struct regmap_config mt6369_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x2fff,
	.fast_io = true,
};

static void mt6369_destroy_child(void *data)
{
	of_platform_device_destroy(data, NULL);
}

/*
 * The PMIC has no separate core driver: instantiate its audio codec
 * function here, it shares the regmap of this device.  A failure only
 * costs the codec, so it does not fail the regulators.
 */
static void mt6369_add_codec(struct device *dev)
{
	struct platform_device *pdev;
	struct device_node *np;

	np = of_get_compatible_child(dev->of_node, "mediatek,mt6369-sound");
	if (!np)
		return;

	if (of_device_is_available(np)) {
		pdev = of_platform_device_create(np, NULL, dev);
		if (!pdev)
			dev_warn(dev, "failed to create %pOFn device\n", np);
		else if (devm_add_action_or_reset(dev, mt6369_destroy_child,
						  &pdev->dev))
			dev_warn(dev, "failed to add %pOFn device\n", np);
	}

	of_node_put(np);
}

static int mt6369_regulator_probe(struct spmi_device *sdev)
{
	struct regulator_config config = {};
	struct device *dev = &sdev->dev;
	struct regulator_dev *rdev;
	int i;

	config.regmap = devm_regmap_init_spmi_ext(sdev, &mt6369_regmap_config);
	if (IS_ERR(config.regmap))
		return dev_err_probe(dev, PTR_ERR(config.regmap),
				     "failed to init regmap\n");
	config.dev = dev;

	for (i = 0; i < ARRAY_SIZE(mt6369_regulators); i++) {
		const struct mt6369_regulator_info *info = &mt6369_regulators[i];

		config.driver_data = (void *)info;
		rdev = devm_regulator_register(dev, &info->desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n", info->desc.name);
	}

	mt6369_add_codec(dev);

	return 0;
}

static const struct of_device_id mt6369_regulator_match[] = {
	{ .compatible = "mediatek,mt6369" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6369_regulator_match);

static struct spmi_driver mt6369_regulator_driver = {
	.driver = {
		.name = "mt6369-regulator",
		.of_match_table = mt6369_regulator_match,
	},
	.probe = mt6369_regulator_probe,
};
module_spmi_driver(mt6369_regulator_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("Regulator Driver for MediaTek MT6369 PMIC");
MODULE_LICENSE("GPL");
