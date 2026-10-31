// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6363 SPMI PMIC core: interrupt controller and child devices.
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/mfd/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#define MT6363_SWCID			0x0b
#define MT6363_TOP_INT_STATUS1		0x4e
#define MT6363_RCS_INT_DONE		0x41b
#define MT6363_BUCK_TOP_INT_CON0	0x1411
#define MT6363_BUCK_TOP_INT_STATUS0	0x141d

#define MT6363_IRQ_PWRKEY		48
#define MT6363_IRQ_HOMEKEY		49
#define MT6363_IRQ_PWRKEY_R		51
#define MT6363_IRQ_HOMEKEY_R		52

/*
 * Interrupt enable and status registers of the BUCK, LDO, PSC, MISC, HK and
 * BM blocks, in hardware interrupt number order (8 interrupts per register).
 */
static const unsigned int mt6363_irq_con_regs[] = {
	0x1411, 0x1414, 0x1b11, 0x1b14, 0x1b17, 0x1b1a, 0x090f, 0x0912,
	0x0037, 0x003a, 0x0f92, 0x0f95, 0x0c24, 0x0c27, 0x0c2a,
};

static const unsigned int mt6363_irq_status_regs[] = {
	0x141d, 0x141e, 0x1b29, 0x1b2a, 0x1b2b, 0x1b2c, 0x091b, 0x091c,
	0x0043, 0x0044, 0x0f9e, 0x0f9f, 0x0c36, 0x0c37, 0x0c38,
};

/* Eight interrupts of one BUCK or LDO register, the overcurrent interrupts */
#define MT6363_IRQ_REG_LINES(_reg)					\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 0, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 1, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 2, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 3, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 4, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 5, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 6, 8),				\
	REGMAP_IRQ_REG_LINE((_reg) * 8 + 7, 8)

static const struct regmap_irq mt6363_irqs[] = {
	MT6363_IRQ_REG_LINES(0),
	MT6363_IRQ_REG_LINES(1),
	MT6363_IRQ_REG_LINES(2),
	MT6363_IRQ_REG_LINES(3),
	MT6363_IRQ_REG_LINES(4),
	MT6363_IRQ_REG_LINES(5),
	REGMAP_IRQ_REG(MT6363_IRQ_PWRKEY, 6, BIT(0)),
	REGMAP_IRQ_REG(MT6363_IRQ_HOMEKEY, 6, BIT(1)),
	REGMAP_IRQ_REG(MT6363_IRQ_PWRKEY_R, 6, BIT(3)),
	REGMAP_IRQ_REG(MT6363_IRQ_HOMEKEY_R, 6, BIT(4)),
};

static unsigned int mt6363_irq_get_reg(struct regmap_irq_chip_data *data,
				       unsigned int base, int index)
{
	if (base == MT6363_BUCK_TOP_INT_CON0)
		return mt6363_irq_con_regs[index];

	return mt6363_irq_status_regs[index];
}

/* Tell the PMIC that its interrupts were handled, so it can send new ones */
static int mt6363_irq_done(void *irq_drv_data)
{
	return regmap_write(irq_drv_data, MT6363_RCS_INT_DONE, 1);
}

/*
 * After sending an interrupt message the PMIC sends no other one until
 * RCS_INT_DONE is written. A message lost before an interrupt was enabled,
 * as around boot, leaves it waiting with its interrupts latched, and an
 * RCS_INT_DONE written while nothing is pending does not release it.
 * Write it again whenever the enabled interrupts change.
 */
static int mt6363_irq_mask_sync(int index, unsigned int mask_buf_def,
				unsigned int mask_buf, void *irq_drv_data)
{
	int ret;

	ret = regmap_update_bits(irq_drv_data, mt6363_irq_con_regs[index],
				 mask_buf_def, ~mask_buf);
	if (ret || index != ARRAY_SIZE(mt6363_irq_con_regs) - 1)
		return ret;

	return mt6363_irq_done(irq_drv_data);
}

static const struct regmap_irq_chip mt6363_irq_chip = {
	.name = "mt6363",
	.status_base = MT6363_BUCK_TOP_INT_STATUS0,
	.unmask_base = MT6363_BUCK_TOP_INT_CON0,
	.ack_base = MT6363_BUCK_TOP_INT_STATUS0,
	.init_ack_masked = true,
	.num_regs = ARRAY_SIZE(mt6363_irq_status_regs),
	.irqs = mt6363_irqs,
	.num_irqs = ARRAY_SIZE(mt6363_irqs),
	.get_irq_reg = mt6363_irq_get_reg,
	.handle_mask_sync = mt6363_irq_mask_sync,
	.handle_post_irq = mt6363_irq_done,
};

static const struct resource mt6363_keys_resources[] = {
	DEFINE_RES_IRQ_NAMED(MT6363_IRQ_PWRKEY, "powerkey"),
	DEFINE_RES_IRQ_NAMED(MT6363_IRQ_HOMEKEY, "homekey"),
	DEFINE_RES_IRQ_NAMED(MT6363_IRQ_PWRKEY_R, "powerkey_r"),
	DEFINE_RES_IRQ_NAMED(MT6363_IRQ_HOMEKEY_R, "homekey_r"),
};

static const struct mfd_cell mt6363_cells[] = {
	{
		.name = "mt6359-auxadc",
		.of_compatible = "mediatek,mt6363-auxadc",
	}, {
		.name = "mtk-pmic-keys",
		.of_compatible = "mediatek,mt6363-keys",
		.resources = mt6363_keys_resources,
		.num_resources = ARRAY_SIZE(mt6363_keys_resources),
	}, {
		.name = "mt6363-regulator",
		.of_compatible = "mediatek,mt6363-regulator",
	},
};

static const struct regmap_config mt6363_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
};

static int mt6363_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct regmap_irq_chip_data *irq_data;
	struct regmap_irq_chip *chip;
	struct regmap *map;
	unsigned int id, done, top;
	int irq, ret, i;

	irq = of_irq_get(dev->of_node, 0);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to get interrupt\n");

	map = devm_regmap_init_spmi_ext(sdev, &mt6363_regmap_config);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, MT6363_SWCID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");
	if (!id)
		return dev_err_probe(dev, -ENODEV, "invalid chip ID\n");

	chip = devm_kmemdup(dev, &mt6363_irq_chip, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->irq_drv_data = map;

	if (!regmap_read(map, MT6363_RCS_INT_DONE, &done) &&
	    !regmap_read(map, MT6363_TOP_INT_STATUS1, &top))
		dev_info(dev, "interrupt state at probe: RCS done %#x, top %#x\n",
			 done, top);

	/*
	 * Disable and clear all interrupts left enabled by the firmware, then
	 * let the PMIC send interrupt messages again.
	 */
	for (i = 0; i < ARRAY_SIZE(mt6363_irq_con_regs); i++) {
		ret = regmap_write(map, mt6363_irq_con_regs[i], 0);
		if (ret)
			return ret;
		ret = regmap_write(map, mt6363_irq_status_regs[i], 0xff);
		if (ret)
			return ret;
	}
	ret = mt6363_irq_done(map);
	if (ret)
		return ret;

	ret = devm_regmap_add_irq_chip(dev, map, irq, IRQF_ONESHOT, 0, chip,
				       &irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add interrupt chip\n");

	return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, mt6363_cells,
				    ARRAY_SIZE(mt6363_cells), NULL, 0,
				    regmap_irq_get_domain(irq_data));
}

/* A message lost while the system slept would stop all PMIC interrupts */
static int mt6363_resume(struct device *dev)
{
	return mt6363_irq_done(dev_get_regmap(dev, NULL));
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6363_pm_ops, NULL, mt6363_resume);

static const struct of_device_id mt6363_of_match[] = {
	{ .compatible = "mediatek,mt6363" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6363_of_match);

static struct spmi_driver mt6363_driver = {
	.probe = mt6363_probe,
	.driver = {
		.name = "mt6363",
		.of_match_table = mt6363_of_match,
		.pm = pm_sleep_ptr(&mt6363_pm_ops),
	},
};
module_spmi_driver(mt6363_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6363 SPMI PMIC core driver");
MODULE_LICENSE("GPL");
