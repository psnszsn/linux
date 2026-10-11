// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6375 charger/Type-C/fuel-gauge PMIC: I2C core.
 *
 * The chip answers on six I2C addresses (TCPC, PMU, BM, HK1, HK2, TM).  As in
 * the downstream driver they are folded into one regmap with 16-bit register
 * addresses: high byte = bank (address index), low byte = register.  Bank 0xf2
 * is the TCPC "RT2" page, reached with a 2-byte register address on the TCPC
 * client.  The 16 event registers at 0x1d0 (write 1 to clear, masks at 0x1f0)
 * form one interrupt controller for the sub-devices, which are populated from
 * the device tree.
 */

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>

#define MT6375_ADDR_TCPC	0x4e
#define MT6375_ADDR_PMU		0x34
#define MT6375_ADDR_BM		0x1a
#define MT6375_ADDR_HK1		0x4a
#define MT6375_ADDR_HK2		0x64
#define MT6375_ADDR_TM		0x3f

enum {
	MT6375_BANK_TCPC,
	MT6375_BANK_PMU,
	MT6375_BANK_BM,
	MT6375_BANK_HK1,
	MT6375_BANK_HK2,
	MT6375_BANK_TM,
	MT6375_NUM_BANKS
};

#define MT6375_BANK_TCPC_RT2	0xf2
#define MT6375_REG_HK2_END	0x4ff
#define MT6375_REG_RT2_START	0xf200
#define MT6375_REG_RT2_END	0xf2ff

#define MT6375_REG_DEV_INFO	0x100
#define MT6375_VID_MASK		0xf0
#define MT6375_VID		0x70
#define MT6375_REG_EVT0		0x1d0
#define MT6375_REG_MASK0	0x1f0
#define MT6375_NUM_EVT_REGS	16

static const u8 mt6375_addrs[MT6375_NUM_BANKS] = {
	MT6375_ADDR_TCPC, MT6375_ADDR_PMU, MT6375_ADDR_BM,
	MT6375_ADDR_HK1, MT6375_ADDR_HK2, MT6375_ADDR_TM,
};

struct mt6375 {
	struct device *dev;
	struct i2c_client *client[MT6375_NUM_BANKS];
	struct regmap *regmap;
};

static struct i2c_client *mt6375_bank_client(struct mt6375 *ddata, u8 bank)
{
	if (bank == MT6375_BANK_TCPC_RT2)
		return ddata->client[MT6375_BANK_TCPC];
	if (bank >= MT6375_NUM_BANKS)
		return NULL;
	return ddata->client[bank];
}

static int mt6375_regmap_write(void *context, const void *data, size_t count)
{
	struct mt6375 *ddata = context;
	const u8 *buf = data;
	struct i2c_client *client = mt6375_bank_client(ddata, buf[0]);
	int ret;

	if (!client)
		return -EINVAL;

	if (buf[0] == MT6375_BANK_TCPC_RT2) {
		ret = i2c_master_send(client, buf, count);
		if (ret < 0)
			return ret;
		return ret == count ? 0 : -EIO;
	}

	return i2c_smbus_write_i2c_block_data(client, buf[1], count - 2, buf + 2);
}

static int mt6375_regmap_read(void *context, const void *reg_buf, size_t reg_size,
			      void *val_buf, size_t val_size)
{
	struct mt6375 *ddata = context;
	const u8 *reg = reg_buf;
	struct i2c_client *client = mt6375_bank_client(ddata, reg[0]);
	int ret;

	if (!client)
		return -EINVAL;

	if (reg[0] == MT6375_BANK_TCPC_RT2) {
		u8 addr[2] = { reg[0], reg[1] };
		struct i2c_msg msg[2] = {
			{ .addr = client->addr, .flags = client->flags,
			  .len = 2, .buf = addr },
			{ .addr = client->addr, .flags = client->flags | I2C_M_RD,
			  .len = val_size, .buf = val_buf },
		};

		ret = i2c_transfer(client->adapter, msg, 2);
		if (ret < 0)
			return ret;
		return ret == 2 ? 0 : -EIO;
	}

	ret = i2c_smbus_read_i2c_block_data(client, reg[1], val_size, val_buf);
	if (ret < 0)
		return ret;
	return ret == val_size ? 0 : -EIO;
}

static const struct regmap_bus mt6375_regmap_bus = {
	.write = mt6375_regmap_write,
	.read = mt6375_regmap_read,
	.max_raw_read = 16,
	.max_raw_write = 15,
};

static bool mt6375_accessible_reg(struct device *dev, unsigned int reg)
{
	return reg <= MT6375_REG_HK2_END ||
	       (reg >= MT6375_REG_RT2_START && reg <= MT6375_REG_RT2_END);
}

static const struct regmap_config mt6375_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = MT6375_REG_RT2_END,
	.writeable_reg = mt6375_accessible_reg,
	.readable_reg = mt6375_accessible_reg,
};

/* one interrupt per event bit, event n = register n / 8, bit n % 8 */
#define MT6375_EVT_REG(r)						\
	REGMAP_IRQ_REG_LINE((r) * 8 + 0, 8), REGMAP_IRQ_REG_LINE((r) * 8 + 1, 8), \
	REGMAP_IRQ_REG_LINE((r) * 8 + 2, 8), REGMAP_IRQ_REG_LINE((r) * 8 + 3, 8), \
	REGMAP_IRQ_REG_LINE((r) * 8 + 4, 8), REGMAP_IRQ_REG_LINE((r) * 8 + 5, 8), \
	REGMAP_IRQ_REG_LINE((r) * 8 + 6, 8), REGMAP_IRQ_REG_LINE((r) * 8 + 7, 8)

static const struct regmap_irq mt6375_irqs[] = {
	MT6375_EVT_REG(0),  MT6375_EVT_REG(1),  MT6375_EVT_REG(2),  MT6375_EVT_REG(3),
	MT6375_EVT_REG(4),  MT6375_EVT_REG(5),  MT6375_EVT_REG(6),  MT6375_EVT_REG(7),
	MT6375_EVT_REG(8),  MT6375_EVT_REG(9),  MT6375_EVT_REG(10), MT6375_EVT_REG(11),
	MT6375_EVT_REG(12), MT6375_EVT_REG(13), MT6375_EVT_REG(14), MT6375_EVT_REG(15),
};

static const struct regmap_irq_chip mt6375_irq_chip = {
	.name = "mt6375",
	.status_base = MT6375_REG_EVT0,
	.mask_base = MT6375_REG_MASK0,
	.ack_base = MT6375_REG_EVT0,
	.num_regs = MT6375_NUM_EVT_REGS,
	.irqs = mt6375_irqs,
	.num_irqs = ARRAY_SIZE(mt6375_irqs),
};

static int mt6375_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regmap_irq_chip_data *irq_data;
	struct mt6375 *ddata;
	unsigned int val;
	int i, ret;

	ddata = devm_kzalloc(dev, sizeof(*ddata), GFP_KERNEL);
	if (!ddata)
		return -ENOMEM;
	ddata->dev = dev;
	i2c_set_clientdata(client, ddata);

	for (i = 0; i < MT6375_NUM_BANKS; i++) {
		if (i == MT6375_BANK_PMU) {
			ddata->client[i] = client;
			continue;
		}
		ddata->client[i] = devm_i2c_new_dummy_device(dev, client->adapter,
							     mt6375_addrs[i]);
		if (IS_ERR(ddata->client[i]))
			return dev_err_probe(dev, PTR_ERR(ddata->client[i]),
					     "i2c client 0x%02x\n", mt6375_addrs[i]);
	}

	ddata->regmap = devm_regmap_init(dev, &mt6375_regmap_bus, ddata,
					 &mt6375_regmap_config);
	if (IS_ERR(ddata->regmap))
		return dev_err_probe(dev, PTR_ERR(ddata->regmap), "regmap\n");

	ret = regmap_read(ddata->regmap, MT6375_REG_DEV_INFO, &val);
	if (ret)
		return dev_err_probe(dev, ret, "device info\n");
	if ((val & MT6375_VID_MASK) != MT6375_VID)
		return dev_err_probe(dev, -ENODEV, "unknown vendor id 0x%02x\n", val);
	dev_dbg(dev, "MT6375 rev %u\n", val & 0x0f);

	ret = devm_regmap_add_irq_chip(dev, ddata->regmap, client->irq,
				       IRQF_ONESHOT, 0, &mt6375_irq_chip,
				       &irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "irq chip\n");

	return devm_of_platform_populate(dev);
}

static const struct of_device_id mt6375_of_match[] = {
	{ .compatible = "mediatek,mt6375" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6375_of_match);

static struct i2c_driver mt6375_driver = {
	.driver = {
		.name = "mt6375",
		.of_match_table = mt6375_of_match,
	},
	.probe = mt6375_probe,
};
module_i2c_driver(mt6375_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6375 PMIC I2C core");
MODULE_LICENSE("GPL");
