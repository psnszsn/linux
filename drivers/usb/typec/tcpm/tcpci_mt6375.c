// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6375 USB Type-C port controller (TCPCI) driver.
 *
 * The vendor register setup follows the downstream tcpc_mt6375.c.  The TCPCI
 * registers sit in bank 0 of the parent MT6375 regmap, so register addresses
 * map 1:1.
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define MT6375_REG_PHYCTRL1	0x80
#define MT6375_REG_PHYCTRL2	0x81
#define MT6375_REG_PHYCTRL3	0x82
#define MT6375_REG_PHYCTRL7	0x86
#define MT6375_REG_VCONCTRL3	0x8c
#define MT6375_REG_SYSCTRL1	0x8f
#define MT6375_AUTOIDLE_EN	BIT(3)
#define MT6375_REG_MTMASK1	0x91
#define MT6375_REG_PHYCTRL9	0xac
#define MT6375_REG_SYSCTRL3	0xb0
#define MT6375_REG_TCPCCTRL1	0xb1
#define MT6375_REG_TCPCCTRL2	0xb2
#define MT6375_REG_TCPCCTRL3	0xb3
#define MT6375_REG_LPWRCTRL5	0xbd
#define MT6375_REG_WATCHDOGCTRL	0xbe
#define MT6375_VBUSDISCHG_OPT	BIT(6)
#define MT6375_REG_HILOCTRL9	0xc8
#define MT6375_REG_SHIELDCTRL1	0xca
#define MT6375_OPEN40MS_EN	BIT(4)

#define MT6375_VENDOR_ID	0x29cf

struct mt6375_priv {
	struct device *dev;
	struct regulator *vbus;
	struct tcpci *tcpci;
	struct tcpci_data tcpci_data;
};

static const struct reg_sequence mt6375_reg_init[] = {
	REG_SEQ(MT6375_REG_SYSCTRL3, 0x01, 1000),	/* software reset */
	REG_SEQ(MT6375_REG_TCPCCTRL1, 0x14, 0),		/* tTCPCFilter 500 us */
	REG_SEQ(MT6375_REG_TCPCCTRL2, 0x00, 0),		/* DRP toggle 51.2 ms */
	REG_SEQ(MT6375_REG_PHYCTRL1, 0x74, 0),
	REG_SEQ(MT6375_REG_PHYCTRL2, 0x3a, 0),
	REG_SEQ(MT6375_REG_PHYCTRL3, 0x82, 0),
	REG_SEQ(MT6375_REG_PHYCTRL7, 0x36, 0),
	REG_SEQ(MT6375_REG_PHYCTRL9, 0x3c, 0),
	REG_SEQ(MT6375_REG_VCONCTRL3, 0x11, 0),		/* VCONN current limit, OVP */
	REG_SEQ(MT6375_REG_LPWRCTRL5, 0x2f, 0),		/* VBUS_VALID debounce */
	REG_SEQ(MT6375_REG_HILOCTRL9, 0xaa, 0),
	REG_SEQ(MT6375_REG_MTMASK1, 0x00, 0),		/* no vendor alerts */
	REG_SEQ(MT6375_REG_SYSCTRL1, 0xb8, 1000),	/* shipping off, autoidle */
};

static int mt6375_tcpc_init(struct tcpci *tcpci, struct tcpci_data *data)
{
	int ret;

	ret = regmap_register_patch(data->regmap, mt6375_reg_init,
				    ARRAY_SIZE(mt6375_reg_init));
	if (ret)
		return ret;

	/* DRP duty: vendor TCPC_NORMAL_RP_DUTY (330/1024) */
	ret = regmap_write(data->regmap, MT6375_REG_TCPCCTRL3, 330 & 0xff);
	if (!ret)
		ret = regmap_write(data->regmap, MT6375_REG_TCPCCTRL3 + 1, 330 >> 8);
	if (ret)
		return ret;

	/*
	 * The software reset leaves "all registers reset" set in FAULT_STATUS.
	 * While any fault bit is set the FAULT alert cannot be cleared, the
	 * alert line never drops and the edge-latched PD event of the MT6375
	 * never fires again.
	 */
	ret = regmap_write(data->regmap, TCPC_FAULT_STATUS, 0xff);
	if (!ret)
		ret = regmap_raw_write(data->regmap, TCPC_ALERT, "\xff\xff", 2);
	if (ret)
		return ret;

	ret = regmap_set_bits(data->regmap, MT6375_REG_SHIELDCTRL1, MT6375_OPEN40MS_EN);
	if (ret)
		return ret;

	return regmap_set_bits(data->regmap, MT6375_REG_WATCHDOGCTRL,
			       MT6375_VBUSDISCHG_OPT);
}

static int mt6375_tcpc_set_vconn(struct tcpci *tcpci, struct tcpci_data *data,
				 bool enable)
{
	return regmap_update_bits(data->regmap, MT6375_REG_SYSCTRL1,
				  MT6375_AUTOIDLE_EN, enable ? 0 : MT6375_AUTOIDLE_EN);
}

static int mt6375_tcpc_set_vbus(struct tcpci *tcpci, struct tcpci_data *data,
				bool source, bool sink)
{
	struct mt6375_priv *priv = container_of(data, struct mt6375_priv, tcpci_data);
	int ret;

	ret = regulator_is_enabled(priv->vbus);
	if (ret < 0)
		return ret;
	if (ret && !source)
		return regulator_disable(priv->vbus);
	if (!ret && source)
		return regulator_enable(priv->vbus);
	return 0;
}

/*
 * The MT6375 turns the TCPC alert into a latched PD_EVT event, which only fires
 * on a new edge: an alert still pending when the handler returns is never
 * signalled again.  Drain until the unmasked alerts are clear (as downstream).
 */
static irqreturn_t mt6375_irq_handler(int irq, void *dev_id)
{
	struct mt6375_priv *priv = dev_id;
	struct regmap *regmap = priv->tcpci_data.regmap;
	__le16 alert, mask;
	int i;

	for (i = 0; i < 16; i++) {
		unsigned int fault;

		/* tcpci_irq() does not clear FAULT_STATUS, which keeps FAULT asserted */
		if (!regmap_raw_read(regmap, TCPC_ALERT, &alert, sizeof(alert)) &&
		    (le16_to_cpu(alert) & TCPC_ALERT_FAULT) &&
		    !regmap_read(regmap, TCPC_FAULT_STATUS, &fault))
			regmap_write(regmap, TCPC_FAULT_STATUS, fault);

		tcpci_irq(priv->tcpci);
		if (regmap_raw_read(regmap, TCPC_ALERT, &alert, sizeof(alert)) ||
		    regmap_raw_read(regmap, TCPC_ALERT_MASK, &mask, sizeof(mask)))
			break;
		if (!(le16_to_cpu(alert) & le16_to_cpu(mask)))
			break;
	}

	return IRQ_HANDLED;
}

static void mt6375_unregister_tcpci_port(void *tcpci)
{
	tcpci_unregister_port(tcpci);
}

static int mt6375_tcpc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6375_priv *priv;
	__le16 vid;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	priv->tcpci_data.regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->tcpci_data.regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = regmap_raw_read(priv->tcpci_data.regmap, TCPC_VENDOR_ID, &vid, sizeof(vid));
	if (ret)
		return ret;
	if (le16_to_cpu(vid) != MT6375_VENDOR_ID)
		return dev_err_probe(dev, -ENODEV, "vendor id 0x%04x\n", le16_to_cpu(vid));

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	priv->tcpci_data.auto_discharge_disconnect = 1;
	priv->tcpci_data.init = mt6375_tcpc_init;
	priv->tcpci_data.set_vconn = mt6375_tcpc_set_vconn;
	/*
	 * Not "vbus": the I2C controller asks for an optional "vbus" supply and
	 * the regulator core also searches its child nodes for it, which would
	 * make the I2C bus wait for the OTG regulator behind it.
	 */
	priv->vbus = devm_regulator_get_optional(dev, "vbus-otg");
	if (!IS_ERR(priv->vbus))
		priv->tcpci_data.set_vbus = mt6375_tcpc_set_vbus;
	else if (PTR_ERR(priv->vbus) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	priv->tcpci = tcpci_register_port(dev, &priv->tcpci_data);
	if (IS_ERR(priv->tcpci))
		return dev_err_probe(dev, PTR_ERR(priv->tcpci), "tcpci port\n");

	ret = devm_add_action_or_reset(dev, mt6375_unregister_tcpci_port, priv->tcpci);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6375_irq_handler,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "irq\n");

	device_init_wakeup(dev, true);
	dev_pm_set_wake_irq(dev, irq);

	/* alerts raised before the handler was installed are never signalled again */
	mt6375_irq_handler(irq, priv);

	return 0;
}

static void mt6375_tcpc_remove(struct platform_device *pdev)
{
	dev_pm_clear_wake_irq(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
}

static const struct of_device_id mt6375_tcpc_of_match[] = {
	{ .compatible = "mediatek,mt6375-tcpc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6375_tcpc_of_match);

static struct platform_driver mt6375_tcpc_driver = {
	.driver = {
		.name = "mt6375-tcpc",
		.of_match_table = mt6375_tcpc_of_match,
	},
	.probe = mt6375_tcpc_probe,
	.remove = mt6375_tcpc_remove,
};
module_platform_driver(mt6375_tcpc_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6375 Type-C port controller");
MODULE_LICENSE("GPL");
