// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 Bluetooth driver
 *
 * The Bluetooth controller of the MT6878 runs on the BGF processor of the
 * connectivity subsystem (CONNSYS). The boot loader loads its firmware into
 * the CONNSYS memory carve-out, from which the processor runs once it is
 * powered and out of reset. HCI packets travel in H:4 format through two
 * ring buffers in the same carve-out (BEIF): the host rings a doorbell after
 * writing, the firmware raises a software interrupt after writing.
 *
 * The power, reset and sleep protection sequences and register values are
 * those of MediaTek's Bluetooth driver for this SoC.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/usb.h>
#include <linux/wait_bit.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmtk.h"
#include "hci_uart.h"

/* CONN_INFRA registers, as offsets into its region */
#define CONN_RGU_BGF_PWR_CTL		0x00020
#define  BGF_PWR_CTL_KEY_MASK		GENMASK(31, 16)
#define  BGF_PWR_CTL_KEY		0x42540000
#define  BGF_PWR_CTL_ON			BIT(7)
#define CONN_RGU_BGF_CPU_SW_RST		0x00124
#define  BGF_CPU_SW_RST_B		BIT(0)
#define CONN_RGU_SEMA_M1_SW_RST		0x0015c
#define  SEMA_M1_SW_RST_B		BIT(0)
#define CONN_RGU_BGF_OFF_PWR_ACK	0x00424
#define  BGF_OFF_PWR_ACK_B		BIT(24)
#define  BGF_OFF_PWR_ACK_S		BIT(0)

#define CONN_CFG_BT_PWRCTLCR0		0x01208
#define  BT_FUNC_EN			BIT(0)
#define CONN_CFG_PWRCTRL1		0x01210
#define  CONN_INFRA_RDY			BIT(16)
#define CONN_CFG_CONN2BT_SLP_CTL	0x01450
#define CONN_CFG_CONN2BT_SLP_STATUS	0x01454
#define CONN_CFG_BT2CONN_SLP_CTL	0x01460
#define CONN_CFG_BT2CONN_SLP_STATUS	0x01464
#define  SLP_PROT_TX_EN			BIT(0)
#define  SLP_PROT_RX_EN			BIT(4)
#define  SLP_PROT_RX_ACK		BIT(22)
#define  SLP_PROT_TX_ACK		BIT(23)
#define CONN_CFG_HOST_CSR_IRQ_EN	0x01600
#define  HOST_CSR_IRQ_ALL		GENMASK(9, 0)

#define CONN_WT_SLP_TOP_CK_2		0x03128
#define  TOP_CK_2_EN			BIT(0)
#define  TOP_CK_2_BUSY			BIT(1)

#define CONN_CFG_IP_VERSION		0x11000
#define  CONN_HW_VER			0x02050401
#define CONN_CFG_EMI_CTL_BT		0x11118
#define  EMI_CTL_BT_EMI_REQ		BIT(0)
#define  EMI_CTL_BT_SRCCLKENA		BIT(1)
#define  EMI_CTL_BT_AP_BUS_REQ		BIT(2)
#define  EMI_CTL_BT_APSRC_REQ		BIT(3)
#define  EMI_CTL_BT_INFRA_REQ		BIT(5)

#define CONN_BGF_MCU_IRQ		0x3f00c
#define  BGF_MCU_IRQ_BEIF		(BIT(0) | BIT(1))
#define CONN_BGF_SW_IRQ_STATUS		0x3f010
#define CONN_BGF_SW_IRQ_RESET		0x3f014
#define  SW_IRQ_FW_LOG			BIT(0)
#define  SW_IRQ_SUBSYS_RESET		BIT(1)
#define  SW_IRQ_CHIP_RESET		BIT(2)
#define  SW_IRQ_FW2AP			BIT(3)
/* a status the firmware leaves for a register dump, not a request */
#define  SW_IRQ_DUMP			0xdeadfeed

#define CONN_HOST_BGF_LPCTL		0x60030
#define  LPCTL_CLR_FW_OWN		BIT(1)
#define  LPCTL_OWNER_STATE_SYNC		BIT(2)
#define CONN_HOST_BGF_IRQ_STAT		0x60034
#define CONN_HOST_BGF_IRQ_STAT2		0x6003c
#define  BGF_IRQ_FW_OWN			BIT(0)
#define CONN_HOST_WAKEUP_BT		0x601a8
#define  WAKEUP_BT			BIT(0)
#define CONN_HOST_BUS_STATUS		0x60268
#define  BUS_STATUS_TAG			GENMASK(31, 24)
#define  BUS_STATUS_OK			0x87
#define CONN_HOST_PWR_STATES		0x60a10
#define  BGF_ON_ISO_EN			GENMASK(19, 18)
#define  BGF_ON_ISO_EN_DONE		BIT(18)
#define CONN_HOST_BGF_MONFLG		0x60c00
#define  MONFLG_CONN_INFRA_RDY		BIT(15)
#define CONN_HOST_BGF_DBG_SEL		0x60c04
#define  DBG_SEL_MASK			GENMASK(21, 0)
#define  DBG_SEL_BGF_ON_TOP		0x300001

/* release registers of the hardware semaphores held by the BGF processor */
#define CONN_SEMA_M1_OWN_REL(n)		(0x71200 + 4 * (n))
#define CONN_SEMA_NUM			25

/* BGF processor configuration */
#define BGF_MCCR			0x100
#define  MCCR_AHB_AUTO_DIS		BIT(31)
#define BGF_MCCR_SET			0x104
#define  MCCR_AHB_STOP			(BIT(4) | BIT(5) | BIT(8))
#define BGF_MCU_SW_DBG_CTL		0x16c
#define  MCU_ROM_IDLE			0x1d1e

/* BGF subsystem configuration */
#define BGF_IP_VERSION			0x000
#define  BGF_HW_VER			0x02090000
#define BGF_CKGEN_FRZ_WIN_EN		0x100
#define  HCLK_SWITCH_FRZ_WIN		BIT(2)

/* BGF processor subsystem */
#define BGF_MCUSYS_DLY_CHAIN_CTL	0x284
#define  MEM_PDN_DLY			GENMASK(19, 16)

/* infracfg_ao: Bluetooth power state change, for the modem */
#define INFRA_BGF_PWR_NOTIFY		0xbf0
#define  BGF_PWR_NOTIFY			GENMASK(31, 24)

/*
 * BEIF: a header, a control block for each side, and the host-to-firmware
 * and firmware-to-host rings, each followed by a guard pattern. Each side
 * advances its write ("push") index in its own control block and its read
 * ("pop") index for the other direction.
 */
#define BEIF_OFFSET			0xba0000
#define BEIF_SIZE			SZ_32K
#define BEIF_HDR_KEY			0x00
#define  BEIF_KEY			0x55665566
#define BEIF_HDR_VERSION		0x04
#define BEIF_HDR_HOST_CTRL		0x08
#define BEIF_HDR_FW_CTRL		0x0c
#define BEIF_HDR_H2C_BUF		0x10
#define BEIF_HDR_H2C_SIZE		0x14
#define BEIF_HDR_C2H_BUF		0x18
#define BEIF_HDR_C2H_SIZE		0x1c
#define BEIF_HDR_SIZE			0x20
#define BEIF_CTRL_PUSH			0x00
#define BEIF_CTRL_POP			0x04
#define BEIF_CTRL_GUARD			0x1c
#define BEIF_CTRL_SIZE			0x20
#define BEIF_GUARD			0xdeadbeef
#define BEIF_GUARD_SIZE			0x20
#define BEIF_HOST_CTRL			BEIF_HDR_SIZE
#define BEIF_FW_CTRL			(BEIF_HOST_CTRL + BEIF_CTRL_SIZE)
#define BEIF_RING_SIZE			((BEIF_SIZE - BEIF_HDR_SIZE - \
					  2 * (BEIF_CTRL_SIZE + BEIF_GUARD_SIZE)) / 2)
#define BEIF_H2C_BUF			(BEIF_FW_CTRL + BEIF_CTRL_SIZE)
#define BEIF_C2H_BUF			(BEIF_H2C_BUF + BEIF_RING_SIZE + BEIF_GUARD_SIZE)
#define BEIF_TX_RETRIES			100
#define BEIF_RX_CHUNK			2048
#define BEIF_RX_ROUNDS			32

#define BTMTKBEIF_WMT_ANTENNA		0x55
#define BTMTKBEIF_WMT_HOST_STATE	0xf0
#define  HOST_STATE_SCREEN		0x03
#define BTMTKBEIF_WMT_TIMEOUT		msecs_to_jiffies(2000)

#define BTMTKBEIF_DRV_OWN_RETRIES	4096

/*
 * The Bluetooth record of the phone's NVRAM, the address first, MSB first.
 * The address differs per device and the boot loader does not pass it in
 * the device tree, so userspace provides the record as a file.
 */
#define BTMTKBEIF_BDADDR_FILE		"mediatek/mt6878/BT_Addr"

#define BTMTKBEIF_IRQ_MASKED		0

struct btmtkbeif_dev {
	struct device *dev;
	struct hci_dev *hdev;
	struct hci_uart hu;
	struct mtk_consys *consys;
	struct regmap *conn;
	struct regmap *infracfg;
	void __iomem *bgf;
	void __iomem *bgf_cfg;
	void __iomem *bgf_mcusys;
	void __iomem *ring;
	int irq;

	/* serialises power on and off */
	struct mutex lock;
	/* serialises the users of the CONN_INFRA wakeup request */
	struct mutex wake_lock;
	/* serialises the host-to-firmware ring and protects @powered */
	struct mutex tx_lock;
	bool powered;
	bool reset_on_resume;
	unsigned long flags;

	unsigned long tx_state;
	struct sk_buff *evt_skb;
	struct sk_buff *rx_skb;
	u8 *rx_buf;
};

static void conn_rmw(struct btmtkbeif_dev *bdev, u32 reg, u32 mask, u32 val)
{
	regmap_write_bits(bdev->conn, reg, mask, val);
}

static void conn_set(struct btmtkbeif_dev *bdev, u32 reg, u32 bits)
{
	regmap_write_bits(bdev->conn, reg, bits, bits);
}

static void conn_clr(struct btmtkbeif_dev *bdev, u32 reg, u32 bits)
{
	regmap_write_bits(bdev->conn, reg, bits, 0);
}

static int conn_poll(struct btmtkbeif_dev *bdev, u32 reg, u32 mask, u32 val)
{
	u32 tmp;
	int ret;

	ret = regmap_read_poll_timeout(bdev->conn, reg, tmp, (tmp & mask) == val,
				       500, 50 * USEC_PER_MSEC);
	if (ret)
		dev_err(bdev->dev, "timeout on CONN_INFRA %#x: %#x\n", reg, tmp);

	return ret;
}

static void bgf_rmw(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/*
 * Keep the CONN_INFRA off domain awake for the Bluetooth driver and wait
 * until it is ready. Returns with @wake_lock held on success.
 */
static int btmtkbeif_wake(struct btmtkbeif_dev *bdev)
{
	u32 val = 0;
	int i;

	mutex_lock(&bdev->wake_lock);

	conn_set(bdev, CONN_HOST_WAKEUP_BT, WAKEUP_BT);
	/* avoid a fake ready */
	usleep_range(200, 250);

	for (i = 0; i < 10; i++) {
		regmap_read(bdev->conn, CONN_HOST_WAKEUP_BT, &val);
		if (val)
			break;
		conn_set(bdev, CONN_HOST_WAKEUP_BT, WAKEUP_BT);
		usleep_range(1000, 1100);
	}

	for (i = 0; i < 10; i++) {
		regmap_read(bdev->conn, CONN_CFG_IP_VERSION, &val);
		if (val == CONN_HW_VER)
			break;
		usleep_range(1000, 1100);
	}

	if (val == CONN_HW_VER) {
		for (i = 0; i < 10; i++) {
			regmap_read(bdev->conn, CONN_CFG_PWRCTRL1, &val);
			if (val & CONN_INFRA_RDY)
				return 0;
			usleep_range(500, 550);
		}
	}

	dev_err(bdev->dev, "CONN_INFRA not ready\n");
	conn_clr(bdev, CONN_HOST_WAKEUP_BT, WAKEUP_BT);
	mutex_unlock(&bdev->wake_lock);

	return -EIO;
}

static void btmtkbeif_sleep(struct btmtkbeif_dev *bdev)
{
	conn_clr(bdev, CONN_HOST_WAKEUP_BT, WAKEUP_BT);
	mutex_unlock(&bdev->wake_lock);
}

/* Tell the modem that Bluetooth was switched on or off */
static void btmtkbeif_notify_modem(struct btmtkbeif_dev *bdev)
{
	regmap_write(bdev->infracfg, INFRA_BGF_PWR_NOTIFY, BGF_PWR_NOTIFY);
}

static const struct {
	u32 ctl;
	u32 status;
	u32 en;
	u32 ack;
} btmtkbeif_slp_prot[] = {
	{ CONN_CFG_CONN2BT_SLP_CTL, CONN_CFG_CONN2BT_SLP_STATUS, SLP_PROT_RX_EN, SLP_PROT_RX_ACK },
	{ CONN_CFG_CONN2BT_SLP_CTL, CONN_CFG_CONN2BT_SLP_STATUS, SLP_PROT_TX_EN, SLP_PROT_TX_ACK },
	{ CONN_CFG_BT2CONN_SLP_CTL, CONN_CFG_BT2CONN_SLP_STATUS, SLP_PROT_RX_EN, SLP_PROT_RX_ACK },
	{ CONN_CFG_BT2CONN_SLP_CTL, CONN_CFG_BT2CONN_SLP_STATUS, SLP_PROT_TX_EN, SLP_PROT_TX_ACK },
};

/*
 * Power the BGF subsystem up and start its processor, which runs the boot
 * ROM and then idles until the firmware is switched on. Called awake.
 */
static int btmtkbeif_bgf_on(struct btmtkbeif_dev *bdev)
{
	u32 val;
	int i, ret;

	conn_clr(bdev, CONN_RGU_BGF_CPU_SW_RST, BGF_CPU_SW_RST_B);
	conn_rmw(bdev, CONN_RGU_BGF_PWR_CTL, BGF_PWR_CTL_KEY_MASK | BGF_PWR_CTL_ON,
		 BGF_PWR_CTL_KEY | BGF_PWR_CTL_ON);

	ret = conn_poll(bdev, CONN_HOST_PWR_STATES, BGF_ON_ISO_EN, BGF_ON_ISO_EN_DONE);
	if (ret)
		return ret;

	conn_set(bdev, CONN_CFG_BT_PWRCTLCR0, BT_FUNC_EN);

	ret = conn_poll(bdev, CONN_RGU_BGF_OFF_PWR_ACK, BGF_OFF_PWR_ACK_B, BGF_OFF_PWR_ACK_B);
	if (ret)
		return ret;

	ret = conn_poll(bdev, CONN_RGU_BGF_OFF_PWR_ACK, BGF_OFF_PWR_ACK_S, BGF_OFF_PWR_ACK_S);
	if (ret)
		return ret;

	/* release the sleep protection between CONN_INFRA and BGF */
	for (i = 0; i < ARRAY_SIZE(btmtkbeif_slp_prot); i++) {
		conn_clr(bdev, btmtkbeif_slp_prot[i].ctl, btmtkbeif_slp_prot[i].en);
		ret = conn_poll(bdev, btmtkbeif_slp_prot[i].status,
				btmtkbeif_slp_prot[i].ack, 0);
		if (ret)
			return ret;
	}

	usleep_range(400, 440);

	val = readl(bdev->bgf_cfg + BGF_IP_VERSION);
	if (val != BGF_HW_VER) {
		dev_err(bdev->dev, "unexpected BGF version %#x\n", val);
		return -ENODEV;
	}

	bgf_rmw(bdev->bgf + BGF_MCCR, MCCR_AHB_AUTO_DIS, 0);
	writel(MCCR_AHB_STOP, bdev->bgf + BGF_MCCR_SET);
	bgf_rmw(bdev->bgf_mcusys + BGF_MCUSYS_DLY_CHAIN_CTL, MEM_PDN_DLY,
		FIELD_PREP(MEM_PDN_DLY, 8));
	bgf_rmw(bdev->bgf_cfg + BGF_CKGEN_FRZ_WIN_EN, HCLK_SWITCH_FRZ_WIN,
		HCLK_SWITCH_FRZ_WIN);

	/* the CONN_INFRA ready flag is read through the BGF monitor select */
	conn_rmw(bdev, CONN_HOST_BGF_DBG_SEL, DBG_SEL_MASK, DBG_SEL_BGF_ON_TOP);
	ret = conn_poll(bdev, CONN_HOST_BGF_MONFLG, MONFLG_CONN_INFRA_RDY,
			MONFLG_CONN_INFRA_RDY);
	if (ret)
		return ret;

	regmap_write(bdev->conn, CONN_HOST_BGF_IRQ_STAT, BGF_IRQ_FW_OWN);
	regmap_write(bdev->conn, CONN_HOST_BGF_IRQ_STAT2, BGF_IRQ_FW_OWN);

	conn_set(bdev, CONN_RGU_BGF_CPU_SW_RST, BGF_CPU_SW_RST_B);
	conn_rmw(bdev, CONN_HOST_BGF_DBG_SEL, DBG_SEL_MASK, 0);

	ret = readl_poll_timeout(bdev->bgf + BGF_MCU_SW_DBG_CTL, val,
				 val == MCU_ROM_IDLE, 5 * USEC_PER_MSEC,
				 500 * USEC_PER_MSEC);
	if (ret) {
		dev_err(bdev->dev, "BGF processor not ready: %#x\n", val);
		return ret;
	}

	conn_set(bdev, CONN_BGF_SW_IRQ_RESET, SW_IRQ_FW_LOG);
	conn_set(bdev, CONN_BGF_SW_IRQ_RESET, SW_IRQ_SUBSYS_RESET);

	return 0;
}

/*
 * Read the software interrupt status of the firmware and acknowledge one
 * request in it; a further request keeps the interrupt asserted. Called
 * awake.
 */
static int __btmtkbeif_sw_irq_status(struct btmtkbeif_dev *bdev, u32 *status)
{
	u32 val, ack;

	/* after a BGF bus timeout, the status is not reachable */
	regmap_read(bdev->conn, CONN_HOST_BUS_STATUS, &val);
	if (val && FIELD_GET(BUS_STATUS_TAG, val) != BUS_STATUS_OK) {
		dev_err(bdev->dev, "BGF bus timeout: %#x\n", val);
		return -EIO;
	}

	regmap_read(bdev->conn, CONN_BGF_SW_IRQ_STATUS, &val);
	if (val & SW_IRQ_SUBSYS_RESET)
		ack = SW_IRQ_SUBSYS_RESET;
	else if (val & SW_IRQ_FW_LOG)
		ack = SW_IRQ_FW_LOG;
	else if (val & SW_IRQ_CHIP_RESET)
		ack = SW_IRQ_CHIP_RESET;
	else
		ack = val & SW_IRQ_FW2AP;
	if (ack)
		conn_set(bdev, CONN_BGF_SW_IRQ_RESET, ack);

	*status = val;
	return 0;
}

static int btmtkbeif_sw_irq_status(struct btmtkbeif_dev *bdev, u32 *status)
{
	int ret;

	ret = btmtkbeif_wake(bdev);
	if (ret)
		return ret;

	ret = __btmtkbeif_sw_irq_status(bdev, status);
	btmtkbeif_sleep(bdev);

	return ret;
}

/* Stop the BGF processor and power its subsystem down */
static void btmtkbeif_bgf_off(struct btmtkbeif_dev *bdev)
{
	u32 status;
	int i;

	if (btmtkbeif_wake(bdev))
		return;

	/* sleep protection on, in the reverse order of its release */
	for (i = ARRAY_SIZE(btmtkbeif_slp_prot) - 1; i >= 0; i--) {
		conn_set(bdev, btmtkbeif_slp_prot[i].ctl, btmtkbeif_slp_prot[i].en);
		conn_poll(bdev, btmtkbeif_slp_prot[i].status,
			  btmtkbeif_slp_prot[i].ack, btmtkbeif_slp_prot[i].ack);
	}

	conn_clr(bdev, CONN_CFG_BT_PWRCTLCR0, BT_FUNC_EN);
	conn_rmw(bdev, CONN_RGU_BGF_PWR_CTL, BGF_PWR_CTL_KEY_MASK | BGF_PWR_CTL_ON,
		 BGF_PWR_CTL_KEY);
	conn_clr(bdev, CONN_RGU_BGF_CPU_SW_RST, BGF_CPU_SW_RST_B);

	/* clear a request the firmware raised while stopping */
	usleep_range(1000, 1100);
	__btmtkbeif_sw_irq_status(bdev, &status);

	/* the A-die clock of the BGF subsystem */
	conn_clr(bdev, CONN_WT_SLP_TOP_CK_2, TOP_CK_2_EN);
	conn_poll(bdev, CONN_WT_SLP_TOP_CK_2, TOP_CK_2_BUSY, 0);

	/* release what the stopped processor may hold */
	for (i = 0; i < CONN_SEMA_NUM; i++)
		conn_set(bdev, CONN_SEMA_M1_OWN_REL(i), BIT(0));
	conn_clr(bdev, CONN_RGU_SEMA_M1_SW_RST, SEMA_M1_SW_RST_B);
	conn_set(bdev, CONN_RGU_SEMA_M1_SW_RST, SEMA_M1_SW_RST_B);

	conn_set(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_EMI_REQ);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_EMI_REQ);
	conn_set(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_SRCCLKENA);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_SRCCLKENA);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_AP_BUS_REQ);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_APSRC_REQ);
	conn_set(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_INFRA_REQ);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, EMI_CTL_BT_INFRA_REQ);

	btmtkbeif_sleep(bdev);
}

/* Take the controller from its firmware ("driver own") */
static int btmtkbeif_driver_own(struct btmtkbeif_dev *bdev)
{
	u32 val;
	int i, ret;

	ret = btmtkbeif_wake(bdev);
	if (ret)
		ret = btmtkbeif_wake(bdev);
	if (ret)
		return ret;
	regmap_write(bdev->conn, CONN_CFG_HOST_CSR_IRQ_EN, HOST_CSR_IRQ_ALL);
	btmtkbeif_sleep(bdev);

	for (i = 0; i < BTMTKBEIF_DRV_OWN_RETRIES; i++) {
		if (!(i % 16))
			regmap_write(bdev->conn, CONN_HOST_BGF_LPCTL, LPCTL_CLR_FW_OWN);

		regmap_read(bdev->conn, CONN_HOST_BGF_LPCTL, &val);
		if (!(val & LPCTL_OWNER_STATE_SYNC)) {
			regmap_write(bdev->conn, CONN_HOST_BGF_IRQ_STAT, BGF_IRQ_FW_OWN);
			return 0;
		}

		usleep_range(500, 550);
	}

	dev_err(bdev->dev, "firmware did not hand over the controller\n");
	return -ETIMEDOUT;
}

static void btmtkbeif_ring_init(struct btmtkbeif_dev *bdev)
{
	static const u32 ctrl[] = { BEIF_HOST_CTRL, BEIF_FW_CTRL };
	static const u32 buf[] = { BEIF_H2C_BUF, BEIF_C2H_BUF };
	void __iomem *r = bdev->ring;
	int i, j;

	writel(BEIF_KEY, r + BEIF_HDR_KEY);
	writel(0, r + BEIF_HDR_VERSION);
	writel(BEIF_HOST_CTRL, r + BEIF_HDR_HOST_CTRL);
	writel(BEIF_FW_CTRL, r + BEIF_HDR_FW_CTRL);
	writel(BEIF_H2C_BUF, r + BEIF_HDR_H2C_BUF);
	writel(BEIF_RING_SIZE, r + BEIF_HDR_H2C_SIZE);
	writel(BEIF_C2H_BUF, r + BEIF_HDR_C2H_BUF);
	writel(BEIF_RING_SIZE, r + BEIF_HDR_C2H_SIZE);

	for (i = 0; i < ARRAY_SIZE(ctrl); i++) {
		writel(0, r + ctrl[i] + BEIF_CTRL_PUSH);
		writel(0, r + ctrl[i] + BEIF_CTRL_POP);
		writel(BEIF_GUARD, r + ctrl[i] + BEIF_CTRL_GUARD);

		memset_io(r + buf[i], 0, BEIF_RING_SIZE);
		for (j = 0; j < BEIF_GUARD_SIZE; j += 4)
			writel(BEIF_GUARD, r + buf[i] + BEIF_RING_SIZE + j);
	}
}

static u32 btmtkbeif_ring_put(struct btmtkbeif_dev *bdev, u32 pos,
			      const void *data, u32 len)
{
	u32 n = min(len, BEIF_RING_SIZE - pos);

	memcpy_toio(bdev->ring + BEIF_H2C_BUF + pos, data, n);
	memcpy_toio(bdev->ring + BEIF_H2C_BUF, data + n, len - n);

	return (pos + len) % BEIF_RING_SIZE;
}

/* Write an H:4 packet into the host-to-firmware ring; tx_lock held */
static int btmtkbeif_ring_write(struct btmtkbeif_dev *bdev, u8 type,
				const void *data, u32 len)
{
	void __iomem *r = bdev->ring;
	u32 push, pop;
	int i;

	for (i = 0; ; i++) {
		push = readl(r + BEIF_HOST_CTRL + BEIF_CTRL_PUSH);
		pop = readl(r + BEIF_FW_CTRL + BEIF_CTRL_POP);
		if (push >= BEIF_RING_SIZE || pop >= BEIF_RING_SIZE)
			return -EIO;

		if ((pop - push - 1 + BEIF_RING_SIZE) % BEIF_RING_SIZE >= len + 1)
			break;

		if (i == BEIF_TX_RETRIES)
			return -EBUSY;
		usleep_range(100, 200);
	}

	push = btmtkbeif_ring_put(bdev, push, &type, 1);
	push = btmtkbeif_ring_put(bdev, push, data, len);
	writel(push, r + BEIF_HOST_CTRL + BEIF_CTRL_PUSH);

	regmap_write(bdev->conn, CONN_BGF_MCU_IRQ, BGF_MCU_IRQ_BEIF);

	return 0;
}

static int btmtkbeif_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);
	struct hci_event_hdr *hdr = (void *)skb->data;

	/* the WMT command waiter gets a copy of its event */
	if (hdr->evt == HCI_EV_WMT &&
	    test_bit(BTMTK_TX_WAIT_VND_EVT, &bdev->tx_state)) {
		kfree_skb(bdev->evt_skb);
		bdev->evt_skb = skb_clone(skb, GFP_KERNEL);
		clear_bit(BTMTK_TX_WAIT_VND_EVT, &bdev->tx_state);
		/* Barrier to sync with other CPUs */
		smp_mb__after_atomic();
		wake_up_bit(&bdev->tx_state, BTMTK_TX_WAIT_VND_EVT);
	}

	return hci_recv_frame(hdev, skb);
}

static const struct h4_recv_pkt btmtkbeif_recv_pkts[] = {
	{ H4_RECV_ACL,   .recv = hci_recv_frame },
	{ H4_RECV_SCO,   .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = btmtkbeif_recv_event },
	{ H4_RECV_ISO,   .recv = hci_recv_frame },
};

/* Pass what the firmware wrote into its ring to the HCI core */
static void btmtkbeif_ring_read(struct btmtkbeif_dev *bdev)
{
	struct hci_dev *hdev = bdev->hdev;
	void __iomem *r = bdev->ring;
	u32 push, pop, len;
	int i;

	pop = readl(r + BEIF_HOST_CTRL + BEIF_CTRL_POP);

	for (i = 0; i < BEIF_RX_ROUNDS; i++) {
		push = readl(r + BEIF_FW_CTRL + BEIF_CTRL_PUSH);
		if (push >= BEIF_RING_SIZE || pop >= BEIF_RING_SIZE) {
			bt_dev_err(hdev, "BEIF ring indices out of range");
			return;
		}

		if (push == pop)
			return;

		len = push > pop ? push - pop : BEIF_RING_SIZE - pop;
		len = min(len, BEIF_RX_CHUNK);
		memcpy_fromio(bdev->rx_buf, r + BEIF_C2H_BUF + pop, len);
		pop = (pop + len) % BEIF_RING_SIZE;
		writel(pop, r + BEIF_HOST_CTRL + BEIF_CTRL_POP);

		hdev->stat.byte_rx += len;
		bdev->rx_skb = h4_recv_buf(&bdev->hu, bdev->rx_skb, bdev->rx_buf,
					   len, btmtkbeif_recv_pkts,
					   ARRAY_SIZE(btmtkbeif_recv_pkts));
		if (IS_ERR(bdev->rx_skb)) {
			bt_dev_err(hdev, "Frame reassembly failed (%ld)",
				   PTR_ERR(bdev->rx_skb));
			bdev->rx_skb = NULL;
		}
	}
}

static irqreturn_t btmtkbeif_irq_thread(int irq, void *data)
{
	struct btmtkbeif_dev *bdev = data;
	u32 status;

	if (btmtkbeif_sw_irq_status(bdev, &status)) {
		/* a level interrupt that cannot be acknowledged */
		if (!test_and_set_bit(BTMTKBEIF_IRQ_MASKED, &bdev->flags))
			disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}

	if (status == SW_IRQ_DUMP)
		return IRQ_HANDLED;

	if (status & SW_IRQ_FW2AP)
		btmtkbeif_ring_read(bdev);

	/*
	 * The core closes and reopens the device, which restarts the BGF
	 * processor; a whole chip reset request is handled the same way.
	 */
	if (status & (SW_IRQ_SUBSYS_RESET | SW_IRQ_CHIP_RESET)) {
		bt_dev_err(bdev->hdev, "firmware requested a reset (%#x)", status);
		hci_reset_dev(bdev->hdev);
	}

	return IRQ_HANDLED;
}

static void btmtkbeif_irq_on(struct btmtkbeif_dev *bdev)
{
	if (test_and_clear_bit(BTMTKBEIF_IRQ_MASKED, &bdev->flags))
		enable_irq(bdev->irq);
}

static void btmtkbeif_irq_off(struct btmtkbeif_dev *bdev)
{
	if (!test_and_set_bit(BTMTKBEIF_IRQ_MASKED, &bdev->flags))
		disable_irq(bdev->irq);
	else
		synchronize_irq(bdev->irq);
}

static int btmtkbeif_power_on(struct btmtkbeif_dev *bdev)
{
	int ret;

	ret = mtk_consys_power_on(bdev->consys, MTK_CONSYS_RADIO_BT);
	if (ret)
		return ret;

	btmtkbeif_notify_modem(bdev);

	ret = btmtkbeif_wake(bdev);
	if (ret)
		goto err_consys;
	ret = btmtkbeif_bgf_on(bdev);
	btmtkbeif_sleep(bdev);
	if (ret)
		goto err_bgf;

	btmtkbeif_ring_init(bdev);
	btmtkbeif_irq_on(bdev);

	ret = btmtkbeif_driver_own(bdev);
	if (ret)
		goto err_irq;

	mutex_lock(&bdev->tx_lock);
	bdev->powered = true;
	mutex_unlock(&bdev->tx_lock);

	return 0;

err_irq:
	btmtkbeif_irq_off(bdev);
err_bgf:
	btmtkbeif_bgf_off(bdev);
err_consys:
	btmtkbeif_notify_modem(bdev);
	mtk_consys_power_off(bdev->consys, MTK_CONSYS_RADIO_BT);
	return ret;
}

static void btmtkbeif_power_off(struct btmtkbeif_dev *bdev)
{
	mutex_lock(&bdev->tx_lock);
	bdev->powered = false;
	mutex_unlock(&bdev->tx_lock);

	btmtkbeif_irq_off(bdev);
	btmtkbeif_bgf_off(bdev);
	btmtkbeif_notify_modem(bdev);
	mtk_consys_power_off(bdev->consys, MTK_CONSYS_RADIO_BT);

	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;
}

static int btmtkbeif_wmt_sync(struct hci_dev *hdev,
			      struct btmtk_hci_wmt_params *params)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);
	struct btmtk_hci_wmt_evt *evt;
	struct btmtk_hci_wmt_cmd *wc;
	struct sk_buff *skb;
	u32 hlen;
	int err;

	hlen = sizeof(wc->hdr) + params->dlen;
	if (hlen > 255)
		return -EINVAL;

	wc = kzalloc(hlen, GFP_KERNEL);
	if (!wc)
		return -ENOMEM;

	wc->hdr.dir = 1;
	wc->hdr.op = params->op;
	wc->hdr.dlen = cpu_to_le16(params->dlen + 1);
	wc->hdr.flag = params->flag;
	memcpy(wc->data, params->data, params->dlen);

	set_bit(BTMTK_TX_WAIT_VND_EVT, &bdev->tx_state);

	err = __hci_cmd_send(hdev, 0xfc6f, hlen, wc);
	if (err < 0)
		goto err_clear;

	/* WMT commands are answered by a vendor event only */
	err = wait_on_bit_timeout(&bdev->tx_state, BTMTK_TX_WAIT_VND_EVT,
				  TASK_INTERRUPTIBLE, BTMTKBEIF_WMT_TIMEOUT);
	if (err) {
		if (err != -EINTR)
			err = -ETIMEDOUT;
		bt_dev_err(hdev, "WMT command %#x failed (%d)", params->op, err);
		goto err_clear;
	}

	/* a result comes in the flag field of the event */
	skb = bdev->evt_skb;
	evt = skb ? (void *)skb->data : NULL;
	if (!evt || skb->len < offsetof(struct btmtk_hci_wmt_evt, whdr.flag) ||
	    evt->whdr.op != params->op ||
	    (params->status && skb->len < sizeof(*evt))) {
		bt_dev_err(hdev, "bad WMT event for command %#x", params->op);
		err = -EIO;
	} else if (params->status) {
		*params->status = evt->whdr.flag;
	}

	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;
	kfree(wc);
	return err;

err_clear:
	clear_bit(BTMTK_TX_WAIT_VND_EVT, &bdev->tx_state);
	kfree(wc);
	return err;
}

static int btmtkbeif_func_ctrl(struct hci_dev *hdev, bool on)
{
	struct btmtk_hci_wmt_params params;
	u8 param = on;
	u32 status;
	int err;

	params.op = BTMTK_WMT_FUNC_CTRL;
	params.flag = 0;
	params.dlen = sizeof(param);
	params.data = &param;
	params.status = &status;

	err = btmtkbeif_wmt_sync(hdev, &params);
	if (!err && status)
		err = -EIO;
	if (err)
		bt_dev_err(hdev, "failed to switch the firmware %s (%d)",
			   on ? "on" : "off", err);

	return err;
}

static void btmtkbeif_load_bdaddr(struct hci_dev *hdev)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);
	const struct firmware *fw;
	bdaddr_t bdaddr;
	int i;

	if (request_firmware_direct(&fw, BTMTKBEIF_BDADDR_FILE, bdev->dev))
		return;

	if (fw->size >= sizeof(bdaddr)) {
		for (i = 0; i < sizeof(bdaddr); i++)
			bdaddr.b[i] = fw->data[sizeof(bdaddr) - 1 - i];

		/* the core sets it through btmtk_set_bdaddr() */
		if (bacmp(&bdaddr, BDADDR_ANY) && bacmp(&bdaddr, BDADDR_NONE)) {
			bacpy(&hdev->public_addr, &bdaddr);
			hci_set_quirk(hdev, HCI_QUIRK_INVALID_BDADDR);
		}
	}

	release_firmware(fw);
}

static int btmtkbeif_setup(struct hci_dev *hdev)
{
	static const u8 antenna[] = { 0x00, 0x00 };
	static const u8 screen_on = 0x01;
	struct btmtk_hci_wmt_params params = { };
	int err;

	/* the default antenna setting */
	params.op = BTMTKBEIF_WMT_ANTENNA;
	params.dlen = sizeof(antenna);
	params.data = antenna;
	btmtkbeif_wmt_sync(hdev, &params);

	err = btmtkbeif_func_ctrl(hdev, true);
	if (err)
		return err;

	/* the firmware runs as with the display on */
	params.op = BTMTKBEIF_WMT_HOST_STATE;
	params.flag = HOST_STATE_SCREEN;
	params.dlen = sizeof(screen_on);
	params.data = &screen_on;
	btmtkbeif_wmt_sync(hdev, &params);

	btmtkbeif_load_bdaddr(hdev);

	return 0;
}

static int btmtkbeif_shutdown(struct hci_dev *hdev)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);

	if (!READ_ONCE(bdev->powered))
		return 0;

	btmtkbeif_func_ctrl(hdev, false);

	return 0;
}

static int btmtkbeif_open(struct hci_dev *hdev)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);
	int ret = 0;

	mutex_lock(&bdev->lock);
	if (!bdev->powered)
		ret = btmtkbeif_power_on(bdev);
	mutex_unlock(&bdev->lock);

	return ret;
}

static int btmtkbeif_close(struct hci_dev *hdev)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);

	mutex_lock(&bdev->lock);
	if (bdev->powered)
		btmtkbeif_power_off(bdev);
	mutex_unlock(&bdev->lock);

	return 0;
}

static int btmtkbeif_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkbeif_dev *bdev = hci_get_drvdata(hdev);
	u8 type = hci_skb_pkt_type(skb);
	int err;

	mutex_lock(&bdev->tx_lock);
	if (bdev->powered)
		err = btmtkbeif_ring_write(bdev, type, skb->data, skb->len);
	else
		err = -EHOSTDOWN;
	mutex_unlock(&bdev->tx_lock);

	if (err)
		return err;

	switch (type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	}
	hdev->stat.byte_tx += skb->len;
	kfree_skb(skb);

	return 0;
}

static int btmtkbeif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct btmtkbeif_dev *bdev;
	struct hci_dev *hdev;
	phys_addr_t emi_base;
	size_t emi_size;
	int ret;

	bdev = devm_kzalloc(dev, sizeof(*bdev), GFP_KERNEL);
	if (!bdev)
		return -ENOMEM;
	bdev->dev = dev;
	mutex_init(&bdev->lock);
	mutex_init(&bdev->wake_lock);
	mutex_init(&bdev->tx_lock);

	bdev->consys = devm_mtk_consys_get(dev);
	if (IS_ERR(bdev->consys))
		return dev_err_probe(dev, PTR_ERR(bdev->consys),
				     "no connectivity subsystem\n");
	bdev->conn = mtk_consys_get_regmap(bdev->consys);

	bdev->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mediatek,infracfg");
	if (IS_ERR(bdev->infracfg))
		return dev_err_probe(dev, PTR_ERR(bdev->infracfg), "no infracfg\n");

	bdev->bgf = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bdev->bgf))
		return PTR_ERR(bdev->bgf);

	bdev->bgf_cfg = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(bdev->bgf_cfg))
		return PTR_ERR(bdev->bgf_cfg);

	bdev->bgf_mcusys = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(bdev->bgf_mcusys))
		return PTR_ERR(bdev->bgf_mcusys);

	mtk_consys_get_emi(bdev->consys, &emi_base, &emi_size);
	if (!emi_base || emi_size < BEIF_OFFSET + BEIF_SIZE)
		return dev_err_probe(dev, -EINVAL, "no room for the BEIF rings\n");

	bdev->ring = devm_ioremap(dev, emi_base + BEIF_OFFSET, BEIF_SIZE);
	if (!bdev->ring)
		return -ENOMEM;

	bdev->rx_buf = devm_kmalloc(dev, BEIF_RX_CHUNK, GFP_KERNEL);
	if (!bdev->rx_buf)
		return -ENOMEM;

	bdev->irq = platform_get_irq(pdev, 0);
	if (bdev->irq < 0)
		return bdev->irq;

	set_bit(BTMTKBEIF_IRQ_MASKED, &bdev->flags);
	ret = devm_request_threaded_irq(dev, bdev->irq, NULL, btmtkbeif_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), bdev);
	if (ret)
		return ret;

	/* the ring layout is in place before the processor first starts */
	btmtkbeif_ring_init(bdev);

	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;

	bdev->hdev = hdev;
	bdev->hu.hdev = hdev;
	hdev->bus = HCI_SMD;
	hdev->manufacturer = 70;
	hci_set_drvdata(hdev, bdev);
	SET_HCIDEV_DEV(hdev, dev);

	hdev->open = btmtkbeif_open;
	hdev->close = btmtkbeif_close;
	hdev->setup = btmtkbeif_setup;
	hdev->shutdown = btmtkbeif_shutdown;
	hdev->send = btmtkbeif_send;
	hdev->set_bdaddr = btmtk_set_bdaddr;

	/* the controller loses its configuration when it is closed */
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	/* the firmware lists the Synchronization Train feature only */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_READ_SYNC_TRAIN_PARAMS);

	platform_set_drvdata(pdev, bdev);

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		hci_free_dev(hdev);
		return dev_err_probe(dev, ret, "failed to register HCI device\n");
	}

	return 0;
}

static void btmtkbeif_remove(struct platform_device *pdev)
{
	struct btmtkbeif_dev *bdev = platform_get_drvdata(pdev);

	hci_unregister_dev(bdev->hdev);
	hci_free_dev(bdev->hdev);
}

/*
 * The CONN power domain goes off in system suspend, so the controller
 * cannot stay on to wake the system: switch it off, and have the core
 * reopen and set it up again after resume.
 */
static int btmtkbeif_suspend(struct device *dev)
{
	struct btmtkbeif_dev *bdev = dev_get_drvdata(dev);

	mutex_lock(&bdev->lock);
	if (bdev->powered) {
		btmtkbeif_func_ctrl(bdev->hdev, false);
		btmtkbeif_power_off(bdev);
		bdev->reset_on_resume = true;
	}
	mutex_unlock(&bdev->lock);

	return 0;
}

static int btmtkbeif_resume(struct device *dev)
{
	struct btmtkbeif_dev *bdev = dev_get_drvdata(dev);
	bool reset;

	mutex_lock(&bdev->lock);
	reset = bdev->reset_on_resume;
	bdev->reset_on_resume = false;
	mutex_unlock(&bdev->lock);

	if (!reset)
		return 0;

	/*
	 * The core paused scanning and discovery before the system suspend
	 * and undoes that only for a controller that is up when it resumes,
	 * which the reset may not let it see: resume the core first.
	 */
	hci_resume_dev(bdev->hdev);
	hci_reset_dev(bdev->hdev);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(btmtkbeif_pm_ops, btmtkbeif_suspend,
				btmtkbeif_resume);

static const struct of_device_id btmtkbeif_of_match[] = {
	{ .compatible = "mediatek,mt6878-bluetooth" },
	{ }
};
MODULE_DEVICE_TABLE(of, btmtkbeif_of_match);

static struct platform_driver btmtkbeif_driver = {
	.probe = btmtkbeif_probe,
	.remove = btmtkbeif_remove,
	.driver = {
		.name = "btmtkbeif",
		.of_match_table = btmtkbeif_of_match,
		.pm = pm_sleep_ptr(&btmtkbeif_pm_ops),
	},
};
module_platform_driver(btmtkbeif_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 Bluetooth driver");
MODULE_LICENSE("GPL");
