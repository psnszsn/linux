// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Wi-Fi function of the MediaTek MT6878 connectivity subsystem
 *
 * The Wi-Fi part of the MT6878 connectivity subsystem (CONNSYS) is an
 * MT7921 family core (2x2 802.11ax) attached to the AXI bus. The boot
 * loader loads its firmware, the host powers the Wi-Fi MCU up and starts
 * it. The WFDMA engine can only reach the memory pool the boot loader
 * reserved for it, so all its buffers come from that pool.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mtk-consys.h>

#include "soc.h"
#include "../mt76_connac2_mac.h"
#include "../dma.h"
#include "mcu.h"
#include "regd.h"

/*
 * Registers are offsets in the CONNSYS bus at 0x18000000: CONN_INFRA
 * (0x0-0xfffff), WFSYS (0x400000-0x4fffff) and the remappable WFSYS
 * window (0x500000). The driver maps WFSYS and the WFDMA host registers in
 * CONN_INFRA; the rest of CONN_INFRA belongs to the subsystem driver, which
 * gives access to it through a regmap.
 */
#define MT_SOC_RGU_WF_TOP_PWR_CTL	0x000010
#define  MT_SOC_WF_TOP_PWR_KEY		(0x5746 << 16)
#define  MT_SOC_WF_TOP_PWR_KEY_MASK	GENMASK(31, 16)
#define  MT_SOC_WF_TOP_PWR_ON		BIT(7)
#define MT_SOC_RGU_WF_CPU_SW_RST_B	0x000120
#define MT_SOC_RGU_SEMA_M0_SW_RST_B	0x000158
#define MT_SOC_CFG_ON_PWRCTRL1		0x001210
#define  MT_SOC_CONN_INFRA_RDY		BIT(16)
#define MT_SOC_CFG_ON_WF_SLP_CTRL	0x001440
#define  MT_SOC_WF_SLP_PROT_SW_EN	BIT(0)
#define MT_SOC_CFG_ON_WF_SLP_STATUS	0x001444
#define  MT_SOC_WFDMA2CONN_SLP_PROT_RDY	BIT(25)
#define  MT_SOC_CONN2WF_SLP_PROT_RDY	BIT(29)
#define  MT_SOC_WF2CONN_SLP_PROT_HW_EN	BIT(30)
#define  MT_SOC_WF2CONN_SLP_PROT_RDY	BIT(31)
#define MT_SOC_HOST_CSR_IRQ_EN		0x001600
#define  MT_SOC_HOST_CSR_IRQ_ALL	GENMASK(9, 0)
#define MT_SOC_WT_SLP_TOP_CK_1		0x003124
#define  MT_SOC_WT_SLP_TOP_CK_1_EN	BIT(0)
#define  MT_SOC_WT_SLP_TOP_CK_1_BSY	BIT(1)
#define MT_SOC_CFG_IP_VERSION		0x011000
#define  MT_SOC_CONN_INFRA_VERSION	0x02050401
#define MT_SOC_CFG_EMI_CTL_WF		0x011114
#define  MT_SOC_WF_EMI_REQ		BIT(0)
#define  MT_SOC_WF_INFRA_REQ		BIT(5)
#define MT_SOC_CKGEN_COEX_0_SET		0x012064
#define MT_SOC_CKGEN_COEX_0_CLR		0x012068
#define  MT_SOC_CKGEN_COEX_0_PTA	0x01010101
#define MT_SOC_CKGEN_COEX_1_SET		0x012074
#define MT_SOC_CKGEN_COEX_1_CLR		0x012078
#define  MT_SOC_CKGEN_COEX_1_PTA	0x00000101
#define MT_SOC_CCIF4_PCCIF_RCHNUM	0x03d010
#define  MT_SOC_CCIF_SUBSYS_RESET	BIT(1)
#define  MT_SOC_CCIF_WHOLE_RESET	BIT(2)
#define MT_SOC_CCIF4_PCCIF_ACK		0x03d014
#define  MT_SOC_CCIF_ACK_ALL		GENMASK(7, 0)
#define MT_SOC_CONN_HOST_LPCTL		0x060010
#define MT_SOC_CONN_HOST_WAKEUP_WF	0x0601a4
#define MT_SOC_CONN_HOST_PWR_STATES	0x060a10
#define  MT_SOC_WF_MCU_AWAKE		BIT(4)
#define  MT_SOC_WF_RGU_OFF_HRESET_RST_B	BIT(30)
#define MT_SOC_WF_ON_MONFLG_EN		0x060b00
#define  MT_SOC_WF_MONFLG_EN		BIT(0)
#define MT_SOC_WF_ON_MONFLG_SEL		0x060b04
#define  MT_SOC_WF_MONFLG_SEL		GENMASK(4, 0)
#define  MT_SOC_WF_MONFLG_SEL_MAILBOX	0x0c
#define  MT_SOC_WF_MONFLG_SEL_DRV_OWN	0x06
#define MT_SOC_WF_ON_MONFLG_OUT		0x060b10
#define  MT_SOC_WF_MCU_IDLE		0x1d1e
#define  MT_SOC_WF_EINT_ERR		(BIT(0) | BIT(10))
#define MT_SOC_WF_ON_MONFLG_EINT_SEL	0x060b14
#define  MT_SOC_WF_MONFLG_EINT_SEL	GENMASK(2, 0)
#define  MT_SOC_WF_MONFLG_EINT_DRV_OWN	0x1
#define MT_SOC_WF_AP2WF_REMAP_1		0x400120
#define MT_SOC_WF_TOP_CFG_IP_VERSION	0x4b0010
#define  MT_SOC_WF_IP_VERSION		0x02040300
#define MT_SOC_WF_TOP_ROMCODE_INDEX	0x4c1604
#define MT_SOC_WF_TOP_SLPPROT_STATUS	0x4c300c
#define  MT_SOC_WFDMA2CONN_TX_SLPPROT	BIT(23)
#define  MT_SOC_WFDMA2CONN_RX_SLPPROT	BIT(21)
#define MT_SOC_WF_MCU_BUSHANGCR		0x4f0440
#define  MT_SOC_BUS_HANG_TIME_LIMIT	GENMASK(7, 0)
#define  MT_SOC_BUS_HANG_TIMEOUT	3
#define  MT_SOC_BUS_HANG_DEBUG_CG_EN	BIT(28)
#define  MT_SOC_BUS_HANG_DEBUG_EN	BIT(31)
#define MT_SOC_WF_REMAP_WIN		0x500000
/* WF MCU debug_ctrl_ao, through the remap window */
#define MT_SOC_WF_DEBUG_CTRL_AO		0x810f0000
#define MT_SOC_WF_PWA_CTRL0		(MT_SOC_WF_REMAP_WIN + 0x00)
#define  MT_SOC_PWA_DEBUG_EN		BIT(2)
#define  MT_SOC_PWA_DEBUG_CKEN		BIT(3)
#define  MT_SOC_PWA_DEBUG_EN_DEBUGTOP	BIT(4)
#define  MT_SOC_PWA_TIMEOUT_CLR		BIT(9)
#define  MT_SOC_PWA_TIMEOUT_THRES	GENMASK(31, 16)
#define  MT_SOC_PWA_TIMEOUT		0x04f5
#define MT_SOC_WF_PWA_CTRL3		(MT_SOC_WF_REMAP_WIN + 0x0c)
#define  MT_SOC_PWA_MASK_WFDMA_BUSY	BIT(8)
/* WF MCU cirq, through the remap window */
#define MT_SOC_WF_CIRQ			0x81050000
#define MT_SOC_WF_CIRQ_DBGSEL		(MT_SOC_WF_REMAP_WIN + 0xf4)
#define  MT_SOC_CIRQ_DBGSEL		GENMASK(7, 0)
#define  MT_SOC_CIRQ_DBGSEL_DRV_OWN	0x80
/* WF_MCU_CFG_LS hardware version */
#define MT_SOC_WF_TOP_HVR		0x88000000
#define  MT_SOC_WF_HW_REV		GENMASK(7, 0)
#define MT_SOC_CHIP_ID			0x7961

#define MT_SOC_INVALID_REG		U32_MAX

/* the register windows of the driver */
#define MT_SOC_WFDMA_BASE		0x024000
#define MT_SOC_WFDMA_SIZE		0x004000
#define MT_SOC_WFSYS_BASE		0x400000
#define MT_SOC_WFSYS_SIZE		0x200000

/* WFDMA host DMA0, at the start of the WFDMA window */
#define MT_SOC_HOST_INT_ENA		0x204
#define MT_SOC_TX_RING_BASE		0x300
#define MT_SOC_RX_RING_BASE		0x500

#define MT_SOC_TX_RING_SIZE		1024
#define MT_SOC_TX_MCU_RING_SIZE		128
#define MT_SOC_MCU_BUF_SIZE		4096
#define MT_SOC_RX_RING_SIZE		1024
#define MT_SOC_RX_MCU_RING_SIZE		128
#define MT_SOC_TOKEN_SIZE		2048

#define MT_SOC_TXQ_MCU_WM		15
#define MT_SOC_RXQ_DATA			0
#define MT_SOC_RXQ_MCU			2
#define MT_SOC_RXQ_TXFREE		3

#define MT_SOC_INT_RX_DONE_DATA		HOST_RX_DONE_INT_ENA0
#define MT_SOC_INT_RX_DONE_MCU		HOST_RX_DONE_INT_ENA2
#define MT_SOC_INT_RX_DONE_TXFREE	HOST_RX_DONE_INT_ENA3
#define MT_SOC_INT_TX_DONE_DATA		HOST_TX_DONE_INT_ENA0
#define MT_SOC_INT_TX_DONE_MCU		BIT(27)

#define MT_SOC_PREFETCH(base, depth)	((base) << 16 | (depth))
#define MT_SOC_GLO_CFG_WFDMA_DUMMY	BIT(10)

static u32 soc_rr(struct mt792x_dev *dev, u32 ofs)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	u32 val = ~0;

	if (ofs >= MT_SOC_WFSYS_BASE)
		return readl(sdev->wfsys + ofs - MT_SOC_WFSYS_BASE);
	if (ofs - MT_SOC_WFDMA_BASE < MT_SOC_WFDMA_SIZE)
		return readl(dev->mt76.mmio.regs + ofs - MT_SOC_WFDMA_BASE);

	regmap_read(sdev->conn, ofs, &val);

	return val;
}

static void soc_wr(struct mt792x_dev *dev, u32 ofs, u32 val)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);

	if (ofs >= MT_SOC_WFSYS_BASE)
		writel(val, sdev->wfsys + ofs - MT_SOC_WFSYS_BASE);
	else if (ofs - MT_SOC_WFDMA_BASE < MT_SOC_WFDMA_SIZE)
		writel(val, dev->mt76.mmio.regs + ofs - MT_SOC_WFDMA_BASE);
	else
		regmap_write(sdev->conn, ofs, val);
}

static u32 soc_rmw(struct mt792x_dev *dev, u32 ofs, u32 mask, u32 val)
{
	val |= soc_rr(dev, ofs) & ~mask;
	soc_wr(dev, ofs, val);

	return val;
}

#define soc_poll(dev, ofs, val, cond, delay_us, tries)			\
	read_poll_timeout(soc_rr, val, cond, delay_us,			\
			  (delay_us) * (tries), true, dev, ofs)

/*
 * Chip address map of the AXI bus. Addresses below 0x100000 are the bus
 * offsets of the PCIe register layout the shared code uses.
 */
static u32 mt7921a_reg_addr(struct mt792x_dev *dev, u32 addr)
{
	static const struct mt76_connac_reg_map pcie_map[] = {
		{ 0x00000, 0x400000, 0x10000 }, /* WF MCU bus, MCU DMA, PLE, PSE */
		{ 0x20000, 0x420000, 0x20000 }, /* WF_LMAC_TOP BN0, WTBLON */
		{ 0x70000, 0x470000, 0x60000 }, /* SYSRAM, BN1, WF_TOP_MISC */
		{ 0xd0000, 0x020000, 0x10000 }, /* CONN_INFRA, WFDMA */
		{ 0xe0000, 0x060000, 0x10000 }, /* CONN_INFRA, conn_host_csr_top */
		{ 0xf0000, 0x000000, 0x10000 }, /* CONN_INFRA */
	};
	static const struct mt76_connac_reg_map fixed_map[] = {
		{ 0x830c0000, 0x400000, 0x01000 }, /* WF_MCU_BUS_CR_REMAP */
		{ 0x54000000, 0x402000, 0x01000 }, /* WFDMA PCIE0 MCU DMA0 */
		{ 0x55000000, 0x403000, 0x01000 }, /* WFDMA PCIE0 MCU DMA1 */
		{ 0x56000000, 0x404000, 0x01000 }, /* WFDMA reserved */
		{ 0x57000000, 0x405000, 0x01000 }, /* WFDMA MCU wrap CR */
		{ 0x58000000, 0x406000, 0x01000 }, /* WFDMA PCIE1 MCU DMA0 (MEM_DMA) */
		{ 0x59000000, 0x407000, 0x01000 }, /* WFDMA PCIE1 MCU DMA1 */
		{ 0x820c0000, 0x408000, 0x04000 }, /* WF_UMAC_TOP (PLE) */
		{ 0x820c8000, 0x40c000, 0x02000 }, /* WF_UMAC_TOP (PSE) */
		{ 0x820cc000, 0x40e000, 0x02000 }, /* WF_UMAC_TOP (PP), WF_MDP_TOP */
		{ 0x83000000, 0x410000, 0x10000 }, /* WF_PHY_MAP3 */
		{ 0x820e0000, 0x420000, 0x00400 }, /* WF_LMAC_TOP BN0 (WF_CFG) */
		{ 0x820e1000, 0x420400, 0x00200 }, /* WF_LMAC_TOP BN0 (WF_TRB) */
		{ 0x820e2000, 0x420800, 0x00400 }, /* WF_LMAC_TOP BN0 (WF_AGG) */
		{ 0x820e3000, 0x420c00, 0x00400 }, /* WF_LMAC_TOP BN0 (WF_ARB) */
		{ 0x820e4000, 0x421000, 0x00400 }, /* WF_LMAC_TOP BN0 (WF_TMAC) */
		{ 0x820e5000, 0x421400, 0x00800 }, /* WF_LMAC_TOP BN0 (WF_RMAC) */
		{ 0x820ce000, 0x421c00, 0x00200 }, /* WF_LMAC_TOP (WF_SEC) */
		{ 0x820e7000, 0x421e00, 0x00200 }, /* WF_LMAC_TOP BN0 (WF_DMA) */
		{ 0x820cf000, 0x422000, 0x01000 }, /* WF_LMAC_TOP (WF_PF) */
		{ 0x820e9000, 0x423400, 0x00200 }, /* WF_LMAC_TOP BN0 (WF_WTBLOFF) */
		{ 0x820ea000, 0x424000, 0x00200 }, /* WF_LMAC_TOP BN0 (WF_ETBF) */
		{ 0x820eb000, 0x424200, 0x00400 }, /* WF_LMAC_TOP BN0 (WF_LPON) */
		{ 0x820ec000, 0x424600, 0x00200 }, /* WF_LMAC_TOP BN0 (WF_INT) */
		{ 0x820ed000, 0x424800, 0x00800 }, /* WF_LMAC_TOP BN0 (WF_MIB) */
		{ 0x820ca000, 0x426000, 0x02000 }, /* WF_LMAC_TOP BN0 (WF_MUCOP) */
		{ 0x820d0000, 0x430000, 0x10000 }, /* WF_LMAC_TOP (WF_WTBLON) */
		{ 0x83080000, 0x450000, 0x10000 }, /* WF_PHY_MAP1 */
		{ 0x83090000, 0x460000, 0x10000 }, /* WF_PHY_MAP2 */
		{ 0xe0200000, 0x470000, 0x10000 }, /* WF_UMAC_SYSRAM */
		{ 0x00400000, 0x480000, 0x10000 }, /* WF_MCU_SYSRAM */
		{ 0x00410000, 0x490000, 0x10000 }, /* WF_MCU_SYSRAM (configure register) */
		{ 0x820f0000, 0x4a0000, 0x00400 }, /* WF_LMAC_TOP BN1 (WF_CFG) */
		{ 0x820f1000, 0x4a0600, 0x00200 }, /* WF_LMAC_TOP BN1 (WF_TRB) */
		{ 0x820f2000, 0x4a0800, 0x00400 }, /* WF_LMAC_TOP BN1 (WF_AGG) */
		{ 0x820f3000, 0x4a0c00, 0x00400 }, /* WF_LMAC_TOP BN1 (WF_ARB) */
		{ 0x820f4000, 0x4a1000, 0x00400 }, /* WF_LMAC_TOP BN1 (WF_TMAC) */
		{ 0x820f5000, 0x4a1400, 0x00800 }, /* WF_LMAC_TOP BN1 (WF_RMAC) */
		{ 0x820f7000, 0x4a1e00, 0x00200 }, /* WF_LMAC_TOP BN1 (WF_DMA) */
		{ 0x820f9000, 0x4a3400, 0x00200 }, /* WF_LMAC_TOP BN1 (WF_WTBLOFF) */
		{ 0x820fa000, 0x4a4000, 0x00200 }, /* WF_LMAC_TOP BN1 (WF_ETBF) */
		{ 0x820fb000, 0x4a4200, 0x00400 }, /* WF_LMAC_TOP BN1 (WF_LPON) */
		{ 0x820fc000, 0x4a4600, 0x00200 }, /* WF_LMAC_TOP BN1 (WF_INT) */
		{ 0x820fd000, 0x4a4800, 0x00800 }, /* WF_LMAC_TOP BN1 (WF_MIB) */
		{ 0x820c4000, 0x4a8000, 0x04000 }, /* WF_LMAC_TOP BN1 (WF_UWTBL) */
		{ 0x820b0000, 0x4ae000, 0x01000 }, /* [APB2] WFSYS_ON */
		{ 0x80020000, 0x4b0000, 0x10000 }, /* WF_TOP_MISC_OFF */
		{ 0x81020000, 0x4c0000, 0x10000 }, /* WF_TOP_MISC_ON */
		{ 0x80010000, 0x4d4000, 0x01000 }, /* WF_AXIDMA */
		{ 0x83010000, 0x4e0000, 0x10000 }, /* WF_PHY_MAP4 */
		{ 0x88000000, 0x4f0000, 0x10000 }, /* WF_MCU_CFG_LS */
		{ 0x7c000000, 0x000000, 0x100000 }, /* CONN_INFRA */
	};
	const struct mt76_connac_reg_map *map = fixed_map;
	int i, n = ARRAY_SIZE(fixed_map);

	if (addr < 0x100000) {
		map = pcie_map;
		n = ARRAY_SIZE(pcie_map);
	}

	for (i = 0; i < n; i++) {
		if (addr >= map[i].phys && addr - map[i].phys < map[i].size)
			return map[i].maps + addr - map[i].phys;
	}

	dev_err_ratelimited(dev->mt76.dev, "unsupported register %08x\n", addr);

	return MT_SOC_INVALID_REG;
}

/*
 * Accesses to WFSYS while it is off hang the bus: ignore them, for the
 * paths that do not know the power state (debugfs, hwmon).
 */
static u32 mt7921a_reg_addr_on(struct mt792x_dev *dev, u32 addr)
{
	if (!to_mt7921a(dev)->wf_on)
		return MT_SOC_INVALID_REG;

	return mt7921a_reg_addr(dev, addr);
}

static u32 mt7921a_rr(struct mt76_dev *mdev, u32 offset)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	u32 addr = mt7921a_reg_addr_on(dev, offset);

	if (addr == MT_SOC_INVALID_REG)
		return ~0;

	return soc_rr(dev, addr);
}

static void mt7921a_wr(struct mt76_dev *mdev, u32 offset, u32 val)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	u32 addr = mt7921a_reg_addr_on(dev, offset);

	if (addr != MT_SOC_INVALID_REG)
		soc_wr(dev, addr, val);
}

static u32 mt7921a_rmw(struct mt76_dev *mdev, u32 offset, u32 mask, u32 val)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	u32 addr = mt7921a_reg_addr_on(dev, offset);

	if (addr == MT_SOC_INVALID_REG)
		return ~0;

	return soc_rmw(dev, addr, mask, val);
}

static void mt7921a_conninfra_sleep(struct mt792x_dev *dev)
{
	soc_rmw(dev, MT_SOC_CONN_HOST_WAKEUP_WF, BIT(0), 0);
	mutex_unlock(&to_mt7921a(dev)->conninfra_lock);
}

/*
 * Keep the CONN_INFRA off domain awake for the Wi-Fi function, until
 * mt7921a_conninfra_sleep(). The firmware interrupt thread does it too.
 */
static int mt7921a_conninfra_wakeup(struct mt792x_dev *dev)
{
	u32 val;
	int ret;

	mutex_lock(&to_mt7921a(dev)->conninfra_lock);
	soc_rmw(dev, MT_SOC_CONN_HOST_WAKEUP_WF, 0, BIT(0));
	/* the version reads valid too early */
	usleep_range(200, 300);

	ret = soc_poll(dev, MT_SOC_CFG_IP_VERSION, val,
		       val == MT_SOC_CONN_INFRA_VERSION, 1000, 11);
	if (ret)
		goto err;

	ret = soc_poll(dev, MT_SOC_CFG_ON_PWRCTRL1, val,
		       val & MT_SOC_CONN_INFRA_RDY, 500, 11);
	if (ret)
		goto err;

	return 0;

err:
	dev_err(dev->mt76.dev, "CONN_INFRA wakeup failed: %08x\n", val);
	mt7921a_conninfra_sleep(dev);

	return ret;
}

static void mt7921a_wf_remap(struct mt792x_dev *dev, u32 base)
{
	soc_wr(dev, MT_SOC_WF_AP2WF_REMAP_1, base);
}

/*
 * Power the Wi-Fi subsystem and release the Wi-Fi MCU; it runs the boot ROM
 * to its idle loop, from which the firmware is started.
 */
static int mt7921a_wf_power_on(struct mt792x_dev *dev)
{
	struct device *pdev = dev->mt76.dev;
	u32 val;
	int ret;

	ret = mt7921a_conninfra_wakeup(dev);
	if (ret)
		return ret;

	/* PTA clocks */
	soc_wr(dev, MT_SOC_CKGEN_COEX_0_SET, MT_SOC_CKGEN_COEX_0_PTA);
	soc_wr(dev, MT_SOC_CKGEN_COEX_1_SET, MT_SOC_CKGEN_COEX_1_PTA);

	/* hold the MCU in reset, drop the conn_infra/WFSYS sleep protection */
	soc_rmw(dev, MT_SOC_RGU_WF_CPU_SW_RST_B, BIT(0), 0);
	soc_rmw(dev, MT_SOC_CFG_ON_WF_SLP_CTRL, MT_SOC_WF_SLP_PROT_SW_EN, 0);

	soc_rmw(dev, MT_SOC_RGU_WF_TOP_PWR_CTL,
		MT_SOC_WF_TOP_PWR_KEY_MASK | MT_SOC_WF_TOP_PWR_ON,
		MT_SOC_WF_TOP_PWR_KEY | MT_SOC_WF_TOP_PWR_ON);

	ret = soc_poll(dev, MT_SOC_CONN_HOST_PWR_STATES, val,
		       val & MT_SOC_WF_RGU_OFF_HRESET_RST_B, 500, 11);
	if (ret) {
		dev_err(pdev, "WFSYS reset release failed: %08x\n", val);
		goto out;
	}

	/* WFSYS registers hang the bus until both protections are off */
	ret = soc_poll(dev, MT_SOC_CFG_ON_WF_SLP_STATUS, val,
		       !(val & (MT_SOC_WF2CONN_SLP_PROT_RDY |
				MT_SOC_CONN2WF_SLP_PROT_RDY)), 500, 101);
	if (ret) {
		dev_err(pdev, "WFSYS sleep protection still on: %08x\n", val);
		goto out;
	}

	ret = soc_poll(dev, MT_SOC_WF_TOP_SLPPROT_STATUS, val,
		       !(val & MT_SOC_WFDMA2CONN_TX_SLPPROT), 500, 101);
	if (!ret)
		ret = soc_poll(dev, MT_SOC_WF_TOP_SLPPROT_STATUS, val,
			       !(val & MT_SOC_WFDMA2CONN_RX_SLPPROT), 500, 101);
	if (ret) {
		dev_err(pdev, "WFDMA sleep protection still on: %08x\n", val);
		goto out;
	}

	ret = soc_poll(dev, MT_SOC_WF_TOP_CFG_IP_VERSION, val,
		       val == MT_SOC_WF_IP_VERSION, 500, 11);
	if (ret) {
		dev_err(pdev, "unexpected WFSYS version %08x\n", val);
		goto out;
	}

	/* AHB/APB bus timeout */
	soc_rmw(dev, MT_SOC_WF_MCU_BUSHANGCR, MT_SOC_BUS_HANG_TIME_LIMIT,
		FIELD_PREP(MT_SOC_BUS_HANG_TIME_LIMIT, MT_SOC_BUS_HANG_TIMEOUT));
	soc_rmw(dev, MT_SOC_WF_MCU_BUSHANGCR, 0,
		MT_SOC_BUS_HANG_DEBUG_EN | MT_SOC_BUS_HANG_DEBUG_CG_EN);

	/* MCU bus timeout, in debug_ctrl_ao */
	mt7921a_wf_remap(dev, MT_SOC_WF_DEBUG_CTRL_AO);
	soc_rmw(dev, MT_SOC_WF_PWA_CTRL0, 0, MT_SOC_PWA_DEBUG_CKEN);
	soc_rmw(dev, MT_SOC_WF_PWA_CTRL0, 0, MT_SOC_PWA_TIMEOUT_CLR);
	soc_rmw(dev, MT_SOC_WF_PWA_CTRL0, MT_SOC_PWA_TIMEOUT_CLR, 0);
	soc_rmw(dev, MT_SOC_WF_PWA_CTRL0, MT_SOC_PWA_TIMEOUT_THRES,
		FIELD_PREP(MT_SOC_PWA_TIMEOUT_THRES, MT_SOC_PWA_TIMEOUT));
	soc_rmw(dev, MT_SOC_WF_PWA_CTRL3, 0, MT_SOC_PWA_MASK_WFDMA_BUSY);

	/* route the driver own interrupt to the cirq debug selection */
	mt7921a_wf_remap(dev, MT_SOC_WF_CIRQ);
	soc_rmw(dev, MT_SOC_WF_CIRQ_DBGSEL, MT_SOC_CIRQ_DBGSEL,
		MT_SOC_CIRQ_DBGSEL_DRV_OWN);

	/*
	 * The vendor sequence enables the timeout with the window still on
	 * the cirq block; keep that order.
	 */
	soc_rmw(dev, MT_SOC_WF_PWA_CTRL0, 0,
		MT_SOC_PWA_DEBUG_EN | MT_SOC_PWA_DEBUG_CKEN |
		MT_SOC_PWA_DEBUG_EN_DEBUGTOP);

	/* report the MCU state in the host mailbox */
	soc_rmw(dev, MT_SOC_WF_ON_MONFLG_EN, 0, MT_SOC_WF_MONFLG_EN);
	soc_rmw(dev, MT_SOC_WF_ON_MONFLG_SEL, MT_SOC_WF_MONFLG_SEL,
		MT_SOC_WF_MONFLG_SEL_MAILBOX);

	soc_rmw(dev, MT_SOC_RGU_WF_CPU_SW_RST_B, 0, BIT(0));

	ret = soc_poll(dev, MT_SOC_WF_ON_MONFLG_OUT, val,
		       val == MT_SOC_WF_MCU_IDLE, 1000, 1001);
	if (ret)
		dev_err(pdev, "Wi-Fi MCU did not start: %08x, ROM index %08x\n",
			val, soc_rr(dev, MT_SOC_WF_TOP_ROMCODE_INDEX));

out:
	mt7921a_conninfra_sleep(dev);

	return ret;
}

/* Only touches CONN_INFRA, so it also unwinds a failed power-on. */
static void mt7921a_wf_power_off(struct mt792x_dev *dev)
{
	struct device *pdev = dev->mt76.dev;
	u32 val;

	if (mt7921a_conninfra_wakeup(dev))
		return;

	soc_rmw(dev, MT_SOC_CFG_ON_WF_SLP_CTRL, 0, MT_SOC_WF_SLP_PROT_SW_EN);

	if (soc_poll(dev, MT_SOC_CFG_ON_WF_SLP_STATUS, val,
		     val & MT_SOC_WFDMA2CONN_SLP_PROT_RDY, 500, 101))
		dev_err(pdev, "WFDMA sleep protection failed: %08x\n", val);

	if (soc_poll(dev, MT_SOC_CFG_ON_WF_SLP_STATUS, val,
		     val & (MT_SOC_WF2CONN_SLP_PROT_RDY |
			    MT_SOC_WF2CONN_SLP_PROT_HW_EN), 500, 101))
		dev_err(pdev, "WFSYS sleep protection failed: %08x\n", val);

	soc_rmw(dev, MT_SOC_RGU_WF_TOP_PWR_CTL,
		MT_SOC_WF_TOP_PWR_KEY_MASK | MT_SOC_WF_TOP_PWR_ON,
		MT_SOC_WF_TOP_PWR_KEY);

	if (soc_poll(dev, MT_SOC_CONN_HOST_PWR_STATES, val,
		     !(val & MT_SOC_WF_RGU_OFF_HRESET_RST_B), 500, 11)) {
		dev_err(pdev, "WFSYS reset failed: %08x\n", val);
		goto out;
	}

	/* release the hardware semaphores the MCU may hold */
	soc_rmw(dev, MT_SOC_RGU_SEMA_M0_SW_RST_B, BIT(0), 0);
	soc_rmw(dev, MT_SOC_RGU_SEMA_M0_SW_RST_B, 0, BIT(0));

	/* clear pending CCIF interrupts of the MCU */
	soc_rmw(dev, MT_SOC_CCIF4_PCCIF_ACK, 0, MT_SOC_CCIF_ACK_ALL);

	/* A-die clock of the Wi-Fi function */
	soc_rmw(dev, MT_SOC_WT_SLP_TOP_CK_1, MT_SOC_WT_SLP_TOP_CK_1_EN, 0);
	if (soc_poll(dev, MT_SOC_WT_SLP_TOP_CK_1, val,
		     !(val & MT_SOC_WT_SLP_TOP_CK_1_BSY), 500, 101))
		dev_err(pdev, "A-die clock off failed: %08x\n", val);

	/* clear the EMI and infra requests of the Wi-Fi function */
	val = soc_rr(dev, MT_SOC_CFG_EMI_CTL_WF) | MT_SOC_WF_EMI_REQ;
	soc_wr(dev, MT_SOC_CFG_EMI_CTL_WF, val);
	soc_wr(dev, MT_SOC_CFG_EMI_CTL_WF, val & ~MT_SOC_WF_EMI_REQ);
	val = soc_rr(dev, MT_SOC_CFG_EMI_CTL_WF) | MT_SOC_WF_INFRA_REQ;
	soc_wr(dev, MT_SOC_CFG_EMI_CTL_WF, val);
	soc_wr(dev, MT_SOC_CFG_EMI_CTL_WF, val & ~MT_SOC_WF_INFRA_REQ);

	soc_wr(dev, MT_SOC_CKGEN_COEX_0_CLR, MT_SOC_CKGEN_COEX_0_PTA);
	soc_wr(dev, MT_SOC_CKGEN_COEX_1_CLR, MT_SOC_CKGEN_COEX_1_PTA);

out:
	mt7921a_conninfra_sleep(dev);
}

static int mt7921a_fw_own(struct mt792x_dev *dev)
{
	u32 val;
	int ret;

	soc_wr(dev, MT_SOC_CONN_HOST_LPCTL, PCIE_LPCR_HOST_SET_OWN);
	ret = soc_poll(dev, MT_SOC_CONN_HOST_LPCTL, val,
		       val & PCIE_LPCR_HOST_OWN_SYNC, 1000, 50);
	if (ret)
		dev_err(dev->mt76.dev, "firmware own failed\n");

	return ret;
}

static int mt7921a_drv_own(struct mt792x_dev *dev)
{
	int i, ret;
	u32 val;

	/* the host CSR interrupts are in the CONN_INFRA off domain */
	ret = mt7921a_conninfra_wakeup(dev);
	if (ret)
		return ret;
	soc_wr(dev, MT_SOC_HOST_CSR_IRQ_EN, MT_SOC_HOST_CSR_IRQ_ALL);
	mt7921a_conninfra_sleep(dev);

	for (i = 0; i < MT792x_DRV_OWN_RETRY_COUNT; i++) {
		bool awake;

		/* select the driver own interrupt on the debug flags */
		soc_rmw(dev, MT_SOC_WF_ON_MONFLG_EN, 0, MT_SOC_WF_MONFLG_EN);
		soc_rmw(dev, MT_SOC_WF_ON_MONFLG_SEL, MT_SOC_WF_MONFLG_SEL,
			MT_SOC_WF_MONFLG_SEL_DRV_OWN);
		soc_rmw(dev, MT_SOC_WF_ON_MONFLG_EINT_SEL,
			MT_SOC_WF_MONFLG_EINT_SEL,
			MT_SOC_WF_MONFLG_EINT_DRV_OWN);

		awake = soc_rr(dev, MT_SOC_CONN_HOST_PWR_STATES) &
			MT_SOC_WF_MCU_AWAKE;
		soc_wr(dev, MT_SOC_CONN_HOST_LPCTL, PCIE_LPCR_HOST_CLR_OWN);

		/* a sleeping MCU is woken by an interrupt, check it fired */
		if (!awake) {
			usleep_range(160, 320);
			val = soc_rr(dev, MT_SOC_WF_ON_MONFLG_OUT);
			if ((val & MT_SOC_WF_EINT_ERR) == MT_SOC_WF_EINT_ERR)
				continue;
		}

		ret = soc_poll(dev, MT_SOC_CONN_HOST_LPCTL, val,
			       !(val & PCIE_LPCR_HOST_OWN_SYNC), 1000, 50);
		if (!ret)
			return 0;
	}

	dev_err(dev->mt76.dev, "driver own failed\n");

	return -EIO;
}

static void mt7921a_dma_prefetch(struct mt792x_dev *dev)
{
	static const struct {
		u32 reg;
		u16 base;
	} prefetch[] = {
		{ MT_WFDMA0_RX_RING0_EXT_CTRL, 0x000 },
		{ MT_WFDMA0_RX_RING1_EXT_CTRL, 0x040 },
		{ MT_WFDMA0_RX_RING2_EXT_CTRL, 0x080 },
		{ MT_WFDMA0_RX_RING3_EXT_CTRL, 0x0c0 },
		/* rings 4-7 rx and 8-10, 14 tx belong to the modem */
		{ MT_WFDMA0_RX_RING4_EXT_CTRL, 0x100 },
		{ MT_WFDMA0_RX_RING5_EXT_CTRL, 0x140 },
		{ MT_WFDMA0_RX_RING6_EXT_CTRL, 0x180 },
		{ MT_WFDMA0_RX_RING7_EXT_CTRL, 0x1c0 },
		{ MT_WFDMA0_TX_RING0_EXT_CTRL, 0x200 },
		{ MT_WFDMA0_TX_RING1_EXT_CTRL, 0x240 },
		{ MT_WFDMA0_TX_RING2_EXT_CTRL, 0x280 },
		{ MT_WFDMA0_TX_RING15_EXT_CTRL, 0x2c0 },
		{ MT_WFDMA0_TX_RING16_EXT_CTRL, 0x300 },
		{ MT_WFDMA0(0x620), 0x340 },	/* tx ring 8 */
		{ MT_WFDMA0(0x624), 0x380 },	/* tx ring 9 */
		{ MT_WFDMA0(0x628), 0x3c0 },	/* tx ring 10 */
		{ MT_WFDMA0(0x638), 0x400 },	/* tx ring 14 */
	};
	int i;

	mt76_clear(dev, MT_WFDMA0_GLO_CFG,
		   MT_WFDMA0_GLO_CFG_CSR_DISP_BASE_PTR_CHAIN_EN);

	for (i = 0; i < ARRAY_SIZE(prefetch); i++)
		mt76_wr(dev, prefetch[i].reg,
			MT_SOC_PREFETCH(prefetch[i].base, 0x4));

	/* modem rx rings at high interrupt priority */
	mt76_set(dev, MT_WFDMA0_INT_RX_PRI, GENMASK(7, 4));
}

/*
 * The DMA scheduler reserves pages of the firmware packet buffer per ring
 * group and only fetches what fits. The command ring has a group of its
 * own, sized for a few commands: the firmware stops taking commands for
 * good when they overflow it, so the scheduler must hold them back. The
 * boot ROM does not give the pages of its commands back: the scheduler is
 * only enabled once the firmware runs, until the next DMA reset.
 */
void mt7921a_dmashdl_init(struct mt792x_dev *dev)
{
	int i;

	mt76_rmw(dev, MT_DMASHDL_PKT_MAX_SIZE,
		 MT_DMASHDL_PKT_MAX_SIZE_PLE | MT_DMASHDL_PKT_MAX_SIZE_PSE,
		 FIELD_PREP(MT_DMASHDL_PKT_MAX_SIZE_PLE, 0x1) |
		 FIELD_PREP(MT_DMASHDL_PKT_MAX_SIZE_PSE, 0x18));

	/* refill only the data groups 0-3 */
	mt76_rmw(dev, MT_DMASHDL_REFILL, MT_DMASHDL_REFILL_MASK, 0xfff00000);

	for (i = 0; i < 16; i++) {
		u32 min = 0, max = 0;

		if (i < 4) {
			min = 0x10;
			max = i < 3 ? 0x200 : 0x1ff;
		} else if (i == 15) {
			/* commands */
			min = 0x30;
			max = 0x30;
		}

		mt76_wr(dev, MT_DMASHDL_GROUP_QUOTA(i),
			FIELD_PREP(MT_DMASHDL_GROUP_QUOTA_MIN, min) |
			FIELD_PREP(MT_DMASHDL_GROUP_QUOTA_MAX, max));
	}

	/* LMAC queues to groups: AC0-2 group 0, AC3 group 2, band 1 group 1 */
	mt76_wr(dev, MT_DMASHDL_Q_MAP(0), 0x21112000);
	mt76_wr(dev, MT_DMASHDL_Q_MAP(1), 0x21112000);
	mt76_wr(dev, MT_DMASHDL_Q_MAP(2), 0x11111000);
	mt76_wr(dev, MT_DMASHDL_Q_MAP(3), 0x11111000);

	mt76_wr(dev, MT_DMASHDL_SCHED_SET(0), 0x76543210);
	mt76_wr(dev, MT_DMASHDL_SCHED_SET(1), 0xfedcba98);

	mt76_clear(dev, MT_DMASHDL_PAGE, MT_DMASHDL_GROUP_SEQ_ORDER);

	/* rings 0-2 and the command ring 15 are in use */
	mt76_rmw(dev, MT_DMASHDL_OPTIONAL, GENMASK(23, 0),
		 FIELD_PREP(GENMASK(23, 16), 4) | 0x8007);

	mt76_set(dev, MT_WFDMA0_GLO_CFG_EXT0, MT_WFDMA0_CSR_TX_DMASHDL_ENABLE);
	mt76_clear(dev, MT_DMASHDL_SW_CONTROL, MT_DMASHDL_DMASHDL_BYPASS);
}

static void mt7921a_dma_enable(struct mt792x_dev *dev)
{
	mt7921a_dma_prefetch(dev);

	mt76_wr(dev, MT_WFDMA0_RST_DTX_PTR, ~0);
	mt76_wr(dev, MT_WFDMA0_RST_DRX_PTR, ~0);

	/*
	 * Cleared like in the vendor driver: the AXI buffer ready bypass
	 * (FIFO_DIS_CHECK on PCIe), the receive DDONE write back and the
	 * loopback queue select.
	 */
	mt76_clear(dev, MT_WFDMA0_GLO_CFG,
		   MT_WFDMA0_GLO_CFG_FIFO_DIS_CHECK |
		   MT_WFDMA0_GLO_CFG_RX_WB_DDONE |
		   MT_WFDMA0_GLO_CFG_CSR_LBK_RX_Q_SEL_EN);
	mt76_set(dev, MT_WFDMA0_GLO_CFG,
		 FIELD_PREP(MT_WFDMA0_GLO_CFG_DMA_SIZE, 3) |
		 MT_WFDMA0_GLO_CFG_TX_WB_DDONE |
		 MT_WFDMA0_GLO_CFG_FIFO_LITTLE_ENDIAN |
		 MT_WFDMA0_GLO_CFG_CLK_GAT_DIS |
		 MT_WFDMA0_GLO_CFG_OMIT_TX_INFO |
		 MT_WFDMA0_GLO_CFG_CSR_DISP_BASE_PTR_CHAIN_EN |
		 MT_WFDMA0_GLO_CFG_OMIT_RX_INFO_PFET2);

	mt76_connac_irq_enable(&dev->mt76,
			       dev->irq_map->tx.all_complete_mask |
			       dev->irq_map->rx.data_complete_mask |
			       dev->irq_map->rx.wm_complete_mask |
			       dev->irq_map->rx.wm2_complete_mask |
			       MT_INT_MCU_CMD);

	/* cleared when the WFDMA loses its state in deep sleep */
	mt76_set(dev, MT_WFDMA_DUMMY_CR, MT_WFDMA_NEED_REINIT);

	/* bit 10 is a dummy flag the vendor driver sets with the enables */
	mt76_set(dev, MT_WFDMA0_GLO_CFG,
		 MT_WFDMA0_GLO_CFG_TX_DMA_EN | MT_WFDMA0_GLO_CFG_RX_DMA_EN |
		 MT_SOC_GLO_CFG_WFDMA_DUMMY | MT_WFDMA0_GLO_CFG_ADDR_EXT_EN);
}

static int mt7921a_dma_init(struct mt792x_dev *dev)
{
	struct mt76_dev *mdev = &dev->mt76;
	struct mt76_queue *q;
	int i, ret;

	mt76_dma_attach(mdev);

	ret = mt792x_dma_disable(dev, true);
	if (ret)
		return ret;

	ret = mt76_connac_init_tx_queues(dev->phy.mt76, MT7921_TXQ_BAND0,
					 MT_SOC_TX_RING_SIZE,
					 MT_SOC_TX_RING_BASE, NULL, 0);
	if (ret)
		return ret;

	/* commands are copied to per-descriptor buffers in the pool */
	q = devm_kzalloc(mdev->dev, sizeof(*q), GFP_KERNEL);
	if (!q)
		return -ENOMEM;

	ret = mt76_queue_alloc(dev, q, MT_SOC_TXQ_MCU_WM,
			       MT_SOC_TX_MCU_RING_SIZE, MT_SOC_MCU_BUF_SIZE,
			       MT_SOC_TX_RING_BASE);
	if (ret)
		return ret;

	mdev->q_mcu[MT_MCUQ_WM] = q;

	ret = mt76_queue_alloc(dev, &mdev->q_rx[MT_RXQ_MAIN], MT_SOC_RXQ_DATA,
			       MT_SOC_RX_RING_SIZE, MT_RX_BUF_SIZE,
			       MT_SOC_RX_RING_BASE);
	if (ret)
		goto err_free_pools;

	ret = mt76_queue_alloc(dev, &mdev->q_rx[MT_RXQ_MCU], MT_SOC_RXQ_MCU,
			       MT_SOC_RX_MCU_RING_SIZE, MT_RX_BUF_SIZE,
			       MT_SOC_RX_RING_BASE);
	if (ret)
		goto err_free_pools;

	ret = mt76_queue_alloc(dev, &mdev->q_rx[MT_RXQ_MCU_WA],
			       MT_SOC_RXQ_TXFREE, MT_SOC_RX_MCU_RING_SIZE,
			       MT_RX_BUF_SIZE, MT_SOC_RX_RING_BASE);
	if (ret)
		goto err_free_pools;

	ret = mt76_init_queues(dev, mt792x_poll_rx);
	if (ret < 0)
		goto err_free_pools;

	netif_napi_add_tx(mdev->tx_napi_dev, &mdev->tx_napi, mt792x_poll_tx);
	napi_enable(&mdev->tx_napi);

	mt7921a_dma_enable(dev);

	return 0;

err_free_pools:
	/* the receive page pools are not device managed */
	mt76_for_each_q_rx(mdev, i)
		page_pool_destroy(mdev->q_rx[i].page_pool);

	return ret;
}

/*
 * Free the rings, which were flushed when WFSYS was last powered, without
 * touching WFSYS: the DMA cleanup would reprogram the transmit rings.
 */
static void mt7921a_dma_free(struct mt792x_dev *dev)
{
	int i;

	for (i = 0; i < __MT_TXQ_MAX; i++)
		dev->mphy.q_tx[i] = NULL;
	for (i = 0; i < __MT_MCUQ_MAX; i++)
		dev->mt76.q_mcu[i] = NULL;

	/* the cleanup stops the transmit worker and NAPI itself */
	mt76_worker_teardown(&dev->mt76.tx_worker);
	napi_enable(&dev->mt76.tx_napi);
	mt76_dma_cleanup(&dev->mt76);
}

/* stop the DMA and drop what the rings hold, with WFSYS awake */
static void mt7921a_dma_flush(struct mt792x_dev *dev)
{
	int i;

	mt792x_dma_disable(dev, true);

	for (i = 0; i < __MT_TXQ_MAX; i++)
		mt76_queue_tx_cleanup(dev, dev->mphy.q_tx[i], true);
	for (i = 0; i < __MT_MCUQ_MAX; i++)
		mt76_queue_tx_cleanup(dev, dev->mt76.q_mcu[i], true);
	mt76_for_each_q_rx(&dev->mt76, i)
		mt76_queue_rx_cleanup(dev, &dev->mt76.q_rx[i]);

	mt76_connac2_tx_token_put(&dev->mt76);
	idr_init(&dev->mt76.token);
}

static void mt7921a_dma_tx_reset(struct mt792x_dev *dev)
{
	int i;

	/* the data access categories share one ring */
	mt76_queue_tx_cleanup(dev, dev->mphy.q_tx[MT_TXQ_BE], true);
	mt76_queue_reset(dev, dev->mphy.q_tx[MT_TXQ_BE], true);

	for (i = 0; i < __MT_MCUQ_MAX; i++) {
		mt76_queue_tx_cleanup(dev, dev->mt76.q_mcu[i], true);
		mt76_queue_reset(dev, dev->mt76.q_mcu[i], true);
	}
}

/* start the DMA of a freshly powered WFSYS with clean rings */
static int mt7921a_dma_restart(struct mt792x_dev *dev)
{
	int i, ret;

	ret = mt792x_dma_disable(dev, true);
	if (ret)
		return ret;

	for (i = 0; i < __MT_TXQ_MAX; i++)
		mt76_queue_reset(dev, dev->mphy.q_tx[i], true);
	for (i = 0; i < __MT_MCUQ_MAX; i++)
		mt76_queue_reset(dev, dev->mt76.q_mcu[i], true);
	mt76_for_each_q_rx(&dev->mt76, i)
		mt76_queue_reset(dev, &dev->mt76.q_rx[i], true);

	mt76_tx_status_check(&dev->mt76, true);

	mt7921a_dma_enable(dev);

	mt76_for_each_q_rx(&dev->mt76, i)
		mt76_queue_rx_reset(dev, i);

	return 0;
}

/*
 * Runtime power save: while the host leaves the device idle, the firmware
 * owns it and lets WFSYS and CONN_INFRA sleep. The WFDMA registers are only
 * reachable in driver own.
 */
static int mt7921a_pm_fw_own(struct mt792x_dev *dev)
{
	struct mt76_connac_pm *pm = &dev->pm;
	struct mt76_dev *mdev = &dev->mt76;
	int i, ret;

	/* the radio is off: the driver own step only clears the state */
	if (!to_mt7921a(dev)->wf_on)
		return 0;

	/*
	 * A frame came in meanwhile: keep the device awake. The NAPI poll
	 * finds it in power save and takes it out through the wake work,
	 * which also restarts the MAC work the power save work stops.
	 */
	mt76_for_each_q_rx(mdev, i) {
		struct mt76_queue *q = &mdev->q_rx[i];

		if (readl(&q->regs->dma_idx) != q->tail) {
			local_bh_disable();
			napi_schedule(&mdev->napi[i]);
			local_bh_enable();
			return 0;
		}
	}

	/* reap what was sent, deep sleep resets the transmit ring indexes */
	mt76_connac_tx_cleanup(mdev);
	mt76_queue_tx_cleanup(dev, dev->mphy.q_tx[MT_TXQ_BE], false);

	ret = mt7921a_fw_own(dev);
	if (ret) {
		clear_bit(MT76_STATE_PM, &dev->mphy.state);
		return ret;
	}

	pm->stats.last_doze_event = jiffies;
	pm->stats.awake_time += pm->stats.last_doze_event -
				pm->stats.last_wake_event;

	return 0;
}

static int mt7921a_pm_drv_own(struct mt792x_dev *dev)
{
	struct mt76_connac_pm *pm = &dev->pm;
	int ret;

	if (to_mt7921a(dev)->wf_on) {
		ret = mt7921a_drv_own(dev);
		if (ret)
			return ret;

		/*
		 * Deep sleep resets the transmit ring indexes; the hardware
		 * restores the other WFDMA settings. What was sent was reaped
		 * before the firmware own.
		 */
		if (mt792x_dma_need_reinit(dev)) {
			mt7921a_dma_tx_reset(dev);
			mt76_set(dev, MT_WFDMA_DUMMY_CR, MT_WFDMA_NEED_REINIT);
			pm->stats.lp_wake++;
		}
	}

	clear_bit(MT76_STATE_PM, &dev->mphy.state);
	pm->stats.last_wake_event = jiffies;
	pm->stats.doze_time += pm->stats.last_wake_event -
			       pm->stats.last_doze_event;

	return 0;
}

static irqreturn_t mt7921a_irq_handler(int irq, void *data)
{
	struct mt792x_dev *dev = data;

	/* in firmware own, the interrupt status needs driver own first */
	if (test_bit(MT76_STATE_PM, &dev->mphy.state))
		return IRQ_WAKE_THREAD;

	return mt792x_irq_handler(irq, data);
}

static irqreturn_t mt7921a_irq_thread(int irq, void *data)
{
	struct mt792x_dev *dev = data;

	mt76_connac_pm_wake(&dev->mphy, &dev->pm);
	if (!test_bit(MT76_STATE_PM, &dev->mphy.state)) {
		/* run it before the interrupt is unmasked again */
		local_bh_disable();
		tasklet_schedule(&dev->mt76.irq_tasklet);
		local_bh_enable();
	}
	mt76_connac_power_save_sched(&dev->mphy, &dev->pm);

	return IRQ_HANDLED;
}

/* power WFSYS up and take the MCU over from its boot ROM */
static int mt7921a_wf_start(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int ret;

	ret = mt7921a_wf_power_on(dev);
	if (ret)
		goto err;

	sdev->wf_on = true;

	/* the MCU starts in driver own; hand it over to keep both in sync */
	if (!(soc_rr(dev, MT_SOC_CONN_HOST_LPCTL) & PCIE_LPCR_HOST_OWN_SYNC)) {
		ret = mt7921a_fw_own(dev);
		if (ret)
			goto err;
	}

	ret = mt7921a_drv_own(dev);
	if (ret)
		goto err;

	return 0;

err:
	sdev->wf_on = false;
	mt7921a_wf_power_off(dev);

	return ret;
}

static void mt7921a_wf_stop(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);

	if (!sdev->wf_on)
		return;

	sdev->wf_on = false;
	mt7921a_wf_power_off(dev);
}

/* stop everything that reaches the WFDMA from the host side */
static void mt7921a_hif_stop(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int i;

	disable_irq(sdev->irq);
	disable_irq(sdev->ccif_irq);
	tasklet_disable(&dev->mt76.irq_tasklet);
	dev->bus_ops->wr(&dev->mt76, dev->irq_map->host_irq_enable, 0);

	mt76_worker_disable(&dev->mt76.tx_worker);
	mt76_for_each_q_rx(&dev->mt76, i)
		napi_disable(&dev->mt76.napi[i]);
	napi_disable(&dev->mt76.tx_napi);

	sdev->hif_on = false;
}

static void mt7921a_hif_start(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int i;

	sdev->hif_on = true;

	mt76_for_each_q_rx(&dev->mt76, i)
		napi_enable(&dev->mt76.napi[i]);
	napi_enable(&dev->mt76.tx_napi);
	mt76_worker_enable(&dev->mt76.tx_worker);

	tasklet_enable(&dev->mt76.irq_tasklet);
	enable_irq(sdev->ccif_irq);
	enable_irq(sdev->irq);

	local_bh_disable();
	mt76_for_each_q_rx(&dev->mt76, i)
		napi_schedule(&dev->mt76.napi[i]);
	napi_schedule(&dev->mt76.tx_napi);
	local_bh_enable();
}

/* Stop the firmware and power WFSYS down, with the device awake. */
static void mt7921a_hw_stop(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);

	if (sdev->hif_on) {
		mt7921a_hif_stop(dev);
		mt7921a_dma_flush(dev);
	}

	clear_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state);
	mt7921a_wf_stop(dev);
}

/* Power WFSYS up with the DMA running and the MCU in its boot ROM. */
static int mt7921a_hw_power_up(struct mt792x_dev *dev)
{
	int ret;

	ret = mt7921a_wf_start(dev);
	if (ret)
		return ret;

	ret = mt7921a_dma_restart(dev);
	if (ret) {
		mt7921a_wf_stop(dev);
		return ret;
	}

	mt7921a_hif_start(dev);

	dev->fw_assert = false;
	clear_bit(MT76_MCU_RESET, &dev->mphy.state);
	clear_bit(MT76_STATE_PM, &dev->mphy.state);

	return 0;
}

/* Power WFSYS up and start the firmware; on failure, power it down again. */
static int mt7921a_hw_start(struct mt792x_dev *dev)
{
	int ret;

	ret = mt7921a_hw_power_up(dev);
	if (ret)
		return ret;

	ret = mt7921a_mcu_init(dev);
	if (!ret)
		ret = mt7921_mac_init(dev);
	if (ret)
		mt7921a_hw_stop(dev);

	return ret;
}

/* restart the Wi-Fi MCU from its boot ROM with clean rings */
static int mt7921a_init_reset(struct mt792x_dev *dev)
{
	mt7921a_hw_stop(dev);

	return mt7921a_hw_power_up(dev);
}

static int mt7921a_mac_reset(struct mt792x_dev *dev)
{
	int err;

	/* a reset queued before the radio was switched off has no work */
	if (!to_mt7921a(dev)->started)
		return 0;

	/* the WFDMA registers are only reachable in driver own */
	mt792x_mcu_drv_pmctrl(dev);

	mt76_connac_free_pending_tx_skbs(&dev->pm, NULL);

	set_bit(MT76_MCU_RESET, &dev->mphy.state);
	wake_up(&dev->mt76.mcu.wait);
	skb_queue_purge(&dev->mt76.mcu.res_q);

	mt76_txq_schedule_all(&dev->mphy);

	mt7921a_hw_stop(dev);

	err = mt7921a_hw_start(dev);
	if (err)
		return err;

	return __mt7921_start(&dev->phy);
}

/*
 * The firmware raises the software interrupt to ask for a reset after an
 * assert. It also signals log events, which are not used.
 */
static irqreturn_t mt7921a_ccif_irq(int irq, void *data)
{
	struct mt792x_dev *dev = data;
	u32 status;

	if (mt7921a_conninfra_wakeup(dev))
		return IRQ_NONE;

	status = soc_rr(dev, MT_SOC_CCIF4_PCCIF_RCHNUM);
	soc_wr(dev, MT_SOC_CCIF4_PCCIF_ACK, status);
	mt7921a_conninfra_sleep(dev);

	if (status & (MT_SOC_CCIF_SUBSYS_RESET | MT_SOC_CCIF_WHOLE_RESET)) {
		dev_err(dev->mt76.dev, "firmware reset request: %x\n", status);
		dev->fw_assert = true;
		mt792x_reset(&dev->mt76);
	}

	return status ? IRQ_HANDLED : IRQ_NONE;
}

static void mt7921a_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

/*
 * CONNSYS only stays powered for the Wi-Fi function while mac80211 runs the
 * device: the firmware is started when the device is started and the Wi-Fi
 * MCU and its share of CONNSYS are powered off when it is stopped, which
 * includes system suspend.
 */
static int mt7921a_radio_on(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int ret;

	lockdep_assert_held(&dev->mt76.mutex);

	if (sdev->wf_on)
		return 0;

	ret = mtk_consys_power_on(sdev->consys, MTK_CONSYS_RADIO_WIFI);
	if (ret)
		return ret;

	ret = mt7921a_hw_start(dev);
	if (ret) {
		mtk_consys_power_off(sdev->consys, MTK_CONSYS_RADIO_WIFI);
		return ret;
	}

	dev->pm.suspended = false;

	return 0;
}

static void mt7921a_radio_off(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);

	lockdep_assert_held(&dev->mt76.mutex);

	/* no more power save or reset work, and the MCU awake */
	dev->pm.suspended = true;
	cancel_delayed_work_sync(&dev->pm.ps_work);
	mt792x_mcu_drv_pmctrl(dev);
	/* nothing queues it again with the device awake; let it finish */
	cancel_work_sync(&dev->pm.wake_work);

	mt7921a_hw_stop(dev);
	clear_bit(MT76_STATE_PM, &dev->mphy.state);
	mtk_consys_power_off(sdev->consys, MTK_CONSYS_RADIO_WIFI);
}

static int mt7921a_start(struct ieee80211_hw *hw)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int ret;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7921a_radio_on(dev);
	sdev->started = !ret;
	mutex_unlock(&dev->mt76.mutex);
	if (ret)
		return ret;

	/* apply a regulatory change that came while the radio was off */
	mt7921_mcu_regd_update(dev, dev->mt76.alpha2, dev->country_ie_env);

	ret = mt7921_ops.start(hw);
	if (ret) {
		mutex_lock(&dev->mt76.mutex);
		sdev->started = false;
		mt7921a_radio_off(dev);
		mutex_unlock(&dev->mt76.mutex);
	}

	return ret;
}

static void mt7921a_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt7921a_dev *sdev = to_mt7921a(dev);

	mt7921_ops.stop(hw, suspend);

	mutex_lock(&dev->mt76.mutex);
	sdev->started = false;
	mt7921a_radio_off(dev);
	mutex_unlock(&dev->mt76.mutex);
}

static int mt7921a_probe(struct platform_device *pdev)
{
	static const struct mt76_driver_ops drv_ops = {
		/* txwi_size = txd size + txp size */
		.txwi_size = MT_TXD_SIZE + sizeof(struct mt76_connac_hw_txp),
		.drv_flags = MT_DRV_TXWI_NO_FREE | MT_DRV_HW_MGMT_TXQ |
			     MT_DRV_AMSDU_OFFLOAD | MT_DRV_DMA_BOUNCE,
		.survey_flags = SURVEY_INFO_TIME_TX |
				SURVEY_INFO_TIME_RX |
				SURVEY_INFO_TIME_BSS_RX,
		.token_size = MT_SOC_TOKEN_SIZE,
		.tx_prepare_skb = mt7921_mmio_tx_prepare_skb,
		.tx_complete_skb = mt76_connac_tx_complete_skb,
		.rx_check = mt7921_rx_check,
		.rx_skb = mt7921_queue_rx_skb,
		.rx_poll_complete = mt792x_rx_poll_complete,
		.sta_add = mt7921_mac_sta_add,
		.sta_event = mt7921_mac_sta_event,
		.sta_remove = mt7921_mac_sta_remove,
		.update_survey = mt792x_update_channel,
		.set_channel = mt7921_set_channel,
	};
	static const struct mt792x_hif_ops mt7921a_hif_ops = {
		.init_reset = mt7921a_init_reset,
		.reset = mt7921a_mac_reset,
		.mcu_init = mt7921a_mcu_init,
		.drv_own = mt7921a_pm_drv_own,
		.fw_own = mt7921a_pm_fw_own,
	};
	static const struct mt792x_irq_map irq_map = {
		.host_irq_enable = MT_SOC_HOST_INT_ENA,
		.tx = {
			.all_complete_mask = MT_SOC_INT_TX_DONE_MCU |
					     MT_SOC_INT_TX_DONE_DATA,
			.mcu_complete_mask = MT_SOC_INT_TX_DONE_MCU,
		},
		.rx = {
			.data_complete_mask = MT_SOC_INT_RX_DONE_DATA,
			.wm_complete_mask = MT_SOC_INT_RX_DONE_MCU,
			.wm2_complete_mask = MT_SOC_INT_RX_DONE_TXFREE,
		},
	};
	struct device *dev = &pdev->dev;
	struct ieee80211_ops *ops;
	struct mt76_bus_ops *bus_ops;
	struct mt7921a_dev *sdev;
	struct mt792x_dev *mdev;
	struct mt76_dev *mt76;
	struct mtk_consys *consys;
	void __iomem *regs, *wfsys;
	struct resource *res;
	const char *nvram;
	int irq, ccif_irq, ret;
	u8 features;

	consys = devm_mtk_consys_get(dev);
	if (IS_ERR(consys))
		return dev_err_probe(dev, PTR_ERR(consys),
				     "failed to get the connectivity subsystem\n");

	/* the boot loader carves out the memory the WFDMA can reach */
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no DMA memory pool\n");

	ret = devm_add_action_or_reset(dev, mt7921a_release_mem, dev);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ccif_irq = platform_get_irq(pdev, 1);
	if (ccif_irq < 0)
		return ccif_irq;

	regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	if (resource_size(res) < MT_SOC_WFDMA_SIZE)
		return -EINVAL;

	wfsys = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
	if (IS_ERR(wfsys))
		return PTR_ERR(wfsys);
	if (resource_size(res) < MT_SOC_WFSYS_SIZE)
		return -EINVAL;

	/* the firmware schedules channels itself (CNM) */
	features = MT792x_FW_CAP_CNM;
	ops = mt792x_get_mac80211_ops(dev, &mt7921_ops, NULL, &features);
	if (!ops)
		return -ENOMEM;

	mt76 = mt76_alloc_device(dev, sizeof(*sdev), ops, &drv_ops);
	if (!mt76)
		return -ENOMEM;

	mdev = container_of(mt76, struct mt792x_dev, mt76);
	sdev = to_mt7921a(mdev);
	sdev->consys = consys;
	sdev->conn = mtk_consys_get_regmap(consys);
	sdev->wfsys = wfsys;
	sdev->irq = irq;
	sdev->ccif_irq = ccif_irq;
	mutex_init(&sdev->conninfra_lock);
	platform_set_drvdata(pdev, mdev);

	nvram = of_device_get_match_data(dev);
	of_property_read_string(dev->of_node, "firmware-name", &nvram);
	ret = mt7921a_load_nvram(mdev, nvram);
	if (ret) {
		dev_err_probe(dev, ret, "no calibration data (%s)\n", nvram);
		goto err_free_dev;
	}

	mdev->fw_features = features;
	mdev->legacy_mcu = true;
	mdev->hif_ops = &mt7921a_hif_ops;
	mdev->irq_map = &irq_map;
	mt76_mmio_init(&mdev->mt76, regs);
	tasklet_init(&mdev->mt76.irq_tasklet, mt792x_irq_tasklet,
		     (unsigned long)mdev);

	mdev->phy.dev = mdev;
	mdev->phy.mt76 = &mdev->mt76.phy;
	mdev->mt76.phy.priv = &mdev->phy;
	mdev->bus_ops = mdev->mt76.bus;
	bus_ops = devm_kmemdup(dev, mdev->bus_ops, sizeof(*bus_ops),
			       GFP_KERNEL);
	if (!bus_ops) {
		ret = -ENOMEM;
		goto err_free_dev;
	}

	bus_ops->rr = mt7921a_rr;
	bus_ops->wr = mt7921a_wr;
	bus_ops->rmw = mt7921a_rmw;
	mdev->mt76.bus = bus_ops;

	ops->start = mt7921a_start;
	ops->stop = mt7921a_stop;

	ret = mtk_consys_power_on(consys, MTK_CONSYS_RADIO_WIFI);
	if (ret)
		goto err_free_dev;

	ret = mt7921a_wf_start(mdev);
	if (ret)
		goto err_consys_off;

	mdev->mt76.rev = (MT_SOC_CHIP_ID << 16) |
			 FIELD_GET(MT_SOC_WF_HW_REV,
				   mt76_rr(mdev, MT_SOC_WF_TOP_HVR));
	dev_info(dev, "ASIC revision: %04x\n", mdev->mt76.rev);

	mdev->bus_ops->wr(&mdev->mt76, irq_map.host_irq_enable, 0);

	ret = devm_request_threaded_irq(dev, irq, mt7921a_irq_handler,
					mt7921a_irq_thread, IRQF_ONESHOT,
					KBUILD_MODNAME, mdev);
	if (ret)
		goto err_wf_stop;

	ret = devm_request_threaded_irq(dev, ccif_irq, NULL, mt7921a_ccif_irq,
					IRQF_ONESHOT, KBUILD_MODNAME, mdev);
	if (ret)
		goto err_free_irq;

	ret = mt7921a_dma_init(mdev);
	if (ret)
		goto err_free_ccif_irq;

	sdev->hif_on = true;

	ret = mt7921_register_device(mdev);
	if (ret)
		goto err_dma_cleanup;

	/* the radio stays off until mac80211 starts the device */
	flush_work(&mdev->init_work);
	mutex_lock(&mdev->mt76.mutex);
	if (!sdev->started)
		mt7921a_radio_off(mdev);
	mutex_unlock(&mdev->mt76.mutex);

	return 0;

err_dma_cleanup:
	mt7921a_hw_stop(mdev);
	mt7921a_dma_free(mdev);
err_free_ccif_irq:
	devm_free_irq(dev, ccif_irq, mdev);
err_free_irq:
	devm_free_irq(dev, irq, mdev);
err_wf_stop:
	mt7921a_wf_stop(mdev);
err_consys_off:
	mtk_consys_power_off(consys, MTK_CONSYS_RADIO_WIFI);
err_free_dev:
	mt76_free_device(&mdev->mt76);

	return ret;
}

static void mt7921a_remove(struct platform_device *pdev)
{
	struct mt792x_dev *dev = platform_get_drvdata(pdev);
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	struct mt76_connac_pm *pm = &dev->pm;

	cancel_work_sync(&dev->init_work);
	mt76_unregister_device(&dev->mt76);
	cancel_delayed_work_sync(&pm->ps_work);
	cancel_work_sync(&pm->wake_work);
	cancel_work_sync(&dev->reset_work);
	cancel_work_sync(&dev->legacy_ba_work);
	skb_queue_purge(&dev->legacy_ba_events);

	mutex_lock(&dev->mt76.mutex);
	mt7921a_radio_off(dev);
	mutex_unlock(&dev->mt76.mutex);

	set_bit(MT76_REMOVED, &dev->mphy.state);
	devm_free_irq(&pdev->dev, sdev->irq, dev);
	devm_free_irq(&pdev->dev, sdev->ccif_irq, dev);

	mt7921a_dma_free(dev);
	skb_queue_purge(&dev->mt76.mcu.res_q);

	kvfree(sdev->cal);
	mt76_free_device(&dev->mt76);
}

static const struct of_device_id mt7921a_of_match[] = {
	{ .compatible = "mediatek,mt6878-wifi", .data = "mediatek/mt6878/WIFI" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt7921a_of_match);

static struct platform_driver mt7921a_driver = {
	.driver = {
		.name = KBUILD_MODNAME,
		.of_match_table = mt7921a_of_match,
		/* the probe starts and calibrates the radio once */
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = mt7921a_probe,
	.remove = mt7921a_remove,
};
module_platform_driver(mt7921a_driver);

MODULE_FIRMWARE("mediatek/mt6878/WIFI");
MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 connectivity subsystem Wi-Fi driver");
MODULE_LICENSE("Dual BSD/GPL");
