// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 connectivity subsystem (CONNSYS) power control
 *
 * CONNSYS runs the Wi-Fi, Bluetooth and GNSS processors. Its infrastructure,
 * CONN_INFRA, sits in the CONN power domain and drives the radio front end
 * in an external MT6637 analog die (A-die), which it reaches over an RF-SPI
 * master. The first radio that is switched on brings CONN_INFRA and the
 * A-die up: PMIC supplies, interface pins, power domain, firmware memory
 * remap, CONN_INFRA and A-die configuration, calibration and low power
 * settings. Further radios only get their share of the A-die clock
 * buffers; the last one off powers everything down again. The radio
 * drivers start their processors themselves.
 *
 * The sequences and register values are those of MediaTek's conninfra
 * driver for MT6878 with the MT6637 A-die.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/spinlock.h>

/* CONN_INFRA register blocks, as offsets into the register region */
#define CONN_RGU_ON			0x00000
#define CONN_CFG_ON			0x01000
#define CONN_WT_SLP			0x03000
#define CONN_BUS_CR_ON			0x0e000
#define CONN_CFG			0x11000
#define CONN_CLKGEN_TOP			0x12000
#define CONN_THERM_CTL			0x40000
#define CONN_AFE_CTL			0x41000
#define CONN_RFSPI			0x42000
#define CONN_BUS_CR			0x4b000
#define CONN_OFF_DEBUG_CTRL_AO		0x4d000
#define CONN_SYSRAM			0x50000
#define CONN_HOST_CSR_TOP		0x60000
#define CONN_SEMAPHORE			0x70000

/* conn_infra_rgu_on */
#define RGU_OFF_TOP_PWR_CTL		(CONN_RGU_ON + 0x000)
#define RGU_WFSYS_ON_TOP_PWR_CTL	(CONN_RGU_ON + 0x010)
#define RGU_BGFSYS_ON_TOP_PWR_CTL	(CONN_RGU_ON + 0x020)
#define  RGU_PWR_CTL_KEY		GENMASK(31, 16)
#define  RGU_OFF_TOP_KEY		0x494e	/* "IN" */
#define  RGU_BGFSYS_KEY			0x4254	/* "BT" */
#define  RGU_WFSYS_KEY			0x5746	/* "WF" */
#define  RGU_PWR_CTL_ACK_S_MASK		BIT(6)
#define RGU_SYSRAM_HWCTL_PDN		(CONN_RGU_ON + 0x050)
#define RGU_SYSRAM_HWCTL_SLP		(CONN_RGU_ON + 0x054)
#define RGU_CO_EXT_MEM_HWCTL_PDN	(CONN_RGU_ON + 0x070)
#define RGU_CO_EXT_MEM_HWCTL_SLP	(CONN_RGU_ON + 0x074)

/* conn_infra_cfg_on */
#define CFG_ON_ADIE_CTL			(CONN_CFG_ON + 0x010)
#define  ADIE_CTL_RST_B			BIT(0)
#define CFG_ON_PWRCTRL0			(CONN_CFG_ON + 0x200)
#define CFG_ON_PWRCTRL1			(CONN_CFG_ON + 0x210)
#define  PWRCTRL1_CONN_INFRA_RDY	BIT(16)
#define CFG_ON_OSC_CTL_0		(CONN_CFG_ON + 0x300)
#define CFG_ON_OSC_CTL_1		(CONN_CFG_ON + 0x304)
#define CFG_ON_RC_CTL_0			(CONN_CFG_ON + 0x340)
#define CFG_ON_RC_CTL_1			(CONN_CFG_ON + 0x348)
#define CFG_ON_RC_CTL_0_GPS		(CONN_CFG_ON + 0x350)
#define CFG_ON_RC_CTL_1_GPS		(CONN_CFG_ON + 0x354)
#define CFG_ON_RC_CTL_0_BT		(CONN_CFG_ON + 0x360)
#define CFG_ON_RC_CTL_1_BT		(CONN_CFG_ON + 0x364)
#define CFG_ON_RC_CTL_0_WF		(CONN_CFG_ON + 0x370)
#define CFG_ON_RC_CTL_1_WF		(CONN_CFG_ON + 0x374)
#define CFG_ON_RC_CTL_0_TOP		(CONN_CFG_ON + 0x380)
#define CFG_ON_RC_CTL_1_TOP		(CONN_CFG_ON + 0x384)

/* conn_wt_slp_ctl_reg: A-die power control by the sleep controller */
#define WT_SLP_CTL			(CONN_WT_SLP + 0x004)
#define WT_SLP_BG_ADDR(n)		(CONN_WT_SLP + 0x010 + 4 * (n))
#define WT_SLP_BG_ON(n)			(CONN_WT_SLP + 0x030 + 4 * (n))
#define WT_SLP_BG_OFF(n)		(CONN_WT_SLP + 0x050 + 4 * (n))
#define WT_SLP_WF_CK_ADDR		(CONN_WT_SLP + 0x070)
#define WT_SLP_WF_WAKE_ADDR		(CONN_WT_SLP + 0x074)
#define WT_SLP_WF_ZPS_ADDR		(CONN_WT_SLP + 0x078)
#define WT_SLP_BT_CK_ADDR		(CONN_WT_SLP + 0x07c)
#define WT_SLP_BT_WAKE_ADDR		(CONN_WT_SLP + 0x080)
#define WT_SLP_TOP_CK_ADDR		(CONN_WT_SLP + 0x084)
#define WT_SLP_GPS_CK_ADDR		(CONN_WT_SLP + 0x088)
#define WT_SLP_WF_B0_CMD_ADDR		(CONN_WT_SLP + 0x08c)
#define WT_SLP_WF_B1_CMD_ADDR		(CONN_WT_SLP + 0x090)
#define WT_SLP_GPS_RFBUF_ADDR		(CONN_WT_SLP + 0x094)
#define WT_SLP_GPS_L5_EN_ADDR		(CONN_WT_SLP + 0x098)
#define WT_SLP_TOP_CK_0			(CONN_WT_SLP + 0x120)
#define  TOP_CK_0_EN			BIT(0)
#define  TOP_CK_0_BUSY			BIT(1)
#define  TOP_CK_0_POLL_US		5
#define  TOP_CK_0_TIMEOUT_US		505

/* conn_infra_bus_cr_on */
#define BUS_CR_ON_VON_TIMEOUT_CTRL	(CONN_BUS_CR_ON + 0x024)
#define BUS_CR_ON_ON_TIMEOUT_CTRL	(CONN_BUS_CR_ON + 0x038)
#define BUS_CR_ON_VON_DCM_CTL_1		(CONN_BUS_CR_ON + 0x104)
#define BUS_CR_ON_OFF_DCM_CTL_1		(CONN_BUS_CR_ON + 0x110)
#define BUS_CR_ON_CKSYS_CK_CTRL		(CONN_BUS_CR_ON + 0x120)
#define  BUS_TIMEOUT_EN			BIT(0)
#define  BUS_TIMEOUT_VAL		GENMASK(10, 3)
#define  BUS_DCM_OFF_MODE		BIT(14)
#define  BUS_DCM_EN			BIT(16)

/* conn_infra_cfg */
#define CFG_IP_VERSION			(CONN_CFG + 0x000)
#define  CONN_HW_VER			0x02050401
/* the version reads right within about 11 to 22 ms of power on */
#define  CONN_HW_VER_POLL_US		1000
#define  CONN_HW_VER_TIMEOUT_US		22000
#define CFG_EFUSE			(CONN_CFG + 0x020)
#define CFG_CMDBT_FETCH_START		(CONN_CFG + 0x050)
#define CFG_EMI_CTL_0			(CONN_CFG + 0x100)

/* conn_infra_clkgen_top */
#define CLKGEN_BUS_BPLL_DIV_1		(CONN_CLKGEN_TOP + 0x000)
#define CLKGEN_BUS_BPLL_DIV_2		(CONN_CLKGEN_TOP + 0x004)
#define CLKGEN_BUS_WPLL_DIV_1		(CONN_CLKGEN_TOP + 0x008)
#define CLKGEN_BUS_WPLL_DIV_2		(CONN_CLKGEN_TOP + 0x00c)
#define CLKGEN_RFSPI_INST2_SW_MODE	(CONN_CLKGEN_TOP + 0x034)
#define CLKGEN_RFSPI_CK_CTRL		(CONN_CLKGEN_TOP + 0x038)
#define CLKGEN_BUS			(CONN_CLKGEN_TOP + 0x050)
#define CLKGEN_COEX_0_SET		(CONN_CLKGEN_TOP + 0x064)
#define CLKGEN_COEX_1_SET		(CONN_CLKGEN_TOP + 0x074)

/* conn_therm_ctl */
#define THERM_AADDR			(CONN_THERM_CTL + 0x018)

/* conn_afe_ctl */
#define AFE_DIG_EN_01			(CONN_AFE_CTL + 0x000)
#define  AFE_EN_RCK			BIT(0)
#define  AFE_EN_TXCAL_WF1		BIT(19)
#define  AFE_EN_TXCAL_WF0		BIT(20)
#define  AFE_EN_TXCAL_BT		BIT(21)
#define AFE_DIG_EN_02			(CONN_AFE_CTL + 0x004)
#define AFE_DIG_EN_03			(CONN_AFE_CTL + 0x008)
#define  AFE_EN_WPLL_UP			BIT(20)
#define  AFE_EN_BPLL_UP			BIT(21)
#define AFE_DIG_TOP_01			(CONN_AFE_CTL + 0x00c)
#define AFE_PLL_STB_TIME		(CONN_AFE_CTL + 0x0f4)
#define AFE_DIG_EN_04			(CONN_AFE_CTL + 0x15c)

/* conn_rf_spi_mst_reg: only the A-die TOP block is accessed */
#define RFSPI_STA			(CONN_RFSPI + 0x000)
#define  RFSPI_STA_TOP_BUSY		BIT(5)
#define RFSPI_FM_CTRL			(CONN_RFSPI + 0x00c)
#define RFSPI_TOP_ADDR			(CONN_RFSPI + 0x050)
#define  RFSPI_TOP_WRITE		0xa000
#define  RFSPI_TOP_READ			0xb000
#define RFSPI_TOP_WDAT			(CONN_RFSPI + 0x054)
#define RFSPI_TOP_RDAT			(CONN_RFSPI + 0x058)
/* 101 polls 50 us apart */
#define RFSPI_POLL_US			50
#define RFSPI_TIMEOUT_US		5050
#define RFSPI_MCU_RECORD_CTL		(CONN_RFSPI + 0x320)

/* conn_infra_bus_cr */
#define BUS_CR_OFF_TIMEOUT_CTRL		(CONN_BUS_CR + 0x024)
#define BUS_CR_EMI_PATH_START		(CONN_BUS_CR + 0x070)
#define BUS_CR_EMI_PATH_END		(CONN_BUS_CR + 0x074)
#define BUS_CR_LIGHT_SECURITY_CTRL	(CONN_BUS_CR + 0x374)

/* conn_infra_off_debug_ctrl_ao */
#define OFF_DEBUG_CTRL0			(CONN_OFF_DEBUG_CTRL_AO + 0x000)

/* conn_infra_sysram: the command batch and the state shared with firmware */
#define SYSRAM_SIZE			(SZ_16K + SZ_4K)
#define SYSRAM_CMDBT_CODE		(CONN_SYSRAM + 0x000)
#define SYSRAM_CMDBT_REGS		(CONN_SYSRAM + 0x400)
/* entry of the command batch, as CONN_INFRA addresses its sysram */
#define SYSRAM_CMDBT_FETCH		0x18050200
#define SYSRAM_ADIE_CHIP_ID		(CONN_SYSRAM + 0x3800)
#define SYSRAM_ADIE_EFUSE(n)		(CONN_SYSRAM + 0x3804 + 4 * (n))
#define SYSRAM_DDIE_EFUSE		(CONN_SYSRAM + 0x3820)
#define SYSRAM_RADIO_STATUS		(CONN_SYSRAM + 0x3834)
#define SYSRAM_CLOCK_TYPE		(CONN_SYSRAM + 0x383c)
#define  CLOCK_TYPE_26M			1

/* conn_host_csr_top */
#define HOST_CONN_INFRA_WAKEUP		(CONN_HOST_CSR_TOP + 0x1a0)
#define HOST_SLP_CNT_CTL		(CONN_HOST_CSR_TOP + 0x380)

/* conn_semaphore: hardware semaphores shared with the subsystem MCUs */
#define SEMA_OWN_STA(n)			(CONN_SEMAPHORE + 0x2000 + 4 * (n))
#define SEMA_OWN_REL(n)			(CONN_SEMAPHORE + 0x2200 + 4 * (n))
#define SEMA_RFSPI			12
#define SEMA_SYSRAM			23

/* MT6637 A-die registers, in its TOP block */
#define ATOP_RG_TOP_PULL		0x00c
#define ATOP_CHIP_ID			0x02c
#define  ADIE_ID_MT6637			0x6637
#define  ADIE_REV_E2			0x8a01
#define ATOP_RG_TOP_THADC_BG		0x034
#define ATOP_RG_TOP_THADC		0x038
#define ATOP_WRI_CTR2			0x064
#define ATOP_RG_ENCAL_WBTAC_IF_SW	0x070
#define ATOP_SMCTK11			0x0bc
#define ATOP_EFUSE_CTRL			0x108
#define  EFUSE_CTRL_ADDR		GENMASK(25, 16)
#define  EFUSE_CTRL_VALID		BIT(29)
#define  EFUSE_CTRL_KICK		BIT(30)
#define  EFUSE_CTRL_CLEAR		(BIT(30) | GENMASK(25, 16) | GENMASK(7, 6))
/* the efuse read takes up to about 2 ms */
#define  EFUSE_POLLS			70
#define  EFUSE_POLL_US			30
#define ATOP_EFUSE_RDATA(n)		(0x130 + 4 * (n))
#define ATOP_RG_TOP_XO_02		0xb04
#define ATOP_RG_TOP_XO_03		0xb08
#define ATOP_RG_TOP_XO_07		0xb18

/* topckgen: CONNSYS host clock request enable */
#define TOPCKGEN_CONN_CK_CFG		0x504
#define  CONN_VON_TOP_HOST_CK_REQ_EN	BIT(3)

#define CONNSYS_SMC_EMI_REMAP		70

#define CONSYS_RADIOS		(BIT(MTK_CONSYS_RADIO_BT) | BIT(MTK_CONSYS_RADIO_GPS) | \
				 BIT(MTK_CONSYS_RADIO_WIFI))
#define CONSYS_BGF_RADIOS	(BIT(MTK_CONSYS_RADIO_BT) | BIT(MTK_CONSYS_RADIO_GPS))

enum {
	CONSYS_VRFIO18,
	CONSYS_VCN13,
	CONSYS_VCN33_1,
	CONSYS_VCN33_2,
	CONSYS_VANT18,
	CONSYS_NUM_SUPPLIES
};

static const char * const consys_supply_names[CONSYS_NUM_SUPPLIES] = {
	[CONSYS_VRFIO18] = "vrfio18",
	[CONSYS_VCN13] = "vcn13",
	[CONSYS_VCN33_1] = "vcn33-1",
	[CONSYS_VCN33_2] = "vcn33-2",
	[CONSYS_VANT18] = "vant18",
};

struct mtk_consys {
	struct device *dev;
	void __iomem *base;
	struct regmap *regmap;
	struct regmap *topckgen;
	struct regulator_bulk_data supplies[CONSYS_NUM_SUPPLIES];
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_off;
	struct pinctrl_state *pins_on;
	struct pinctrl_state *pins_adie;
	phys_addr_t emi_base;
	u32 emi_size;

	/* serialises the radio state and the A-die accesses */
	struct mutex lock;
	/* the RF-SPI semaphore is held with interrupts off */
	spinlock_t rfspi_lock;
	unsigned long radios;
	bool wbg_calibrated;
};

static struct platform_driver consys_driver;

struct consys_reg_val {
	u16 reg;
	u32 val;
};

/* MT6637 defaults written after the A-die efuse is applied */
static const struct consys_reg_val mt6637_adie_defaults[] = {
	{ 0x380, 0x000e8002 },	/* WF2_POS_01: CAL LDO off */
	{ 0x390, 0x000e8002 },	/* WF2_POS_02: CAL LDO off */
	{ 0x384, 0x00002008 },	/* WF0 thermal ADC initial value */
	{ 0x394, 0x00002008 },	/* WF1 thermal ADC initial value */
	{ 0x358, 0x000f000b },	/* WF RF digital LDO wakeup timing */
	{ 0xdf8, 0x000c000c },	/* WF RF digital LDO sleep timing */
	{ 0x304, 0x00020003 },	/* BT bandgap timing */
	{ 0x308, 0x0001000b },	/* BT isolation timing */
	{ 0x430, 0x00010004 },	/* BT XO buffer timing */
	{ 0x438, 0x00020003 },	/* BT clock enable timing */
	{ 0xffc, 0x00150008 },	/* BT wakeup/sleep power off threshold */
	{ 0xb04, 0x88000000 },	/* WF XO buffers off, enabled with Wi-Fi */
	{ 0xb08, 0x00000000 },
	{ 0xb18, 0x00000000 },	/* BT/FM/GPS XO buffers off */
	{ 0x070, 0x00000005 },	/* BT AIQ switch to normal mode */
	{ 0x160, 0x00000035 },	/* FMSYS always powered */
	{ ATOP_RG_TOP_PULL, 0xa6aaaa44 },	/* no pulls on the SPI clocks */
};

/* MT6637 E2 only: VCONST_BG of WF0 and WF1 */
static const struct consys_reg_val mt6637_e2_defaults[] = {
	{ 0x344, 0x0000e008 },
	{ 0x374, 0x0000e008 },
};

/* WF0/WF1 CAL and TRX LDO bleeding current */
static const struct consys_reg_val mt6637_adie_ldo[] = {
	{ 0x754, 0x000e440a },
	{ 0x758, 0x000e401a },
};

struct consys_reg_field {
	u16 reg;
	u32 mask;
	u32 val;
};

/* A-die registers through which the sleep controller switches its blocks */
static const struct consys_reg_field mt6637_wt_slp_addrs[] = {
	{ WT_SLP_WF_CK_ADDR, 0x0fff0fff, 0x0af40a04 },
	{ WT_SLP_WF_WAKE_ADDR, 0x0fff0fff, 0x00a00090 },
	{ WT_SLP_WF_ZPS_ADDR, 0x0fff0fff, 0x009c008c },
	{ WT_SLP_BT_CK_ADDR, 0x00000fff, 0x00000a08 },
	{ WT_SLP_BT_WAKE_ADDR, 0x00000fff, 0x00000094 },
	{ WT_SLP_TOP_CK_ADDR, 0x00000fff, 0x00000a00 },
	{ WT_SLP_GPS_CK_ADDR, 0x0fff0fff, 0x0afc0a0c },
	{ WT_SLP_WF_B0_CMD_ADDR, 0x00000fff, 0x000000f0 },
	{ WT_SLP_WF_B1_CMD_ADDR, 0x00000fff, 0x000000f4 },
	{ WT_SLP_GPS_RFBUF_ADDR, 0x00000fff, 0x000000fc },
	{ WT_SLP_GPS_L5_EN_ADDR, 0x00000fff, 0x000000f8 },
};

/* A-die bandgap power saving (sleep modes 1 and 3 use the same values) */
static const struct consys_reg_val mt6637_wt_slp_bg[] = {
	{ WT_SLP_BG_ADDR(0), 0x0000a03c },
	{ WT_SLP_BG_ADDR(1), 0x0000a03c },
	{ WT_SLP_BG_ADDR(2), 0x0000ab00 },
	{ WT_SLP_BG_ADDR(3), 0x0000ab00 },
	{ WT_SLP_BG_ADDR(4), 0x0000ab00 },
	{ WT_SLP_BG_ADDR(5), 0x0000a0c8 },
	{ WT_SLP_BG_ON(0), 0x00000000 },
	{ WT_SLP_BG_ON(1), 0x00000000 },
	{ WT_SLP_BG_ON(2), 0xc0000000 },
	{ WT_SLP_BG_ON(3), 0xf8000000 },
	{ WT_SLP_BG_ON(4), 0xfc000000 },
	{ WT_SLP_BG_ON(5), 0x00000000 },
	{ WT_SLP_BG_OFF(0), 0x57400000 },
	{ WT_SLP_BG_OFF(1), 0x57400000 },
	{ WT_SLP_BG_OFF(2), 0x00000000 },
	{ WT_SLP_BG_OFF(3), 0x00000000 },
	{ WT_SLP_BG_OFF(4), 0xc4000000 },
	{ WT_SLP_BG_OFF(5), 0x00000001 },
};

/*
 * CONN_INFRA command batch: the sequence that saves and restores the
 * CONN_INFRA state around its deep sleep, and the list of registers it
 * covers. The rest of its 4 KiB in the sysram is zero.
 */
static const u32 mt6878_cmdbt_code[] = {
	0x16001040, 0x16011801, 0x16100001, 0x16110000, 0x31000100, 0x16000400,
	0x16011805, 0x16100a00, 0x16111805, 0x1620008a, 0x16210000, 0xcccccccc,
	0x16001044, 0x16011801, 0x1610fffe, 0x1611ffff, 0x31000100, 0x16002060,
	0x16011801, 0x1610ffff, 0x1611ffff, 0x31000100, 0x16002070, 0x16011801,
	0x1610ffff, 0x16110000, 0x31000100, 0x1600c000, 0x16011801, 0x16100000,
	0x16110000, 0x31000100, 0x1600c008, 0x16011801, 0x16100000, 0x16110000,
	0x31000100, 0x1600d00c, 0x16011801, 0x161000bf, 0x16110000, 0x31000100,
	0x160007ac, 0x16011805, 0x16100dac, 0x16111805, 0x16200033, 0x16210000,
	0xcccccccc, 0x160007ac, 0x16011805, 0x16100dac, 0x16111805, 0x16200033,
	0x16210000, 0xcccccccc, 0x16000788, 0x16011805, 0x16100d88, 0x16111805,
	0x16200009, 0x16210000, 0xcccccccc, 0x160007ac, 0x16011805, 0x16100dac,
	0x16111805, 0x16200033, 0x16210000, 0xcccccccc, 0x16000630, 0x16011805,
	0x16100c30, 0x16111805, 0x1620001b, 0x16210000, 0xcccccccc, 0x1600c0d0,
	0x16011801, 0x16100001, 0x16110000, 0x31000100, 0x1600069c, 0x16011805,
	0x16100c9c, 0x16111805, 0x1620003b, 0x16210000, 0xcccccccc, 0x16000628,
	0x16011805, 0x16100c28, 0x16111805, 0x16200002, 0x16210000, 0xcccccccc,
	0x1600d000, 0x16011804, 0x16100200, 0x16110000, 0x31000100, 0x1600d000,
	0x16011804, 0x16100200, 0x161107f4, 0x31000100, 0x1600d000, 0x16011804,
	0x16100204, 0x161107f4, 0x31000100, 0x1600d000, 0x16011804, 0x1610020c,
	0x161107f4, 0x31000100, 0x1600d000, 0x16011804, 0x1610001c, 0x161107f4,
	0x31000100, 0x06000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x16000400, 0x16011805, 0x16100a00, 0x16111805,
	0x1620008c, 0x16210000, 0xbbbbbbbb, 0x16002060, 0x16011801, 0x1610ffff,
	0x1611ffff, 0x31000100, 0x16002070, 0x16011801, 0x1610ffff, 0x16110000,
	0x31000100, 0x16000630, 0x16011805, 0x16100c30, 0x16111805, 0x16200056,
	0x16210000, 0xbbbbbbbb, 0x1600c000, 0x16011801, 0x16100000, 0x16110000,
	0x31000100, 0x1600c008, 0x16011801, 0x16100000, 0x16110000, 0x31000100,
	0x16000788, 0x16011805, 0x16100d88, 0x16111805, 0x16200009, 0x16210000,
	0xbbbbbbbb, 0x1600d00c, 0x16011801, 0x161000bf, 0x16110000, 0x31000100,
	0x160007ac, 0x16011805, 0x16100dac, 0x16111805, 0x1620003d, 0x16210000,
	0xbbbbbbbb, 0x06000000,
};

static const u32 mt6878_cmdbt_regs[] = {
	0x18041014, 0x180410f4, 0x1804100c, 0x18041040, 0x18041044, 0x18041100,
	0x1804115c, 0x18041008, 0x18011050, 0x18011100, 0x18011104, 0x18012000,
	0x18012004, 0x18012008, 0x18012020, 0x18012050, 0x1804b000, 0x1804b004,
	0x1804b008, 0x1804b010, 0x1804b024, 0x1804b070, 0x1804b074, 0x1804b350,
	0x1804b354, 0x1804b358, 0x1804b35c, 0x1804b360, 0x1804b364, 0x1804b368,
	0x1804b36c, 0x1804b370, 0x1804b374, 0x1804b378, 0x1804b37c, 0x1804b380,
	0x1804b384, 0x1804b388, 0x1804b38c, 0x1804b390, 0x1804b394, 0x1804b398,
	0x1804b39c, 0x1804b3a0, 0x1804b3a4, 0x1804b3a8, 0x1804b3ac, 0x1804b3b0,
	0x1804b3b4, 0x1804b3b8, 0x1804b3bc, 0x1804b3c0, 0x1804b3c4, 0x1804b3c8,
	0x1804b3cc, 0x1804b3d0, 0x1804b3d4, 0x1804b3d8, 0x1804b3dc, 0x1804b3e0,
	0x1804b3e4, 0x1804b3e8, 0x1804b3ec, 0x18040004, 0x18040008, 0x1804000c,
	0x18040010, 0x18040014, 0x18040018, 0x18040000, 0x1804001c, 0x18040020,
	0x18040024, 0x18040028, 0x18044004, 0x18044008, 0x1804400c, 0x18044010,
	0x18044014, 0x18044018, 0x18044000, 0x1804401c, 0x18044020, 0x18044024,
	0x18044028, 0x18042008, 0x18012030, 0x18012038, 0x18046008, 0x18012038,
	0x18012034, 0x18016308, 0x1801630c, 0x18016310, 0x18016314, 0x18016318,
	0x1801631c, 0x18016320, 0x18016324, 0x18016328, 0x1801632c, 0x18016330,
	0x18016334, 0x18016338, 0x1801633c, 0x18016340, 0x18016344, 0x18016348,
	0x1801634c, 0x18016350, 0x18016354, 0x18016358, 0x1801635c, 0x18016360,
	0x18016364, 0x180030a8, 0x18003120, 0x18003124, 0x18003128, 0x1800312c,
	0x18003130, 0x18003134, 0x180070a8, 0x18007120, 0x18007124, 0x18007128,
	0x1800712c, 0x18007130, 0x18007134, 0x18041024, 0x18041028, 0x1804102c,
	0x18041030, 0x18041034, 0x18016374, 0x18016378, 0x1801637c, 0x18016380,
	0x18012060, 0x18012070, 0x1801c000, 0x1801c004, 0x1801c008, 0x1801c0c0,
	0x1801c0c8, 0x1801c0d4, 0x1801c0d8, 0x1801c0dc, 0x1801c0e0, 0x1801c0e4,
	0x1801c0e8, 0x1801c0ec, 0x1801c0f0, 0x1801c0f4, 0x1801c0f8, 0x1801c0fc,
	0x1801c100, 0x1801c104, 0x1801c108, 0x1801c10c, 0x1801c110, 0x1801c114,
	0x1801c118, 0x1801c11c, 0x1801c120, 0x1801c124, 0x1801c128, 0x1801c0d0,
	0x1801c200, 0x1801c204, 0x1801c208, 0x1801c214, 0x1801c230, 0x1801c238,
	0x1801c23c, 0x1801c2c0, 0x1801c2c4, 0x1801c2c8, 0x1801c2cc, 0x1801c2d0,
	0x1801c2d4, 0x1801c2d8, 0x1801c2dc, 0x1801c400, 0x1801c404, 0x1801c408,
	0x1801c464, 0x1801c468, 0x1801c46c, 0x1801c4d0, 0x1801c530, 0x1801c534,
	0x1801c58c, 0x1801c590, 0x1801c594, 0x1801c598, 0x1801c59c, 0x1801c5a0,
	0x1801c5a4, 0x1801c5a8, 0x1801c5ac, 0x1801c5b0, 0x1801c5b4, 0x1801c5b8,
	0x1801c5bc, 0x1801c5c0, 0x1801c5c4, 0x1801c5c8, 0x1801c5cc, 0x1801c5d0,
	0x1801c5d4, 0x1801c5d8, 0x1801c5e0, 0x1801c5e4, 0x1801c654, 0x1801c754,
	0x1801c7b0, 0x1801c7b4, 0x1801c7c0, 0x1801c7e0, 0x1801c800, 0x1801c830,
	0x1801c254, 0x1801c258, 0x1801c294, 0x1801c298, 0x1801d00c, 0x1801d008,
	0x1801d024, 0x1801d028, 0x1801d02c, 0x1801d03c, 0x1801d04c, 0x1801d054,
	0x1801d058, 0x1801d000, 0x1801d004, 0x1801b04c, 0x1801b0bc, 0x1801b070,
	0x1801b074, 0x1801b500, 0x1801a000, 0x1801a004, 0x1801a008, 0x1801a00c,
	0x1801a018, 0x1801a024, 0x1801a028, 0x1801a02c, 0x1801a110, 0x1801a200,
	0x1801a204, 0x1801a208, 0x1801a20c, 0x1801a210, 0x1801a214, 0x1801a218,
	0x1801a21c, 0x1801a228, 0x1801a22c, 0x1801a230, 0x1801a234, 0x1801a238,
	0x1801a23c, 0x1801a240, 0x1801a244, 0x1801a248, 0x1801a304, 0x1801a30c,
	0x1801a310, 0x1801a314, 0x1801a604, 0x1801a608, 0x1801a610, 0x1801a620,
	0x1801a630, 0x1801a640, 0x1801a650, 0x1801a660, 0x1801c030, 0x1804107c,
	0x18041098, 0x18041078, 0x18041094, 0x18042320, 0x18042300, 0x18042310,
	0x18042304, 0x18042314, 0x18042308, 0x18042318, 0x1804230c, 0x1804231c,
	0x18042060, 0x18042064,
};

static u32 consys_read(struct mtk_consys *consys, u32 reg)
{
	return readl(consys->base + reg);
}

static void consys_write(struct mtk_consys *consys, u32 reg, u32 val)
{
	writel(val, consys->base + reg);
}

static void consys_rmw(struct mtk_consys *consys, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl(consys->base + reg);

	writel((tmp & ~mask) | (val & mask), consys->base + reg);
}

static void consys_set(struct mtk_consys *consys, u32 reg, u32 bits)
{
	consys_rmw(consys, reg, bits, bits);
}

static void consys_clr(struct mtk_consys *consys, u32 reg, u32 bits)
{
	consys_rmw(consys, reg, bits, 0);
}

static void consys_write_table(struct mtk_consys *consys,
			       const struct consys_reg_val *tbl, int n)
{
	int i;

	for (i = 0; i < n; i++)
		consys_write(consys, tbl[i].reg, tbl[i].val);
}

/* Reading the status register of a free semaphore takes it */
static int consys_sema_get(struct mtk_consys *consys, unsigned int idx)
{
	u32 val;

	return readl_poll_timeout_atomic(consys->base + SEMA_OWN_STA(idx), val,
					 val & BIT(0), 1, USEC_PER_MSEC);
}

static void consys_sema_put(struct mtk_consys *consys, unsigned int idx)
{
	consys_write(consys, SEMA_OWN_REL(idx), 1);
}

/*
 * Take the RF-SPI semaphore, which the subsystem MCUs share. It is held
 * with interrupts off, so only around short batches of A-die accesses.
 */
static int consys_rfspi_lock(struct mtk_consys *consys, unsigned long *flags)
{
	int ret;

	spin_lock_irqsave(&consys->rfspi_lock, *flags);
	ret = consys_sema_get(consys, SEMA_RFSPI);
	if (ret) {
		spin_unlock_irqrestore(&consys->rfspi_lock, *flags);
		dev_err(consys->dev, "RF-SPI semaphore timeout\n");
	}

	return ret;
}

static void consys_rfspi_unlock(struct mtk_consys *consys, unsigned long flags)
{
	consys_sema_put(consys, SEMA_RFSPI);
	spin_unlock_irqrestore(&consys->rfspi_lock, flags);
}

static int consys_rfspi_wait(struct mtk_consys *consys)
{
	u32 val;

	return readl_poll_timeout_atomic(consys->base + RFSPI_STA, val,
					 !(val & RFSPI_STA_TOP_BUSY),
					 RFSPI_POLL_US, RFSPI_TIMEOUT_US);
}

/* Read an A-die TOP register, with the RF-SPI semaphore held */
static int consys_adie_read(struct mtk_consys *consys, u32 addr, u32 *val)
{
	int ret;

	ret = consys_rfspi_wait(consys);
	if (ret)
		goto err;

	consys_write(consys, RFSPI_TOP_ADDR, RFSPI_TOP_READ | addr);
	consys_write(consys, RFSPI_TOP_WDAT, 0);
	udelay(1);

	ret = consys_rfspi_wait(consys);
	if (ret)
		goto err;

	*val = consys_read(consys, RFSPI_TOP_RDAT);
	return 0;

err:
	dev_err(consys->dev, "A-die read of %#x timed out\n", addr);
	return ret;
}

/* Write an A-die TOP register, with the RF-SPI semaphore held */
static int consys_adie_write(struct mtk_consys *consys, u32 addr, u32 val)
{
	int ret;

	ret = consys_rfspi_wait(consys);
	if (ret)
		goto err;

	consys_write(consys, RFSPI_TOP_ADDR, RFSPI_TOP_WRITE | addr);
	consys_write(consys, RFSPI_TOP_WDAT, val);
	udelay(1);

	ret = consys_rfspi_wait(consys);
	if (ret)
		goto err;

	return 0;

err:
	dev_err(consys->dev, "A-die write of %#x timed out\n", addr);
	return ret;
}

static int consys_adie_write_table(struct mtk_consys *consys,
				   const struct consys_reg_val *tbl, int n)
{
	int i, ret;

	for (i = 0; i < n; i++) {
		ret = consys_adie_write(consys, tbl[i].reg, tbl[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

/* Single A-die accesses, taking the RF-SPI semaphore for each */
static int consys_adie_read_single(struct mtk_consys *consys, u32 addr, u32 *val)
{
	unsigned long flags;
	int ret;

	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		return ret;

	ret = consys_adie_read(consys, addr, val);
	consys_rfspi_unlock(consys, flags);

	return ret;
}

static int consys_adie_write_single(struct mtk_consys *consys, u32 addr, u32 val)
{
	unsigned long flags;
	int ret;

	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		return ret;

	ret = consys_adie_write(consys, addr, val);
	consys_rfspi_unlock(consys, flags);

	return ret;
}

static int consys_poll_chip_id(struct mtk_consys *consys)
{
	u32 val;

	if (readl_poll_timeout(consys->base + CFG_IP_VERSION, val,
			       val == CONN_HW_VER, CONN_HW_VER_POLL_US,
			       CONN_HW_VER_TIMEOUT_US)) {
		dev_err(consys->dev, "unexpected CONN_INFRA version %#x\n", val);
		return -ENODEV;
	}

	return 0;
}

/* Keep the CONN_INFRA off domain out of its deep sleep */
static int consys_wakeup(struct mtk_consys *consys)
{
	u32 val;
	int ret;

	consys_write(consys, HOST_CONN_INFRA_WAKEUP, 1);
	/* avoid a fake ready */
	fsleep(200);

	ret = consys_poll_chip_id(consys);
	if (ret) {
		consys_write(consys, HOST_CONN_INFRA_WAKEUP, 0);
		return ret;
	}

	/* the command batch has restored the CONN_INFRA state */
	if (readl_poll_timeout(consys->base + CFG_ON_PWRCTRL1, val,
			       val & PWRCTRL1_CONN_INFRA_RDY, 500, 5500))
		dev_warn(consys->dev, "CONN_INFRA restore not done: %#x\n", val);

	return 0;
}

static void consys_sleep(struct mtk_consys *consys)
{
	consys_write(consys, HOST_CONN_INFRA_WAKEUP, 0);
}

static int consys_adie_top_clock(struct mtk_consys *consys, bool on)
{
	u32 val;
	int ret;

	if (on)
		consys_set(consys, WT_SLP_TOP_CK_0, TOP_CK_0_EN);
	else
		consys_clr(consys, WT_SLP_TOP_CK_0, TOP_CK_0_EN);

	ret = readl_poll_timeout_atomic(consys->base + WT_SLP_TOP_CK_0, val,
					!(val & TOP_CK_0_BUSY),
					TOP_CK_0_POLL_US, TOP_CK_0_TIMEOUT_US);
	if (ret)
		dev_warn(consys->dev, "A-die top clock %s timed out\n",
			 on ? "on" : "off");

	return ret;
}

static int consys_emi_remap(struct mtk_consys *consys)
{
	struct arm_smccc_res res;

	/* the secure world maps the firmware carve-out set up by the boot loader */
	arm_smccc_smc(MTK_SIP_KERNEL_CONNSYS_CONTROL, CONNSYS_SMC_EMI_REMAP,
		      0, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(consys->dev, "EMI remap failed: %#lx\n", res.a0);
		return -EIO;
	}

	return 0;
}

static void consys_ddie_config(struct mtk_consys *consys)
{
	/* conn_von_top_host_ck_req under hardware control */
	consys_rmw(consys, BUS_CR_ON_CKSYS_CK_CTRL, 0x3, 0x3);

	memset_io(consys->base + CONN_SYSRAM, 0, SYSRAM_SIZE);

	/* the EMI address range of the CONN2AP path */
	consys_write(consys, BUS_CR_EMI_PATH_START, 0x04000000);
	consys_write(consys, BUS_CR_EMI_PATH_END, 0x43ffffff);

	consys_write(consys, SYSRAM_DDIE_EFUSE, consys_read(consys, CFG_EFUSE));

	/* sysram: hardware sleep, no hardware power down; same for co-ext memory */
	consys_write(consys, RGU_SYSRAM_HWCTL_PDN, 0x0);
	consys_write(consys, RGU_SYSRAM_HWCTL_SLP, 0x3);
	consys_write(consys, RGU_CO_EXT_MEM_HWCTL_PDN, 0x0);
	consys_write(consys, RGU_CO_EXT_MEM_HWCTL_SLP, 0x1);

	/* do not mask the memory acknowledge, which could fake one */
	consys_rmw(consys, RGU_OFF_TOP_PWR_CTL,
		   RGU_PWR_CTL_KEY | RGU_PWR_CTL_ACK_S_MASK,
		   FIELD_PREP(RGU_PWR_CTL_KEY, RGU_OFF_TOP_KEY));
}

static void consys_wt_slp_config(struct mtk_consys *consys)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mt6637_wt_slp_addrs); i++)
		consys_rmw(consys, mt6637_wt_slp_addrs[i].reg,
			   mt6637_wt_slp_addrs[i].mask, mt6637_wt_slp_addrs[i].val);
}

/* Read the A-die efuse at @addr into its read data registers */
static int consys_adie_efuse_read(struct mtk_consys *consys, u32 addr,
				  bool *valid)
{
	unsigned long flags;
	u32 ctrl = 0;
	int i, ret;

	/* clear the trigger, then trigger the read of @addr */
	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		return ret;

	ret = consys_adie_read(consys, ATOP_EFUSE_CTRL, &ctrl);
	if (!ret)
		ret = consys_adie_write(consys, ATOP_EFUSE_CTRL,
					ctrl & ~EFUSE_CTRL_KICK);
	if (!ret)
		ret = consys_adie_read(consys, ATOP_EFUSE_CTRL, &ctrl);
	if (!ret) {
		ctrl &= ~EFUSE_CTRL_CLEAR;
		ctrl |= EFUSE_CTRL_KICK | FIELD_PREP(EFUSE_CTRL_ADDR, addr);
		ret = consys_adie_write(consys, ATOP_EFUSE_CTRL, ctrl);
	}

	consys_rfspi_unlock(consys, flags);
	if (ret)
		return ret;

	/* the trigger clears once the data is read */
	for (i = 0; i <= EFUSE_POLLS; i++) {
		ret = consys_adie_read_single(consys, ATOP_EFUSE_CTRL, &ctrl);
		if (ret)
			return ret;
		if (!(ctrl & EFUSE_CTRL_KICK))
			break;
		udelay(EFUSE_POLL_US);
	}

	ret = consys_adie_read_single(consys, ATOP_EFUSE_CTRL, &ctrl);
	if (ret)
		return ret;

	*valid = ctrl & EFUSE_CTRL_VALID;
	return 0;
}

/*
 * Copy efuse bits from @src up into the @width bit field at @shift of an
 * A-die register. As in MediaTek's sequence, the efuse bit above the field
 * width lands in the register bit above the field as well.
 */
static int consys_adie_efuse_field(struct mtk_consys *consys, u32 reg,
				   u32 efuse, unsigned int src,
				   unsigned int shift, unsigned int width)
{
	u32 val;
	int ret;

	ret = consys_adie_read(consys, reg, &val);
	if (ret)
		return ret;

	val &= ~GENMASK(shift + width - 1, shift);
	val |= ((efuse >> src) & GENMASK(width, 0)) << shift;
	return consys_adie_write(consys, reg, val);
}

/* Efuse calibration: the efuse goes to the firmware and the thermal sensor */
static int consys_adie_efuse(struct mtk_consys *consys)
{
	unsigned long flags;
	u32 efuse[4] = { };
	bool valid;
	int i, ret;

	ret = consys_adie_efuse_read(consys, 0x0, &valid);
	if (ret)
		return ret;

	if (!valid) {
		dev_warn(consys->dev, "A-die efuse not valid\n");
		return 0;
	}

	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(efuse); i++) {
		ret = consys_adie_read(consys, ATOP_EFUSE_RDATA(i), &efuse[i]);
		if (ret)
			goto unlock;
		consys_write(consys, SYSRAM_ADIE_EFUSE(i), efuse[i]);
	}

	/* thermal sensor calibration */
	if (efuse[1] & BIT(7)) {
		ret = consys_adie_efuse_field(consys, ATOP_RG_TOP_THADC_BG,
					      efuse[1], 3, 12, 4);
		if (!ret)
			ret = consys_adie_efuse_field(consys, ATOP_RG_TOP_THADC,
						      efuse[1], 0, 23, 3);
	}
	if (!ret && (efuse[1] & BIT(15)))
		ret = consys_adie_efuse_field(consys, ATOP_RG_TOP_THADC,
					      efuse[1], 13, 26, 2);

unlock:
	consys_rfspi_unlock(consys, flags);
	return ret;
}

static int consys_adie_config(struct mtk_consys *consys)
{
	unsigned long flags;
	u32 id = 0;
	int ret;

	consys_write(consys, SYSRAM_CLOCK_TYPE, CLOCK_TYPE_26M);

	/* tell the A-die it runs from the 26 MHz co-clock, on CONN_WF_CTRL2 */
	ret = pinctrl_select_state(consys->pinctrl, consys->pins_adie);
	if (ret)
		return ret;

	consys_adie_top_clock(consys, true);

	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		goto err_clock;

	consys_set(consys, CFG_ON_ADIE_CTL, ADIE_CTL_RST_B);

	ret = consys_adie_read(consys, ATOP_CHIP_ID, &id);
	if (!ret && (id >> 16) != ADIE_ID_MT6637) {
		dev_err(consys->dev, "no MT6637 A-die (%#x)\n", id);
		ret = -ENODEV;
	}

	/* WF calibration map patch, WF low power commands in DBDC mode */
	if (!ret)
		ret = consys_adie_write(consys, ATOP_WRI_CTR2, 0x7700);
	if (!ret)
		ret = consys_adie_write(consys, ATOP_SMCTK11, 0x21);
	if (!ret) {
		consys_rmw(consys, RFSPI_FM_CTRL, 0x80ff, 0);
		consys_write(consys, THERM_AADDR, 0x50305a00);
	}

	consys_rfspi_unlock(consys, flags);
	if (ret)
		goto err_clock;

	consys_write(consys, SYSRAM_ADIE_CHIP_ID, id);

	ret = consys_adie_efuse(consys);
	if (ret)
		goto err_clock;

	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		goto err_clock;

	ret = consys_adie_write_table(consys, mt6637_adie_defaults,
				      ARRAY_SIZE(mt6637_adie_defaults));
	if (!ret && (id & 0xffff) == ADIE_REV_E2)
		ret = consys_adie_write_table(consys, mt6637_e2_defaults,
					      ARRAY_SIZE(mt6637_e2_defaults));
	if (!ret)
		ret = consys_adie_write_table(consys, mt6637_adie_ldo,
					      ARRAY_SIZE(mt6637_adie_ldo));

	consys_rfspi_unlock(consys, flags);
	if (ret)
		goto err_clock;

	ret = pinctrl_select_state(consys->pinctrl, consys->pins_on);
	if (ret)
		goto err_clock;

	consys_rmw(consys, WT_SLP_CTL, 0x1f, 0x6);
	consys_write_table(consys, mt6637_wt_slp_bg, ARRAY_SIZE(mt6637_wt_slp_bg));

	consys_adie_top_clock(consys, false);

	return 0;

err_clock:
	consys_adie_top_clock(consys, false);
	return ret;
}

static int consys_afe_config(struct mtk_consys *consys)
{
	int ret;

	consys_clr(consys, AFE_DIG_EN_04, BIT(31));
	consys_rmw(consys, AFE_DIG_EN_03, 0x7700, 0x4400);

	/* the WBG calibration result survives in the always-on domain */
	if (!consys->wbg_calibrated) {
		/* WF pads high impedance */
		ret = consys_adie_write_single(consys, ATOP_RG_ENCAL_WBTAC_IF_SW,
					       0x80000000);
		if (ret)
			return ret;

		/* RC calibration, then TX calibration, with exact delays */
		consys_set(consys, AFE_DIG_EN_01, AFE_EN_RCK);
		udelay(60);
		consys_clr(consys, AFE_DIG_EN_01, AFE_EN_RCK);

		consys_set(consys, AFE_DIG_EN_03, AFE_EN_BPLL_UP);
		udelay(30);
		consys_set(consys, AFE_DIG_EN_03, AFE_EN_WPLL_UP);
		udelay(60);
		consys_set(consys, AFE_DIG_EN_01, AFE_EN_TXCAL_BT);
		consys_set(consys, AFE_DIG_EN_01, AFE_EN_TXCAL_WF0);
		consys_set(consys, AFE_DIG_EN_01, AFE_EN_TXCAL_WF1);
		udelay(800);
		consys_clr(consys, AFE_DIG_EN_01, AFE_EN_TXCAL_BT);
		consys_clr(consys, AFE_DIG_EN_01, AFE_EN_TXCAL_WF0);
		consys_clr(consys, AFE_DIG_EN_01, AFE_EN_TXCAL_WF1);
		consys_clr(consys, AFE_DIG_EN_03, AFE_EN_BPLL_UP);
		consys_clr(consys, AFE_DIG_EN_03, AFE_EN_WPLL_UP);

		ret = consys_adie_write_single(consys, ATOP_RG_ENCAL_WBTAC_IF_SW,
					       0x5);
		if (ret)
			return ret;

		consys->wbg_calibrated = true;
	}

	/* PLLs for the 26 MHz crystal */
	consys_rmw(consys, AFE_PLL_STB_TIME, 0x7fff7fff, 0x03140521);
	consys_rmw(consys, AFE_DIG_EN_02, 0x000300cf, 0x00030047);
	consys_rmw(consys, AFE_DIG_TOP_01, 0x00078000, 0x00068000);

	return 0;
}

/* Publish the radios that are on to the subsystem firmware */
static int consys_radio_status(struct mtk_consys *consys,
			       enum mtk_consys_radio radio, bool on)
{
	int ret;

	ret = consys_sema_get(consys, SEMA_SYSRAM);
	if (ret) {
		dev_err(consys->dev, "sysram semaphore timeout\n");
		return ret;
	}

	if (on)
		consys_set(consys, SYSRAM_RADIO_STATUS, BIT(radio));
	else
		consys_clr(consys, SYSRAM_RADIO_STATUS, BIT(radio));

	consys_sema_put(consys, SEMA_SYSRAM);

	return 0;
}

/* Switch the A-die XO buffers of the radios between @curr and @next */
static int consys_adie_clock_buffers(struct mtk_consys *consys,
				     unsigned long curr, unsigned long next)
{
	unsigned long on = next & ~curr, off = curr & ~next;
	unsigned long flags;
	int ret;

	consys_adie_top_clock(consys, true);

	ret = consys_rfspi_lock(consys, &flags);
	if (ret)
		goto out;

	if (on & BIT(MTK_CONSYS_RADIO_WIFI)) {
		ret = consys_adie_write(consys, ATOP_RG_TOP_XO_02, 0xfe000000);
		if (!ret)
			ret = consys_adie_write(consys, ATOP_RG_TOP_XO_03, 0xe0000000);
	}
	if (!ret && (on & CONSYS_BGF_RADIOS))
		ret = consys_adie_write(consys, ATOP_RG_TOP_XO_07, 0x7);
	if (!ret && (off & BIT(MTK_CONSYS_RADIO_WIFI))) {
		ret = consys_adie_write(consys, ATOP_RG_TOP_XO_02, 0x88000000);
		if (!ret)
			ret = consys_adie_write(consys, ATOP_RG_TOP_XO_03, 0x0);
	}
	if (!ret && (curr & CONSYS_BGF_RADIOS) && !(next & CONSYS_BGF_RADIOS))
		ret = consys_adie_write(consys, ATOP_RG_TOP_XO_07, 0x0);

	consys_rfspi_unlock(consys, flags);
out:
	consys_adie_top_clock(consys, false);
	return ret;
}

static void consys_load_cmdbt(struct mtk_consys *consys)
{
	int i;

	consys_write(consys, CFG_CMDBT_FETCH_START, SYSRAM_CMDBT_FETCH);

	for (i = 0; i < ARRAY_SIZE(mt6878_cmdbt_code); i++)
		consys_write(consys, SYSRAM_CMDBT_CODE + 4 * i, mt6878_cmdbt_code[i]);
	for (i = 0; i < ARRAY_SIZE(mt6878_cmdbt_regs); i++)
		consys_write(consys, SYSRAM_CMDBT_REGS + 4 * i, mt6878_cmdbt_regs[i]);
}

/*
 * Low power settings, with the oscillator controlled by the SRCLKEN_RC
 * requests of the subsystems (MT6878 always runs SRCLKEN_RC). At the end
 * CONN_INFRA is handed to the hardware and enters deep sleep whenever
 * nobody holds it awake.
 */
static void consys_low_power_config(struct mtk_consys *consys)
{
	static const u32 rc_ctl[][2] = {
		{ CFG_ON_RC_CTL_1_GPS, CFG_ON_RC_CTL_0_GPS },
		{ CFG_ON_RC_CTL_1_BT, CFG_ON_RC_CTL_0_BT },
		{ CFG_ON_RC_CTL_1_WF, CFG_ON_RC_CTL_0_WF },
		{ CFG_ON_RC_CTL_1_TOP, CFG_ON_RC_CTL_0_TOP },
	};
	int i;

	/* check the sleep protection (enable and disable) before sleeping */
	consys_rmw(consys, CFG_ON_PWRCTRL0, 0xf000, 0x1000);
	consys_rmw(consys, CFG_ON_PWRCTRL0, 0xf0000, 0xd0000);

	/* oscillator stable time of each RC request, unmask its ack */
	for (i = 0; i < ARRAY_SIZE(rc_ctl); i++) {
		consys_write(consys, rc_ctl[i][0], 0x02080706);
		consys_clr(consys, rc_ctl[i][1], BIT(15));
	}

	/* RC oscillator control: TOP output, then GPS, BT and WF */
	consys_set(consys, CFG_ON_RC_CTL_1, BIT(3));
	fsleep(30);
	consys_set(consys, CFG_ON_RC_CTL_1, BIT(0));
	consys_set(consys, CFG_ON_RC_CTL_1, BIT(1));
	consys_set(consys, CFG_ON_RC_CTL_1, BIT(2));
	consys_set(consys, CFG_ON_RC_CTL_0, BIT(4));
	consys_set(consys, CFG_ON_RC_CTL_0, BIT(5));
	consys_set(consys, CFG_ON_RC_CTL_0, BIT(6));
	/* conn_srcclkena from conn_infra_emi_ctl */
	consys_set(consys, CFG_ON_RC_CTL_1, BIT(20));
	/* legacy oscillator control off */
	consys_clr(consys, CFG_ON_RC_CTL_0, BIT(31));
	consys_clr(consys, CFG_ON_RC_CTL_0, BIT(0));
	consys_rmw(consys, CFG_ON_OSC_CTL_0, 0xffffff, 0x80706);
	consys_clr(consys, CFG_ON_OSC_CTL_1, BIT(16));
	/* osc_rc_en_bk, osc_en for osc_en_rc, conn_emi_bt_only_rc_en */
	consys_set(consys, CFG_ON_RC_CTL_0, BIT(30));
	consys_rmw(consys, CFG_ON_RC_CTL_1, 0xf0, 0xc0);
	consys_set(consys, CFG_ON_RC_CTL_1, BIT(21));

	/* no subsystem power on/off in a short interval */
	consys_rmw(consys, RGU_BGFSYS_ON_TOP_PWR_CTL,
		   RGU_PWR_CTL_KEY | RGU_PWR_CTL_ACK_S_MASK,
		   FIELD_PREP(RGU_PWR_CTL_KEY, RGU_BGFSYS_KEY));
	consys_rmw(consys, RGU_WFSYS_ON_TOP_PWR_CTL,
		   RGU_PWR_CTL_KEY | RGU_PWR_CTL_ACK_S_MASK,
		   FIELD_PREP(RGU_PWR_CTL_KEY, RGU_WFSYS_KEY));

	/* CONN2AP sleep protection release without ddr_en ack, ddr_en timeout */
	consys_set(consys, CFG_EMI_CTL_0, BIT(18));
	consys_rmw(consys, CFG_EMI_CTL_0, 0x7ff0, 0x3ff0);
	consys_set(consys, CFG_EMI_CTL_0, BIT(15));

	/* bus clock dividers of the off and von domains */
	consys_set(consys, BUS_CR_ON_OFF_DCM_CTL_1, BUS_DCM_OFF_MODE);
	consys_set(consys, BUS_CR_ON_OFF_DCM_CTL_1, BUS_DCM_EN);
	consys_set(consys, BUS_CR_ON_VON_DCM_CTL_1, BUS_DCM_OFF_MODE);
	consys_set(consys, BUS_CR_ON_VON_DCM_CTL_1, BUS_DCM_EN);

	/* keep BT, Wi-Fi and GNSS from accessing each other */
	consys_rmw(consys, BUS_CR_LIGHT_SECURITY_CTRL, 0xc63, 0xc63);

	/* bus timeouts */
	consys_rmw(consys, BUS_CR_OFF_TIMEOUT_CTRL, BUS_TIMEOUT_VAL, 0x240);
	consys_set(consys, BUS_CR_OFF_TIMEOUT_CTRL, BUS_TIMEOUT_EN);
	consys_rmw(consys, BUS_CR_ON_ON_TIMEOUT_CTRL, BUS_TIMEOUT_VAL, 0x188);
	consys_set(consys, BUS_CR_ON_ON_TIMEOUT_CTRL, BUS_TIMEOUT_EN);
	consys_rmw(consys, BUS_CR_ON_VON_TIMEOUT_CTRL, BUS_TIMEOUT_VAL, 0x498);
	consys_set(consys, BUS_CR_ON_VON_TIMEOUT_CTRL, BUS_TIMEOUT_EN);

	/* off domain bus timeout generation */
	consys_set(consys, OFF_DEBUG_CTRL0, BIT(9));
	consys_rmw(consys, OFF_DEBUG_CTRL0, 0xffff0000, 0x11df0000);
	consys_set(consys, OFF_DEBUG_CTRL0, BIT(2));
	consys_set(consys, OFF_DEBUG_CTRL0, BIT(3));
	consys_set(consys, OFF_DEBUG_CTRL0, BIT(4));
	consys_clr(consys, OFF_DEBUG_CTRL0, BIT(9));

	/* bus PLL dividers; RF-SPI clock from BPLL / 13 */
	consys_set(consys, CLKGEN_BUS_BPLL_DIV_1, BIT(0));
	consys_set(consys, CLKGEN_BUS_BPLL_DIV_2, BIT(0));
	consys_set(consys, CLKGEN_BUS_WPLL_DIV_1, BIT(0));
	consys_set(consys, CLKGEN_BUS_WPLL_DIV_2, BIT(0));
	consys_clr(consys, CLKGEN_RFSPI_CK_CTRL, BIT(7));
	consys_set(consys, CLKGEN_RFSPI_CK_CTRL, BIT(6));
	consys_set(consys, CLKGEN_RFSPI_CK_CTRL, BIT(4));
	consys_set(consys, CLKGEN_RFSPI_INST2_SW_MODE, BIT(0));

	/* record the last RF-SPI writes */
	consys_rmw(consys, RFSPI_MCU_RECORD_CTL, 0x31ff, 0x1ff);

	/* sleep counter, host controlled */
	consys_set(consys, HOST_SLP_CNT_CTL, BIT(31));
	consys_set(consys, HOST_SLP_CNT_CTL, BIT(0));

	/* coexistence clocks on */
	consys_write(consys, CLKGEN_COEX_0_SET, 0xffffffff);
	consys_rmw(consys, CLKGEN_COEX_1_SET, 0xffff, 0xffff);

	/* bus clock under hardware control */
	consys_clr(consys, CLKGEN_BUS, BIT(0));

	consys_load_cmdbt(consys);

	/* restore on wakeup, then let the hardware put CONN_INFRA to sleep */
	consys_set(consys, CFG_ON_PWRCTRL0, BIT(6));
	consys_set(consys, CFG_ON_PWRCTRL0, BIT(0));
}

static int consys_supply_enable(struct mtk_consys *consys, int id, int uv)
{
	struct regulator *reg = consys->supplies[id].consumer;
	int ret;

	if (uv) {
		ret = regulator_set_voltage(reg, uv, uv);
		if (ret)
			return ret;
	}

	return regulator_enable(reg);
}

static void consys_supply_disable(struct mtk_consys *consys, int id)
{
	regulator_disable(consys->supplies[id].consumer);
}

/* Supplies of the A-die interface and core, enabled before CONN_INFRA */
static int consys_core_supplies_on(struct mtk_consys *consys)
{
	int ret;

	ret = consys_supply_enable(consys, CONSYS_VRFIO18, 1700000);
	if (ret)
		return ret;

	ret = consys_supply_enable(consys, CONSYS_VCN13, 0);
	if (ret)
		consys_supply_disable(consys, CONSYS_VRFIO18);

	return ret;
}

static void consys_core_supplies_off(struct mtk_consys *consys)
{
	consys_supply_disable(consys, CONSYS_VCN13);
	consys_supply_disable(consys, CONSYS_VRFIO18);
}

/* Supplies of the A-die radio blocks, enabled once the A-die is set up */
static int consys_rf_supplies_on(struct mtk_consys *consys)
{
	int ret;

	ret = consys_supply_enable(consys, CONSYS_VCN33_1, 3300000);
	if (ret)
		return ret;

	ret = consys_supply_enable(consys, CONSYS_VCN33_2, 0);
	if (ret)
		goto err_vcn33_1;

	ret = consys_supply_enable(consys, CONSYS_VANT18, 0);
	if (ret)
		goto err_vcn33_2;

	return 0;

err_vcn33_2:
	consys_supply_disable(consys, CONSYS_VCN33_2);
err_vcn33_1:
	consys_supply_disable(consys, CONSYS_VCN33_1);
	return ret;
}

static void consys_rf_supplies_off(struct mtk_consys *consys)
{
	consys_supply_disable(consys, CONSYS_VANT18);
	consys_supply_disable(consys, CONSYS_VCN33_2);
	consys_supply_disable(consys, CONSYS_VCN33_1);
}

static int consys_domain_on(struct mtk_consys *consys)
{
	int ret;

	ret = pm_runtime_resume_and_get(consys->dev);
	if (ret)
		return ret;

	fsleep(5000);
	return 0;
}

static void consys_domain_off(struct mtk_consys *consys)
{
	pm_runtime_put_sync(consys->dev);
	fsleep(5000);
}

static int consys_power_on_first(struct mtk_consys *consys, unsigned long next)
{
	int ret;

	ret = consys_core_supplies_on(consys);
	if (ret)
		return ret;

	/* no host clock request that would keep the host clock on */
	ret = regmap_clear_bits(consys->topckgen, TOPCKGEN_CONN_CK_CFG,
				CONN_VON_TOP_HOST_CK_REQ_EN);
	if (ret)
		goto err_supplies;

	ret = pinctrl_select_state(consys->pinctrl, consys->pins_on);
	if (ret)
		goto err_supplies;

	ret = consys_domain_on(consys);
	if (ret)
		goto err_pins;

	ret = consys_poll_chip_id(consys);
	if (ret)
		goto err_domain;

	ret = consys_emi_remap(consys);
	if (ret)
		goto err_domain;

	consys_ddie_config(consys);
	consys_wt_slp_config(consys);

	ret = consys_adie_config(consys);
	if (ret)
		goto err_domain;

	ret = consys_afe_config(consys);
	if (ret)
		goto err_domain;

	ret = consys_radio_status(consys, __ffs(next), true);
	if (ret)
		goto err_domain;

	ret = consys_adie_clock_buffers(consys, 0, next);
	if (ret)
		goto err_domain;

	consys_low_power_config(consys);

	ret = consys_rf_supplies_on(consys);
	if (ret)
		goto err_domain;

	return 0;

err_domain:
	consys_domain_off(consys);
err_pins:
	pinctrl_select_state(consys->pinctrl, consys->pins_off);
err_supplies:
	consys_core_supplies_off(consys);
	return ret;
}

static void consys_power_off_last(struct mtk_consys *consys)
{
	consys_domain_off(consys);
	pinctrl_select_state(consys->pinctrl, consys->pins_off);
	consys_rf_supplies_off(consys);
	/* the 3.3 V supplies go down first */
	fsleep(1000);
	consys_core_supplies_off(consys);
}

/* Another radio on or off while CONNSYS stays on */
static int consys_power_radio(struct mtk_consys *consys,
			      enum mtk_consys_radio radio, unsigned long next)
{
	bool on = next & BIT(radio);
	int ret;

	ret = consys_wakeup(consys);
	if (ret)
		return ret;

	ret = consys_radio_status(consys, radio, on);
	if (!ret) {
		ret = consys_adie_clock_buffers(consys, consys->radios, next);
		if (ret && on)
			consys_radio_status(consys, radio, false);
	}

	consys_sleep(consys);

	return ret;
}

/**
 * mtk_consys_power_on() - switch a radio of the subsystem on
 * @consys: the subsystem
 * @radio: the radio
 *
 * Powers the subsystem up if this is the first radio, and enables the
 * A-die clock buffers of @radio. The radio driver then starts its
 * processor.
 *
 * Return: 0 on success, -EALREADY if the radio is on, or another error.
 */
int mtk_consys_power_on(struct mtk_consys *consys, enum mtk_consys_radio radio)
{
	unsigned long next;
	int ret;

	if (!(CONSYS_RADIOS & BIT(radio)))
		return -EINVAL;

	mutex_lock(&consys->lock);
	next = consys->radios | BIT(radio);
	if (consys->radios & BIT(radio))
		ret = -EALREADY;
	else if (!consys->radios)
		ret = consys_power_on_first(consys, next);
	else
		ret = consys_power_radio(consys, radio, next);
	if (!ret)
		consys->radios = next;
	mutex_unlock(&consys->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(mtk_consys_power_on);

/**
 * mtk_consys_power_off() - switch a radio of the subsystem off
 * @consys: the subsystem
 * @radio: the radio, whose processor the radio driver has stopped
 *
 * Powers the subsystem down after the last radio.
 */
void mtk_consys_power_off(struct mtk_consys *consys, enum mtk_consys_radio radio)
{
	unsigned long next;

	if (!(CONSYS_RADIOS & BIT(radio)))
		return;

	mutex_lock(&consys->lock);
	if (consys->radios & BIT(radio)) {
		next = consys->radios & ~BIT(radio);
		if (!next)
			consys_power_off_last(consys);
		else if (consys_power_radio(consys, radio, next))
			dev_err(consys->dev, "radio %d off failed\n", radio);
		consys->radios = next;
	}
	mutex_unlock(&consys->lock);
}
EXPORT_SYMBOL_GPL(mtk_consys_power_off);

/**
 * mtk_consys_get_emi() - get the firmware memory of the subsystem
 * @consys: the subsystem
 * @base: physical address of the carve-out the boot loader loaded the
 *        firmware into
 * @size: its size
 */
void mtk_consys_get_emi(struct mtk_consys *consys, phys_addr_t *base, size_t *size)
{
	*base = consys->emi_base;
	*size = consys->emi_size;
}
EXPORT_SYMBOL_GPL(mtk_consys_get_emi);

/**
 * mtk_consys_get_regmap() - get the CONN_INFRA registers
 * @consys: the subsystem
 *
 * The radio drivers run the parts of CONN_INFRA that belong to their
 * processors themselves: power, reset and sleep protection of the radio
 * subsystem, its wakeup request, the ownership handshake with its firmware
 * and its software interrupts. The registers are at their offsets from the
 * start of CONN_INFRA and are reachable only while a radio is on.
 *
 * Return: the regmap.
 */
struct regmap *mtk_consys_get_regmap(struct mtk_consys *consys)
{
	return consys->regmap;
}
EXPORT_SYMBOL_GPL(mtk_consys_get_regmap);

/**
 * mtk_consys_get() - get the subsystem described by a device tree node
 * @np: the node
 *
 * Return: the subsystem, ERR_PTR(-EPROBE_DEFER) if this driver is not bound
 * to it yet. Release it with mtk_consys_put().
 */
static struct mtk_consys *mtk_consys_get(struct device_node *np)
{
	struct mtk_consys *consys = NULL;
	struct platform_device *pdev;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	if (pdev->dev.driver == &consys_driver.driver)
		consys = platform_get_drvdata(pdev);
	if (!consys) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return consys;
}

static void mtk_consys_put(void *data)
{
	struct mtk_consys *consys = data;

	put_device(consys->dev);
}

/**
 * devm_mtk_consys_get() - get the subsystem of a radio device
 * @dev: the radio device, whose node points at the subsystem with a
 *       "mediatek,consys" phandle
 *
 * Return: the subsystem or an ERR_PTR().
 */
struct mtk_consys *devm_mtk_consys_get(struct device *dev)
{
	struct mtk_consys *consys;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(dev->of_node, "mediatek,consys", 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	consys = mtk_consys_get(np);
	of_node_put(np);
	if (IS_ERR(consys))
		return consys;

	if (!device_link_add(dev, consys->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		mtk_consys_put(consys);
		return ERR_PTR(-EINVAL);
	}

	ret = devm_add_action_or_reset(dev, mtk_consys_put, consys);
	if (ret)
		return ERR_PTR(ret);

	return consys;
}
EXPORT_SYMBOL_GPL(devm_mtk_consys_get);

static int consys_get_pins(struct mtk_consys *consys)
{
	struct device *dev = consys->dev;

	consys->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(consys->pinctrl))
		return dev_err_probe(dev, PTR_ERR(consys->pinctrl), "no pins\n");

	consys->pins_off = pinctrl_lookup_state(consys->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(consys->pins_off))
		return dev_err_probe(dev, PTR_ERR(consys->pins_off), "no default pins\n");

	consys->pins_on = pinctrl_lookup_state(consys->pinctrl, "active");
	if (IS_ERR(consys->pins_on))
		return dev_err_probe(dev, PTR_ERR(consys->pins_on), "no active pins\n");

	consys->pins_adie = pinctrl_lookup_state(consys->pinctrl, "adie-config");
	if (IS_ERR(consys->pins_adie))
		return dev_err_probe(dev, PTR_ERR(consys->pins_adie),
				     "no adie-config pins\n");

	return 0;
}

/*
 * Only the radio drivers read the CONN_INFRA registers: a read while
 * CONN_INFRA is off, or of an unpopulated part of it, hangs the bus. As
 * precious registers, they are not read through debugfs.
 */
static bool consys_reg_precious(struct device *dev, unsigned int reg)
{
	return true;
}

static int consys_probe(struct platform_device *pdev)
{
	struct regmap_config regmap_config = {
		.name = "conn-infra",
		.reg_bits = 32,
		.val_bits = 32,
		.reg_stride = 4,
		.fast_io = true,
		.precious_reg = consys_reg_precious,
	};
	struct device *dev = &pdev->dev;
	struct mtk_consys *consys;
	struct resource *res;
	u64 emi_base;
	int i, ret;

	consys = devm_kzalloc(dev, sizeof(*consys), GFP_KERNEL);
	if (!consys)
		return -ENOMEM;
	consys->dev = dev;
	mutex_init(&consys->lock);
	spin_lock_init(&consys->rfspi_lock);

	/*
	 * The radio drivers control their own parts of CONN_INFRA (their
	 * power, sleep protection and wakeup registers), through the regmap
	 * or their own mapping: share the region.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	consys->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!consys->base)
		return -ENOMEM;

	regmap_config.max_register = resource_size(res) - 4;
	consys->regmap = devm_regmap_init_mmio(dev, consys->base, &regmap_config);
	if (IS_ERR(consys->regmap))
		return PTR_ERR(consys->regmap);

	ret = of_property_read_u64(dev->of_node, "emi-addr", &emi_base);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware memory from the boot loader\n");
	consys->emi_base = emi_base;

	ret = of_property_read_u32(dev->of_node, "emi-size", &consys->emi_size);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware memory size\n");

	consys->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							   "mediatek,topckgen");
	if (IS_ERR(consys->topckgen))
		return dev_err_probe(dev, PTR_ERR(consys->topckgen), "no topckgen\n");

	for (i = 0; i < CONSYS_NUM_SUPPLIES; i++)
		consys->supplies[i].supply = consys_supply_names[i];
	ret = devm_regulator_bulk_get(dev, CONSYS_NUM_SUPPLIES, consys->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = consys_get_pins(consys);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, consys);

	return 0;
}

/* The CONN power domain goes off in system sleep: no radio may be on */
static int consys_suspend(struct device *dev)
{
	struct mtk_consys *consys = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&consys->lock);
	if (consys->radios) {
		dev_err(dev, "radios %#lx still on\n", consys->radios);
		ret = -EBUSY;
	}
	mutex_unlock(&consys->lock);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(consys_pm_ops, consys_suspend, NULL);

static const struct of_device_id consys_of_match[] = {
	{ .compatible = "mediatek,mt6878-6637-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, consys_of_match);

static struct platform_driver consys_driver = {
	.probe = consys_probe,
	.driver = {
		.name = "mtk-consys",
		.of_match_table = consys_of_match,
		.pm = pm_sleep_ptr(&consys_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(consys_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 connectivity subsystem power control");
MODULE_LICENSE("GPL");
