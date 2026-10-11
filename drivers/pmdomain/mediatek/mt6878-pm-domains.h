/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 power domains
 *
 * Domain data from the MediaTek downstream mtk-scpsys-mt6878.c. The power
 * acknowledges of each domain are in bits 30 and 31 of its control register.
 */

#ifndef __SOC_MEDIATEK_MT6878_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6878_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mediatek,mt6878-power.h>

/* Runtime power off switches, module parameters of mtk-pm-domains.c */
extern bool mt6878_csi_rx_off;
extern bool mt6878_cam_main_off;
extern bool mt6878_cam_vcore_off;
extern bool mt6878_mm_proc_off;

#define MT6878_PWR_ACK			BIT(30)
#define MT6878_PWR_ACK_2ND		BIT(31)

#define MT6878_PROT_EN_MMSYS_STA_0_SET	0x0c14
#define MT6878_PROT_EN_MMSYS_STA_0_CLR	0x0c18
#define MT6878_PROT_EN_MMSYS_STA_0_RDY	0x0c1c
#define MT6878_PROT_EN_MMSYS_STA_1_SET	0x0c24
#define MT6878_PROT_EN_MMSYS_STA_1_CLR	0x0c28
#define MT6878_PROT_EN_MMSYS_STA_1_RDY	0x0c2c
#define MT6878_PROT_EN_INFRASYS_STA_0_SET	0x0c44
#define MT6878_PROT_EN_INFRASYS_STA_0_CLR	0x0c48
#define MT6878_PROT_EN_INFRASYS_STA_0_RDY	0x0c4c
#define MT6878_PROT_EN_INFRASYS_STA_1_SET	0x0c54
#define MT6878_PROT_EN_INFRASYS_STA_1_CLR	0x0c58
#define MT6878_PROT_EN_INFRASYS_STA_1_RDY	0x0c5c
#define MT6878_PROT_EN_PERISYS_STA_0_SET	0x0c84
#define MT6878_PROT_EN_PERISYS_STA_0_CLR	0x0c88
#define MT6878_PROT_EN_PERISYS_STA_0_RDY	0x0c8c
#define MT6878_PROT_EN_MCU_STA_0_SET	0x0c94
#define MT6878_PROT_EN_MCU_STA_0_CLR	0x0c98
#define MT6878_PROT_EN_MCU_STA_0_RDY	0x0c9c
#define MT6878_PROT_EN_MD_STA_0_SET	0x0ca4
#define MT6878_PROT_EN_MD_STA_0_CLR	0x0ca8
#define MT6878_PROT_EN_MD_STA_0_RDY	0x0cac
#define MT6878_PROT_EN_DRAMC_STA_0_SET	0x0cc4
#define MT6878_PROT_EN_DRAMC_STA_0_CLR	0x0cc8
#define MT6878_PROT_EN_DRAMC_STA_0_RDY	0x0ccc

#define MT6878_NEMI_PROT_EN_GLITCH_SET	0x0084
#define MT6878_NEMI_PROT_EN_GLITCH_CLR	0x0088
#define MT6878_NEMI_PROT_EN_GLITCH_RDY	0x008c

#define MT6878_VLP_TOPAXI_PROTECTEN_SET	0x0214
#define MT6878_VLP_TOPAXI_PROTECTEN_CLR	0x0218
#define MT6878_VLP_TOPAXI_PROTECTEN_STA	0x0220

#define MT6878_BP(_flags_macro, _mask, _reg)				\
	_flags_macro(INFRA, _mask, MT6878_PROT_EN_##_reg##_SET,		\
		     MT6878_PROT_EN_##_reg##_CLR, MT6878_PROT_EN_##_reg##_RDY)

#define MT6878_DOMAIN(_name, _ctl, _caps)				\
	.name = _name,							\
	.sta_mask = MT6878_PWR_ACK,					\
	.sta2nd_mask = MT6878_PWR_ACK_2ND,				\
	.ctl_offs = _ctl,						\
	.pwr_sta_offs = _ctl,						\
	.pwr_sta2nd_offs = _ctl,					\
	.caps = MTK_SCPD_STAGED_PWR_ACK | (_caps)

#define MT6878_SRAM							\
	.sram_pdn_bits = BIT(8),					\
	.sram_pdn_ack_bits = BIT(12)

/* Domains whose boot state the kernel cannot restore stay on once used. */
#define MT6878_NEVER_OFF	(MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_SKIP_IF_ON | \
				 MTK_SCPD_NO_POWER_OFF)
#define MT6878_DEFAULT_OFF (MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_SKIP_IF_ON)

#define MT6878_CAM_CHILDREN	(BIT(MT6878_POWER_DOMAIN_CAM_SUBA) |	\
				 BIT(MT6878_POWER_DOMAIN_CAM_SUBB) |	\
				 BIT(MT6878_POWER_DOMAIN_CAM_CCU) |	\
				 BIT(MT6878_POWER_DOMAIN_CAM_CCU_AO))

/* SMI common configuration lost when MM_INFRA or CAM_VCORE powers off */
static const u16 mt6878_smi_common0_regs[] = {
	0x104, 0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x120,
	0x100, 0x220, 0x234, 0x238, 0x23c, 0x300, 0x444,
};

static const u16 mt6878_smi_sub_common_regs[] = {
	0x104, 0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x120,
	0x100, 0x244, 0x444,
};

#define MT6878_SMI_COMMON0						\
	{ mt6878_smi_common0_regs, ARRAY_SIZE(mt6878_smi_common0_regs) }
#define MT6878_SMI_SUB_COMMON						\
	{ mt6878_smi_sub_common_regs, ARRAY_SIZE(mt6878_smi_sub_common_regs) }

/* MM_INFRA: SMI common 0, 3, 4, 9 and 10 */
static const struct scpsys_smi_context mt6878_mm_infra_smi[] = {
	MT6878_SMI_COMMON0,
	MT6878_SMI_SUB_COMMON,
	MT6878_SMI_SUB_COMMON,
	MT6878_SMI_SUB_COMMON,
	MT6878_SMI_SUB_COMMON,
};

/* CAM_VCORE: SMI common 31 */
static const struct scpsys_smi_context mt6878_cam_vcore_smi[] = {
	MT6878_SMI_SUB_COMMON,
};

static const struct scpsys_hwv_domain_data mt6878_hwv_mm_infra = {
	.name = "mm-infra",
	.set = 0x0198,
	.clr = 0x019c,
	.done = 0x141c,
	.en = 0x1410,
	.set_sta = 0x146c,
	.clr_sta = 0x1470,
	.setclr_bit = 0,
	.sta_bit = 0,
};

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6878[] = {
	BUS_PROT_BLOCK_INFRA, BUS_PROT_BLOCK_VLP, BUS_PROT_BLOCK_NEMI,
};

static const struct scpsys_domain_data scpsys_domain_data_mt6878[] = {
	/*
	 * The boot loader leaves the modem on. Its driver takes the domain
	 * over, keeps it on while the modem runs, including in system sleep,
	 * and switches it off otherwise. Only the first power acknowledge
	 * of the modem is valid, and the reset is left to the modem.
	 */
	[MT6878_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = MT6878_PWR_ACK,
		.ctl_offs = 0xe00,
		.pwr_sta_offs = 0xe00,
		.pwr_sta2nd_offs = 0xe00,
		.ext_buck_iso_offs = 0xf24,
		.ext_buck_iso_mask = GENMASK(1, 0),
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR, BIT(9), INFRASYS_STA_1),
			MT6878_BP(BUS_PROT_WR, BIT(11), INFRASYS_STA_0),
			BUS_PROT_WR(NEMI, BIT(6) | BIT(7),
				    MT6878_NEMI_PROT_EN_GLITCH_SET,
				    MT6878_NEMI_PROT_EN_GLITCH_CLR,
				    MT6878_NEMI_PROT_EN_GLITCH_RDY),
		},
		.caps = MTK_SCPD_MODEM_PWRSEQ | MTK_SCPD_EXT_BUCK_ISO |
			MTK_SCPD_EXT_BUCK_ISO_AFTER_OFF |
			MTK_SCPD_SKIP_RESET_B | MTK_SCPD_ACTIVE_WAKEUP |
			MT6878_DEFAULT_OFF,
	},
	[MT6878_POWER_DOMAIN_CONN] = {
		MT6878_DOMAIN("conn", 0xe04, MT6878_DEFAULT_OFF),
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(1), MCU_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(12), INFRASYS_STA_1),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(0), MCU_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(8), INFRASYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_AUDIO] = {
		MT6878_DOMAIN("audio", 0xe18,
			      MT6878_DEFAULT_OFF | MTK_SCPD_SYSTEM_SLEEP_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(6), PERISYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_ISP_MAIN] = {
		MT6878_DOMAIN("isp-main", 0xe28, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(2), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(3), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(4), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(5), MMSYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_ISP_DIP1] = {
		MT6878_DOMAIN("isp-dip1", 0xe2c, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(6), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(7), MMSYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_ISP_VCORE] = {
		MT6878_DOMAIN("isp-vcore", 0xe34, MT6878_NEVER_OFF),
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(8), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(7) | BIT(8), MMSYS_STA_1),
		},
	},
	[MT6878_POWER_DOMAIN_VDE0] = {
		MT6878_DOMAIN("vde0", 0xe38, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(20), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(13), MMSYS_STA_1),
		},
	},
	[MT6878_POWER_DOMAIN_VEN0] = {
		MT6878_DOMAIN("ven0", 0xe40, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(12), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(12), MMSYS_STA_1),
		},
	},
	[MT6878_POWER_DOMAIN_CAM_MAIN] = {
		MT6878_DOMAIN("cam-main", 0xe48, MT6878_DEFAULT_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR, BIT(29), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR, BIT(30), MMSYS_STA_0),
		},
		.off_allowed = &mt6878_cam_main_off,
		.hw_children = MT6878_CAM_CHILDREN,
	},
	[MT6878_POWER_DOMAIN_CAM_SUBA] = {
		MT6878_DOMAIN("cam-suba", 0xe50, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(25), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(26), MMSYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_CAM_SUBB] = {
		MT6878_DOMAIN("cam-subb", 0xe54, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(27), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(28), MMSYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_CAM_VCORE] = {
		MT6878_DOMAIN("cam-vcore", 0xe5c, MT6878_DEFAULT_OFF),
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR, BIT(31), MMSYS_STA_0),
			MT6878_BP(BUS_PROT_WR, BIT(9) | BIT(10), MMSYS_STA_1),
		},
		.off_allowed = &mt6878_cam_vcore_off,
		.hw_children = BIT(MT6878_POWER_DOMAIN_CAM_MAIN) | MT6878_CAM_CHILDREN,
		.smi_ctx = mt6878_cam_vcore_smi,
		.num_smi_ctx = ARRAY_SIZE(mt6878_cam_vcore_smi),
	},
	[MT6878_POWER_DOMAIN_CAM_CCU] = {
		MT6878_DOMAIN("cam-ccu", 0xe60, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(8) | BIT(10), DRAMC_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(9) | BIT(11) | BIT(12),
				  DRAMC_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(13), INFRASYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_CAM_CCU_AO] = {
		MT6878_DOMAIN("cam-ccu-ao", 0xe64, MT6878_NEVER_OFF),
	},
	[MT6878_POWER_DOMAIN_DISP] = {
		MT6878_DOMAIN("disp", 0xe70,
			      MT6878_DEFAULT_OFF | MTK_SCPD_SYSTEM_SLEEP_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(0) | BIT(1) | BIT(18),
				  MMSYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_MM_INFRA] = {
		MT6878_DOMAIN("mm-infra", 0xe78,
			      MTK_SCPD_INFRA_PWR_CTL | MTK_SCPD_SYSTEM_SLEEP_OFF),
		.hwv = &mt6878_hwv_mm_infra,
		.hw_children = BIT(MT6878_POWER_DOMAIN_ISP_VCORE) |
			       BIT(MT6878_POWER_DOMAIN_VDE0) |
			       BIT(MT6878_POWER_DOMAIN_VEN0) |
			       BIT(MT6878_POWER_DOMAIN_CAM_VCORE) |
			       BIT(MT6878_POWER_DOMAIN_CAM_MAIN) |
			       BIT(MT6878_POWER_DOMAIN_CAM_SUBA) |
			       BIT(MT6878_POWER_DOMAIN_CAM_SUBB) |
			       BIT(MT6878_POWER_DOMAIN_CSI_RX) |
			       BIT(MT6878_POWER_DOMAIN_DISP) |
			       BIT(MT6878_POWER_DOMAIN_MM_PROC_DORMANT),
		.smi_ctx = mt6878_mm_infra_smi,
		.num_smi_ctx = ARRAY_SIZE(mt6878_mm_infra_smi),
	},
	[MT6878_POWER_DOMAIN_MM_PROC_DORMANT] = {
		/* The video coprocessor stays parked: its SRAM sleeps, not off */
		MT6878_DOMAIN("mm-proc-dormant", 0xe7c,
			      MT6878_DEFAULT_OFF | MTK_SCPD_SRAM_PDN_INVERTED |
			      MTK_SCPD_SRAM_ISO),
		.sram_pdn_bits = BIT(9),
		.sram_pdn_ack_bits = BIT(13),
		.bp_cfg = {
			BUS_PROT_WR_IGN(VLP, BIT(8),
					MT6878_VLP_TOPAXI_PROTECTEN_SET,
					MT6878_VLP_TOPAXI_PROTECTEN_CLR,
					MT6878_VLP_TOPAXI_PROTECTEN_STA),
			BUS_PROT_WR_IGN(VLP, BIT(9) | BIT(10),
					MT6878_VLP_TOPAXI_PROTECTEN_SET,
					MT6878_VLP_TOPAXI_PROTECTEN_CLR,
					MT6878_VLP_TOPAXI_PROTECTEN_STA),
		},
		.off_allowed = &mt6878_mm_proc_off,
	},
	[MT6878_POWER_DOMAIN_CSI_RX] = {
		MT6878_DOMAIN("csi-rx", 0xe9c, MT6878_DEFAULT_OFF),
		.off_allowed = &mt6878_csi_rx_off,
	},
	[MT6878_POWER_DOMAIN_SSUSB] = {
		MT6878_DOMAIN("ssusb", 0xea8, MT6878_NEVER_OFF),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(7), PERISYS_STA_0),
		},
	},
	[MT6878_POWER_DOMAIN_MFG0_SHUTDOWN] = {
		MT6878_DOMAIN("mfg0-shutdown", 0xeb4,
			      MT6878_NEVER_OFF | MTK_SCPD_SRAM_ISO),
		MT6878_SRAM,
		.bp_cfg = {
			MT6878_BP(BUS_PROT_WR_IGN, BIT(4), MD_STA_0),
			MT6878_BP(BUS_PROT_WR_IGN, BIT(9), INFRASYS_STA_0),
		},
	},
};

static const struct scpsys_soc_data mt6878_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6878,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6878),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6878,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6878),
};

#endif /* __SOC_MEDIATEK_MT6878_PM_DOMAINS_H */
