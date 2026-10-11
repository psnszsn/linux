/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 CCCI modem: registers and secure monitor calls
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#ifndef __MTK_CCCI_REGS_H__
#define __MTK_CCCI_REGS_H__

#include <linux/bits.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

/* CCIF */
#define APCCIF_BUSY		0x04
#define APCCIF_TCHNUM		0x0c
#define APCCIF_RCHNUM		0x10
#define APCCIF_ACK		0x14
#define APCCIF_CHDATA		0x100

#define CCIF_CHANNELS		24
#define CCIF_SRAM_SIZE		512
/* Location of the modem debug memory, at the end of the SRAM */
#define CCIF_SRAM_MDSS_DBG	(APCCIF_CHDATA + CCIF_SRAM_SIZE - 12)
#define CCIF_SRAM_MDSS_MAGIC	0x7274626e

/* CCIF channels */
#define H2D_SRAM			15
#define H2D_EXCEPTION_ACK		16
#define H2D_EXCEPTION_CLEARQ_ACK	17
#define D2H_SRAM			15
#define D2H_EXCEPTION_INIT		16
#define D2H_EXCEPTION_INIT_DONE		17
#define D2H_EXCEPTION_CLEARQ_DONE	18
#define D2H_EXCEPTION_ALLQ_RESET	19
#define AP_MD_PEER_WAKEUP		20
#define AP_MD_SEQ_ERROR			21

/* INFRACFG software resets */
#define INFRACFG_RST_SET	0xf50
#define INFRACFG_RST_CLR	0xf54
#define INFRACFG_RST_DPMAIF	BIT(22)
#define INFRACFG_RST_CCIF	BIT(26)

/* INFRACFG_AO: CCIF4/5 modem side ready and power controls */
#define INFRA_AO_PCCIF_CTRL	0xbf0
#define INFRA_AO_PCCIF_OFF	0xf7ff

/* Secure monitor calls of the modem */
#define MTK_SIP_KERNEL_CCCI_CONTROL	MTK_SIP_SMC_CMD(0x505)
#define MD_POWER_CONFIG		6
#define  MD_KERNEL_BOOT_UP	0
#define  MD_CHECK_FLAG		2
#define  MD_CHECK_DONE		3
#define  MD_BOOT_STATUS		4
#define MD_CLOCK_REQUEST	5
#define  MD_WAKEUP_AP_SRC	3
#define   MD_WAKEUP_CCIF	1
#define   MD_WAKEUP_DPMAIF	4
#define MD_FLIGHT_MODE_SET	7
#define CCIF_CLK_REQUEST	14
#define CCIF_CLK_RELEASE	15

#endif /* __MTK_CCCI_REGS_H__ */
