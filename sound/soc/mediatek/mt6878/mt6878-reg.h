/* SPDX-License-Identifier: GPL-2.0 */
/*
 * mt6878-reg.h  --  MediaTek MT6878 AFE register definitions
 *
 * Only the registers used by the driver (DL0/DL1/VUL0 memif, IRQ0/IRQ1/
 * IRQ13, ETDM IN4/OUT4, interconnect O116/O117) are listed.  Offsets and
 * bit fields are taken from MediaTek's downstream mt6878-reg.h.
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#ifndef _MT6878_REG_H_
#define _MT6878_REG_H_

#include <linux/bits.h>

/* audio top */
#define AUDIO_TOP_CON0			0x0000
#define AUDIO_TOP_CON1			0x0004
#define AUDIO_TOP_CON2			0x0008
#define AUDIO_TOP_CON3			0x000c
#define AUDIO_TOP_CON4			0x0010
#define AUDIO_ENGEN_CON0		0x0014
#define AFE_APLL1_TUNER_CFG		0x0030
#define AFE_APLL1_TUNER_MON0		0x0034
#define AFE_APLL2_TUNER_CFG		0x0038
#define AFE_APLL2_TUNER_MON0		0x003c
#define AFE_SPM_CONTROL_ACK		0x0064
#define AUDIO_TOP_IP_VERSION		0x006c
#define AUDIO_ENGEN_CON0_MON		0x007c

/* AUDIO_TOP_CON4 */
#define CG_AUDIO_HOPPING_CK_SFT		0
#define CG_AUDIO_F26M_CK_SFT		1
#define CG_APLL1_CK_SFT			2
#define CG_APLL2_CK_SFT			3
#define PDN_APLL_TUNER2_SFT		12
#define PDN_APLL_TUNER1_SFT		13
#define AUDIO_TOP_CON4_ALL_GATED	0x3fff

/* AUDIO_ENGEN_CON0 */
#define AUDIO_26M_EN_ON_SFT		0
#define AUDIO_APLL1_EN_ON_SFT		2
#define AUDIO_APLL2_EN_ON_SFT		3

/* AFE_APLLx_TUNER_CFG */
#define FREQ_TUNER_EN_SFT		0
#define AFE_APLL_TUNER_CFG_MASK		0x0000fff7
#define AFE_APLL1_TUNER_CFG_VAL		0x00000372
#define AFE_APLL2_TUNER_CFG_VAL		0x00000374

/* irq */
#define AFE_IRQ_MCU_EN			0x0100
#define AFE_IRQ_MCU_DSP_EN		0x0104
#define AFE_IRQ_MCU_DSP2_EN		0x0108
#define AFE_IRQ_MCU_SCP_EN		0x010c
#define AFE_IRQ_MCU_STATUS		0x0120
#define AFE_CUSTOM_IRQ_MCU_STATUS	0x0124
#define AFE_IRQ0_MCU_CFG0		0x0140
#define AFE_IRQ0_MCU_CFG1		0x0144
#define AFE_IRQ1_MCU_CFG0		0x0148
#define AFE_IRQ1_MCU_CFG1		0x014c
#define AFE_IRQ13_MCU_CFG0		0x01a8
#define AFE_IRQ13_MCU_CFG1		0x01ac
#define AFE_IRQ26_MCU_CFG1		0x0214
#define AFE_IRQ_MCU_MON0		0x0300
#define AFE_IRQ26_CNT_MON		0x0378

#define AFE_IRQ_STATUS_BITS		0x07ffffff

/* AFE_IRQn_MCU_CFG0 (same layout for all n) */
#define AFE_IRQ_MCU_ON_SFT		0
#define AFE_IRQ_MCU_FS_SFT		4
#define AFE_IRQ_MCU_FS_MASK		0x1f
/* AFE_IRQn_MCU_CFG1 */
#define AFE_IRQ_CNT_SFT			0
#define AFE_IRQ_CNT_MASK		0xffffff
#define AFE_IRQ_MISS_FLAG_CLR_CFG_SFT	30
#define AFE_IRQ_CLR_CFG_SFT		31
/*
 * The clear bits are edge triggered: the downstream driver toggles both
 * (read, xor, write back) to clear a pending interrupt.
 */
#define AFE_IRQ_CLR_TOGGLE_BITS		(BIT(AFE_IRQ_CLR_CFG_SFT) | \
					 BIT(AFE_IRQ_MISS_FLAG_CLR_CFG_SFT))

/* ETDM IN4 */
#define ETDM_IN4_CON0			0x13c0
#define ETDM_IN4_CON1			0x13c4
#define ETDM_IN4_CON2			0x13c8
#define ETDM_IN4_CON3			0x13cc
#define ETDM_IN4_CON4			0x13d0
#define ETDM_IN4_CON8			0x13e0
#define ETDM_IN4_CON9			0x13e4
#define ETDM_IN4_MON			0x13e8

/* ETDM OUT4 */
#define ETDM_OUT4_CON0			0x1580
#define ETDM_OUT4_CON1			0x1584
#define ETDM_OUT4_CON4			0x1590
#define ETDM_OUT4_MON			0x15a8

#define ETDM_4_7_COWORK_CON0		0x1690

/* ETDM_IN4_CON0 */
#define REG_ETDM_IN_EN_SFT		0
#define REG_SYNC_MODE_SFT		1
#define REG_SLAVE_MODE_SFT		5
#define REG_FMT_SFT			6
#define REG_FMT_MASK_SFT		(0x7 << 6)
#define REG_BIT_LENGTH_SFT		11
#define REG_BIT_LENGTH_MASK_SFT		(0x1f << 11)
#define REG_WORD_LENGTH_SFT		16
#define REG_WORD_LENGTH_MASK_SFT	(0x1f << 16)
#define REG_CH_NUM_SFT			23
#define REG_CH_NUM_MASK_SFT		(0x1f << 23)
#define REG_RELATCH_1X_EN_DOMAIN_SEL_SFT	28
#define REG_RELATCH_1X_EN_DOMAIN_SEL_MASK_SFT	(0x7 << 28)

/* ETDM_IN4_CON1 */
#define REG_INITIAL_COUNT_SFT		0
#define REG_INITIAL_COUNT_MASK_SFT	(0x1f << 0)
#define REG_INITIAL_POINT_SFT		5
#define REG_INITIAL_POINT_MASK_SFT	(0x1f << 5)
#define REG_LRCK_RESET_SFT		15

/* ETDM_IN4_CON2 */
#define REG_CLOCK_SOURCE_SEL_SFT	10
#define REG_CLOCK_SOURCE_SEL_MASK_SFT	(0x7 << 10)
#define REG_CK_EN_SEL_AUTO_SFT		14
#define REG_MULTI_IP_MODE_SFT		31

/* ETDM_IN4_CON3 */
#define REG_FS_TIMING_SEL_SFT		26
#define REG_FS_TIMING_SEL_MASK_SFT	(0x1f << 26)

/* ETDM_IN4_CON4 */
#define REG_RELATCH_1X_EN_SEL_SFT	20
#define REG_RELATCH_1X_EN_SEL_MASK_SFT	(0x1f << 20)

/* ETDM_IN4_CON8 */
#define REG_AFIFO_MODE_MASK_SFT		(0x1f << 0)
#define REG_ETDM_USE_AFIFO_SFT		8

/* ETDM_IN4_CON9 */
#define REG_ALMOST_END_CH_COUNT_MASK_SFT	(0x1f << 0)
#define REG_ALMOST_END_BIT_COUNT_MASK_SFT	(0x1f << 5)
#define REG_OUT2LATCH_TIME_SFT		10
#define REG_OUT2LATCH_TIME_MASK_SFT	(0x1f << 10)

/* ETDM_OUT4_CON0 */
#define OUT_REG_ETDM_OUT_EN_SFT		0
#define OUT_REG_SLAVE_MODE_SFT		5
#define OUT_REG_FMT_SFT			6
#define OUT_REG_FMT_MASK_SFT		(0x7 << 6)
#define OUT_REG_BIT_LENGTH_SFT		11
#define OUT_REG_BIT_LENGTH_MASK_SFT	(0x1f << 11)
#define OUT_REG_WORD_LENGTH_SFT		16
#define OUT_REG_WORD_LENGTH_MASK_SFT	(0x1f << 16)
#define OUT_REG_CH_NUM_SFT		23
#define OUT_REG_CH_NUM_MASK_SFT		(0x1f << 23)
#define OUT_REG_RELATCH_DOMAIN_SEL_SFT	28
#define OUT_REG_RELATCH_DOMAIN_SEL_MASK_SFT	(0x7 << 28)

/* ETDM_OUT4_CON1 */
#define OUT_REG_INITIAL_COUNT_SFT	0
#define OUT_REG_INITIAL_COUNT_MASK_SFT	(0x1f << 0)
#define OUT_REG_INITIAL_POINT_SFT	5
#define OUT_REG_INITIAL_POINT_MASK_SFT	(0x1f << 5)
#define OUT_REG_LRCK_RESET_SFT		15

/* ETDM_OUT4_CON4 */
#define OUT_REG_FS_TIMING_SEL_SFT	0
#define OUT_REG_FS_TIMING_SEL_MASK_SFT	(0x1f << 0)
#define OUT_REG_CLOCK_SOURCE_SEL_SFT	6
#define OUT_REG_CLOCK_SOURCE_SEL_MASK_SFT	(0x7 << 6)
#define OUT_REG_RELATCH_EN_SEL_SFT	24
#define OUT_REG_RELATCH_EN_SEL_MASK_SFT	(0x1f << 24)

/* ETDM_4_7_COWORK_CON0 */
#define ETDM_OUT4_SLAVE_SEL_SFT		8
#define ETDM_OUT4_SLAVE_SEL_MASK_SFT	(0xf << 8)
#define ETDM_IN4_SLAVE_SEL_SFT		24
#define ETDM_IN4_SLAVE_SEL_MASK_SFT	(0xf << 24)

/* interconnect: O116/O117 = ETDM OUT4 CH1/CH2, inputs I032..I063 */
#define AFE_CONN116_1			0x2f04
#define AFE_CONN117_1			0x2f24
#define I_DL0_CH1			(32 - 32)	/* I032 */
#define I_DL0_CH2			(33 - 32)	/* I033 */
#define I_DL1_CH1			(34 - 32)	/* I034 */
#define I_DL1_CH2			(35 - 32)	/* I035 */

#define AFE_CONN_MON0			0x4084
#define AFE_CONN_MON5			0x4098

#define AFE_CBIP_CFG0			0x4380

/* memif */
#define AFE_MEMIF_CON0			0x4400
#define CPU_HD_ALIGN_SFT		1

#define AFE_DL0_BASE_MSB		0x4440
#define AFE_DL0_BASE			0x4444
#define AFE_DL0_CUR_MSB			0x4448
#define AFE_DL0_CUR			0x444c
#define AFE_DL0_END_MSB			0x4450
#define AFE_DL0_END			0x4454
#define AFE_DL0_RCH_MON			0x4458
#define AFE_DL0_LCH_MON			0x445c
#define AFE_DL0_CON0			0x4460
#define AFE_DL0_MON0			0x4464
#define AFE_DL1_BASE_MSB		0x4470
#define AFE_DL1_BASE			0x4474
#define AFE_DL1_CUR_MSB			0x4478
#define AFE_DL1_CUR			0x447c
#define AFE_DL1_END_MSB			0x4480
#define AFE_DL1_END			0x4484
#define AFE_DL1_RCH_MON			0x4488
#define AFE_DL1_LCH_MON			0x448c
#define AFE_DL1_CON0			0x4490
#define AFE_DL1_MON0			0x4494

#define AFE_VUL0_BASE_MSB		0x4d60
#define AFE_VUL0_BASE			0x4d64
#define AFE_VUL0_CUR_MSB		0x4d68
#define AFE_VUL0_CUR			0x4d6c
#define AFE_VUL0_END_MSB		0x4d70
#define AFE_VUL0_END			0x4d74
#define AFE_VUL0_RCH_MON		0x4d78
#define AFE_VUL0_LCH_MON		0x4d7c
#define AFE_VUL0_CON0			0x4d80
#define AFE_VUL0_MON0			0x4d84

/* AFE_VUL0_CON0 */
#define VUL0_HD_MODE_SFT		0
#define VUL0_HALIGN_SFT			2
#define VUL0_NORMAL_MODE_SFT		3
#define VUL0_MONO_SFT			4
#define VUL0_SEL_FS_SFT			8
#define VUL0_SEL_FS_MASK		0x1f
#define VUL0_ON_SFT			28

/* AFE_DLn_CON0 (same layout for DL0/DL1) */
#define DL_HD_MODE_SFT			0
#define DL_HALIGN_SFT			2
#define DL_NORMAL_MODE_SFT		3
#define DL_MONO_SFT			4
#define DL_PBUF_SIZE_SFT		5
#define DL_PBUF_SIZE_MASK		0x3
#define DL_SEL_FS_SFT			8
#define DL_SEL_FS_MASK			0x1f
#define DL_MINLEN_SFT			20
#define DL_MINLEN_MASK			0x3
#define DL_ON_SFT			28

#define AFE_MAX_REGISTER		0x78fc

#endif
