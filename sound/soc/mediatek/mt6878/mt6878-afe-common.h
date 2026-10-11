/* SPDX-License-Identifier: GPL-2.0 */
/*
 * mt6878-afe-common.h  --  MediaTek MT6878 AFE definitions
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#ifndef _MT6878_AFE_COMMON_H_
#define _MT6878_AFE_COMMON_H_

#include <linux/mutex.h>
#include <sound/soc.h>

#include "mt6878-reg.h"
#include "../common/mtk-base-afe.h"

enum {
	MT6878_MEMIF_DL0,
	MT6878_MEMIF_DL1,
	MT6878_MEMIF_VUL0,
	MT6878_MEMIF_NUM,
	MT6878_DAI_I2S_OUT4 = MT6878_MEMIF_NUM,
	MT6878_DAI_ADDA,
	MT6878_DAI_NUM,
};

/*
 * DL0 -> IRQ0, DL1 -> IRQ1 and VUL0 -> IRQ13 (bit n of AFE_IRQ_MCU_STATUS).
 * These are indices into the irq table; the hardware IRQ number is
 * mtk_base_irq_data.id.
 */
enum {
	MT6878_IRQ_0,
	MT6878_IRQ_1,
	MT6878_IRQ_13,
	MT6878_IRQ_NUM,
};

enum {
	MT6878_MTKAIF_PROTOCOL_1 = 0,
	MT6878_MTKAIF_PROTOCOL_2,
	MT6878_MTKAIF_PROTOCOL_2_CLK_P2,
};

#define MT6878_MTKAIF_MISO_NUM	3

enum {
	MT6878_APLL1 = 0,	/* 180.6336 MHz, 44.1 kHz family */
	MT6878_APLL2,		/* 196.608 MHz, 48 kHz family */
	MT6878_APLL_NUM,
};

/* rate encoding shared by memif/irq fs and the ETDM relatch selector */
enum {
	MT6878_RATE_8K = 0x0,
	MT6878_RATE_11K = 0x1,
	MT6878_RATE_12K = 0x2,
	MT6878_RATE_16K = 0x4,
	MT6878_RATE_22K = 0x5,
	MT6878_RATE_24K = 0x6,
	MT6878_RATE_32K = 0x8,
	MT6878_RATE_44K = 0x9,
	MT6878_RATE_48K = 0xa,
	MT6878_RATE_88K = 0xd,
	MT6878_RATE_96K = 0xe,
	MT6878_RATE_176K = 0x11,
	MT6878_RATE_192K = 0x12,
	MT6878_RATE_352K = 0x15,
	MT6878_RATE_384K = 0x16,
};

enum {
	MT6878_MEMIF_PBUF_SIZE_32_BYTES,
	MT6878_MEMIF_PBUF_SIZE_64_BYTES,
	MT6878_MEMIF_PBUF_SIZE_128_BYTES,
	MT6878_MEMIF_PBUF_SIZE_256_BYTES,
};

struct clk;
struct pinctrl;
struct pinctrl_state;

struct mt6878_afe_private {
	struct clk **clk;

	/* optional pin states, NULL when not in the device tree */
	struct pinctrl *pinctrl;
	struct pinctrl_state *i2s4_on[2];
	struct pinctrl_state *i2s4_off[2];

	/* SPM DRAM vote, see mt6878_afe_dram_request() */
	struct mutex dram_lock;
	int dram_resource_counter;

	/* ETDM OUT4 state */
	int etdm_out4_apll;	/* enabled APLL, or -1 */
	bool etdm_out4_on;

	/* ADDA / MTKAIF (PMIC codec interface) */
	struct pinctrl_state *adda_clk_mosi_on;
	struct pinctrl_state *adda_dat_mosi[2];		/* off, on */
	struct pinctrl_state *adda_dat_miso0[2];
	struct pinctrl_state *adda_dat_miso1[2];
	int mtkaif_protocol;
	/* set by the machine driver: calibrated (or known good) phases */
	int mtkaif_chosen_phase[MT6878_MTKAIF_MISO_NUM];
	int mtkaif_phase_cycle[MT6878_MTKAIF_MISO_NUM];
};

int mt6878_rate_transform(struct device *dev, unsigned int rate);
struct pinctrl_state *mt6878_afe_pin_state(struct mtk_base_afe *afe,
					   const char *name);
void mt6878_afe_select_pins(struct mtk_base_afe *afe,
			    struct pinctrl_state *state);

int mt6878_dai_etdm_register(struct mtk_base_afe *afe);
int mt6878_dai_adda_register(struct mtk_base_afe *afe);

#endif
