/* SPDX-License-Identifier: GPL-2.0 */
/*
 * mt6878-afe-clk.h  --  MediaTek MT6878 AFE clock control
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#ifndef _MT6878_AFE_CLK_H_
#define _MT6878_AFE_CLK_H_

enum {
	MT6878_CLK_TOP_MUX_AUDIOINTBUS,
	MT6878_CLK_TOP_MUX_AUD_1,
	MT6878_CLK_TOP_APLL1_CK,
	MT6878_CLK_TOP_MUX_AUD_2,
	MT6878_CLK_TOP_APLL2_CK,
	MT6878_CLK_TOP_MUX_AUD_ENG1,
	MT6878_CLK_TOP_APLL1_D4,
	MT6878_CLK_TOP_MUX_AUD_ENG2,
	MT6878_CLK_TOP_APLL2_D4,
	MT6878_CLK_TOP_MUX_AUDIO_H,
	MT6878_CLK_CLK26M,
	MT6878_CLK_PERI_AUDIO_SLV,
	MT6878_CLK_PERI_AUDIO_MST,
	MT6878_CLK_PERI_INTBUS,
	MT6878_CLK_NUM,
};

struct mtk_base_afe;

int mt6878_init_clock(struct mtk_base_afe *afe);
int mt6878_afe_enable_clock(struct mtk_base_afe *afe);
void mt6878_afe_disable_clock(struct mtk_base_afe *afe);
int mt6878_apll_enable(struct mtk_base_afe *afe, int apll);
void mt6878_apll_disable(struct mtk_base_afe *afe, int apll);
int mt6878_get_apll_by_rate(unsigned int rate);

#endif
