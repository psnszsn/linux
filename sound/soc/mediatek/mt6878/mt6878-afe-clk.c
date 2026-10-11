// SPDX-License-Identifier: GPL-2.0
/*
 * mt6878-afe-clk.c  --  MediaTek MT6878 AFE clock control
 *
 * The AFE bus clocks, the APLL1/APLL2 muxes and the AFE APLL tuners.  The
 * AFE module clock gates are bits in its own AUDIO_TOP_CON registers.
 * I2S MCLK outputs are not handled.
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#include "mt6878-afe-clk.h"
#include "mt6878-afe-common.h"

/* apmixedsys APLL tuner targets */
#define APMIXED_APLL1_TUNER_CON0	0x0040
#define APMIXED_APLL2_TUNER_CON0	0x0044
#define APMIXED_APLL1_TUNER_VAL		0x6f28bd4d
#define APMIXED_APLL2_TUNER_VAL		0x78fd5265

static const char *const aud_clks[MT6878_CLK_NUM] = {
	[MT6878_CLK_TOP_MUX_AUDIOINTBUS] = "top_mux_audio_int",
	[MT6878_CLK_TOP_MUX_AUD_1] = "top_mux_aud_1",
	[MT6878_CLK_TOP_APLL1_CK] = "top_apll1_ck",
	[MT6878_CLK_TOP_MUX_AUD_2] = "top_mux_aud_2",
	[MT6878_CLK_TOP_APLL2_CK] = "top_apll2_ck",
	[MT6878_CLK_TOP_MUX_AUD_ENG1] = "top_mux_aud_eng1",
	[MT6878_CLK_TOP_APLL1_D4] = "top_apll1_d4",
	[MT6878_CLK_TOP_MUX_AUD_ENG2] = "top_mux_aud_eng2",
	[MT6878_CLK_TOP_APLL2_D4] = "top_apll2_d4",
	[MT6878_CLK_TOP_MUX_AUDIO_H] = "top_mux_audio_h",
	[MT6878_CLK_CLK26M] = "top_clk26m_clk",
	[MT6878_CLK_PERI_AUDIO_SLV] = "aud_slv_ck_peri",
	[MT6878_CLK_PERI_AUDIO_MST] = "aud_mst_ck_peri",
	[MT6878_CLK_PERI_INTBUS] = "aud_intbus_ck_peri",
};

struct mt6878_apll_clks {
	int mux;	/* top_mux_aud_N */
	int apll;	/* top_apllN_ck */
	int eng_mux;	/* top_mux_aud_engN */
	int eng_src;	/* top_apllN_d4 */
	unsigned int cg_sft;	/* AUDIO_TOP_CON4 APLL gate */
	unsigned int tuner_sft;	/* AUDIO_TOP_CON4 tuner gate */
	unsigned int tuner_cfg_reg;
	unsigned int tuner_cfg_val;
	unsigned int engen_sft;
};

static const struct mt6878_apll_clks apll_clks[MT6878_APLL_NUM] = {
	[MT6878_APLL1] = {
		.mux = MT6878_CLK_TOP_MUX_AUD_1,
		.apll = MT6878_CLK_TOP_APLL1_CK,
		.eng_mux = MT6878_CLK_TOP_MUX_AUD_ENG1,
		.eng_src = MT6878_CLK_TOP_APLL1_D4,
		.cg_sft = CG_APLL1_CK_SFT,
		.tuner_sft = PDN_APLL_TUNER1_SFT,
		.tuner_cfg_reg = AFE_APLL1_TUNER_CFG,
		.tuner_cfg_val = AFE_APLL1_TUNER_CFG_VAL,
		.engen_sft = AUDIO_APLL1_EN_ON_SFT,
	},
	[MT6878_APLL2] = {
		.mux = MT6878_CLK_TOP_MUX_AUD_2,
		.apll = MT6878_CLK_TOP_APLL2_CK,
		.eng_mux = MT6878_CLK_TOP_MUX_AUD_ENG2,
		.eng_src = MT6878_CLK_TOP_APLL2_D4,
		.cg_sft = CG_APLL2_CK_SFT,
		.tuner_sft = PDN_APLL_TUNER2_SFT,
		.tuner_cfg_reg = AFE_APLL2_TUNER_CFG,
		.tuner_cfg_val = AFE_APLL2_TUNER_CFG_VAL,
		.engen_sft = AUDIO_APLL2_EN_ON_SFT,
	},
};

static int mt6878_clk_enable_parent(struct mtk_base_afe *afe, int id,
				    int parent)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_prepare_enable(afe_priv->clk[id]);
	if (ret) {
		dev_err(afe->dev, "enable %s failed: %d\n", aud_clks[id], ret);
		return ret;
	}

	ret = clk_set_parent(afe_priv->clk[id], afe_priv->clk[parent]);
	if (ret) {
		dev_err(afe->dev, "set %s parent to %s failed: %d\n",
			aud_clks[id], aud_clks[parent], ret);
		clk_disable_unprepare(afe_priv->clk[id]);
		return ret;
	}

	return 0;
}

/* move a mux back to 26M and drop our reference */
static void mt6878_clk_disable_to_26m(struct mtk_base_afe *afe, int id)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_set_parent(afe_priv->clk[id], afe_priv->clk[MT6878_CLK_CLK26M]);
	if (ret)
		dev_warn(afe->dev, "set %s parent to 26M failed: %d\n",
			 aud_clks[id], ret);
	clk_disable_unprepare(afe_priv->clk[id]);
}

int mt6878_get_apll_by_rate(unsigned int rate)
{
	return (rate % 8000) ? MT6878_APLL1 : MT6878_APLL2;
}

int mt6878_apll_enable(struct mtk_base_afe *afe, int apll)
{
	const struct mt6878_apll_clks *c = &apll_clks[apll];
	int ret;

	ret = mt6878_clk_enable_parent(afe, c->mux, c->apll);
	if (ret)
		return ret;

	/* APLL / 4: 45.1584 MHz or 49.152 MHz engine clock */
	ret = mt6878_clk_enable_parent(afe, c->eng_mux, c->eng_src);
	if (ret)
		goto err_eng;

	ret = mt6878_clk_enable_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_H, c->apll);
	if (ret)
		goto err_audio_h;

	regmap_update_bits(afe->regmap, AUDIO_TOP_CON4, BIT(c->cg_sft), 0);
	regmap_update_bits(afe->regmap, AUDIO_TOP_CON4, BIT(c->tuner_sft), 0);

	/* the tuner steers the APLL towards the target set in apmixedsys */
	regmap_update_bits(afe->regmap, c->tuner_cfg_reg,
			   AFE_APLL_TUNER_CFG_MASK, c->tuner_cfg_val);
	regmap_update_bits(afe->regmap, c->tuner_cfg_reg,
			   BIT(FREQ_TUNER_EN_SFT), BIT(FREQ_TUNER_EN_SFT));

	regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
			   BIT(c->engen_sft), BIT(c->engen_sft));

	return 0;

err_audio_h:
	mt6878_clk_disable_to_26m(afe, c->eng_mux);
err_eng:
	mt6878_clk_disable_to_26m(afe, c->mux);
	return ret;
}

void mt6878_apll_disable(struct mtk_base_afe *afe, int apll)
{
	const struct mt6878_apll_clks *c = &apll_clks[apll];

	regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0, BIT(c->engen_sft), 0);
	regmap_update_bits(afe->regmap, c->tuner_cfg_reg,
			   BIT(FREQ_TUNER_EN_SFT), 0);

	regmap_update_bits(afe->regmap, AUDIO_TOP_CON4, BIT(c->tuner_sft),
			   BIT(c->tuner_sft));
	regmap_update_bits(afe->regmap, AUDIO_TOP_CON4, BIT(c->cg_sft),
			   BIT(c->cg_sft));

	mt6878_clk_disable_to_26m(afe, c->eng_mux);
	mt6878_clk_disable_to_26m(afe, c->mux);
	mt6878_clk_disable_to_26m(afe, MT6878_CLK_TOP_MUX_AUDIO_H);
}

static const int peri_clks[] = {
	MT6878_CLK_PERI_INTBUS,
	MT6878_CLK_PERI_AUDIO_SLV,
	MT6878_CLK_PERI_AUDIO_MST,
};

/* bus and main clocks needed for any AFE register access */
int mt6878_afe_enable_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	void __iomem *top_con4 = afe->base_addr + AUDIO_TOP_CON4;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(peri_clks); i++) {
		ret = clk_prepare_enable(afe_priv->clk[peri_clks[i]]);
		if (ret) {
			dev_err(afe->dev, "enable %s failed: %d\n",
				aud_clks[peri_clks[i]], ret);
			goto err_peri;
		}
	}

	ret = mt6878_clk_enable_parent(afe, MT6878_CLK_TOP_MUX_AUDIOINTBUS,
				       MT6878_CLK_CLK26M);
	if (ret)
		goto err_peri;

	ret = mt6878_clk_enable_parent(afe, MT6878_CLK_TOP_MUX_AUDIO_H,
				       MT6878_CLK_CLK26M);
	if (ret)
		goto err_intbus;

	/*
	 * Open the AFE hopping and 26 MHz clock gates.  AUDIO_TOP_CON4 is not
	 * cached and this also runs before the regmap exists.
	 */
	writel(readl(top_con4) & ~(BIT(CG_AUDIO_HOPPING_CK_SFT) |
				   BIT(CG_AUDIO_F26M_CK_SFT)), top_con4);

	return 0;

err_intbus:
	mt6878_clk_disable_to_26m(afe, MT6878_CLK_TOP_MUX_AUDIOINTBUS);
err_peri:
	while (--i >= 0)
		clk_disable_unprepare(afe_priv->clk[peri_clks[i]]);
	return ret;
}

void mt6878_afe_disable_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int i;

	mt6878_clk_disable_to_26m(afe, MT6878_CLK_TOP_MUX_AUDIO_H);
	mt6878_clk_disable_to_26m(afe, MT6878_CLK_TOP_MUX_AUDIOINTBUS);

	for (i = ARRAY_SIZE(peri_clks) - 1; i >= 0; i--)
		clk_disable_unprepare(afe_priv->clk[peri_clks[i]]);
}

int mt6878_init_clock(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct device *dev = afe->dev;
	struct regmap *apmixed;
	int i;

	afe_priv->clk = devm_kcalloc(dev, MT6878_CLK_NUM,
				     sizeof(*afe_priv->clk), GFP_KERNEL);
	if (!afe_priv->clk)
		return -ENOMEM;

	for (i = 0; i < MT6878_CLK_NUM; i++) {
		afe_priv->clk[i] = devm_clk_get(dev, aud_clks[i]);
		if (IS_ERR(afe_priv->clk[i]))
			return dev_err_probe(dev, PTR_ERR(afe_priv->clk[i]),
					     "failed to get clock %s\n",
					     aud_clks[i]);
	}

	apmixed = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "mediatek,apmixedsys");
	if (IS_ERR(apmixed))
		return dev_err_probe(dev, PTR_ERR(apmixed),
				     "failed to get apmixedsys\n");

	regmap_write(apmixed, APMIXED_APLL1_TUNER_CON0, APMIXED_APLL1_TUNER_VAL);
	regmap_write(apmixed, APMIXED_APLL2_TUNER_CON0, APMIXED_APLL2_TUNER_VAL);

	return 0;
}
