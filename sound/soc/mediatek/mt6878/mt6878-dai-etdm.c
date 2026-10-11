// SPDX-License-Identifier: GPL-2.0
/*
 * mt6878-dai-etdm.c  --  MediaTek MT6878 ETDM (I2S) OUT4 back-end DAI
 *
 * Port of the I2SOUT4 part of MediaTek's downstream mt6878-dai-i2s.c.
 *
 * I2SOUT4 is "shared" with I2SIN4: its bit and frame clocks leave the SoC on
 * the I2SIN4_BCK and I2SIN4_LRCK pads (outputs in master mode) and only the
 * data leaves on the I2SOUT4_DATA0 pad, so ETDM IN4 is programmed and enabled
 * together with ETDM OUT4.
 *
 * The pins are switched by the optional pin states "aud-gpio-i2sin4-{on,off}"
 * and "aud-gpio-i2sout4-{on,off}".
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#include <linux/bitops.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "mt6878-afe-clk.h"
#include "mt6878-afe-common.h"

/*
 * Two channels in each direction, ETDM IN4 synchronous to ETDM OUT4 (it runs
 * on the OUT4 clocks), single IP mode.
 */
#define MT6878_ETDM_OUT4_CH_NUM		2
#define MT6878_ETDM_IN4_CH_NUM		2
#define MT6878_ETDM_IN4_SYNC		1
#define MT6878_ETDM_IN4_IP_MODE		0

enum {
	ETDM_CLK_SOURCE_H26M = 0,
	ETDM_CLK_SOURCE_APLL = 1,
};

enum {
	ETDM_RELATCH_SEL_H26M = 0,
	ETDM_RELATCH_SEL_APLL = 1,
};

enum {
	ETDM_FMT_I2S = 0,
};

enum {
	ETDM_WLEN_16_BIT = 0xf,
	ETDM_WLEN_32_BIT = 0x1f,
};

/* ETDM_4_7_COWORK_CON0 slave selectors */
enum {
	ETDM_SLAVE_SEL_ETDMIN4_MASTER = 0,
	ETDM_SLAVE_SEL_ETDMOUT4_MASTER = 8,
};

enum {
	I2S4_PIN_IN,
	I2S4_PIN_OUT,
};

static int get_etdm_fs_timing(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return 0;
	case 12000:
		return 1;
	case 16000:
		return 2;
	case 24000:
		return 3;
	case 32000:
		return 4;
	case 48000:
		return 5;
	case 96000:
		return 7;
	case 192000:
		return 9;
	case 384000:
		return 11;
	case 11025:
		return 16;
	case 22050:
		return 17;
	case 44100:
		return 18;
	case 88200:
		return 19;
	case 176400:
		return 20;
	case 352800:
		return 21;
	default:
		return -EINVAL;
	}
}

/* "reg_word_length should be >= reg_bit_length": always 32-bit slots */
static unsigned int get_etdm_wlen(snd_pcm_format_t format)
{
	return snd_pcm_format_physical_width(format) < 16 ?
	       ETDM_WLEN_16_BIT : ETDM_WLEN_32_BIT;
}

static unsigned int get_etdm_lrck_width(snd_pcm_format_t format)
{
	return snd_pcm_format_physical_width(format) - 1;
}

static void mt6878_i2s4_pins(struct mtk_base_afe *afe, bool on)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct pinctrl_state **states = on ? afe_priv->i2s4_on :
					      afe_priv->i2s4_off;
	int i;

	for (i = 0; i < ARRAY_SIZE(afe_priv->i2s4_on); i++)
		mt6878_afe_select_pins(afe, states[i]);
}

/* dai component */
static const struct snd_kcontrol_new mtk_i2sout4_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH1 Switch", AFE_CONN116_1,
				    I_DL0_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH1 Switch", AFE_CONN116_1,
				    I_DL1_CH1, 1, 0),
};

static const struct snd_kcontrol_new mtk_i2sout4_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH2 Switch", AFE_CONN117_1,
				    I_DL0_CH2, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH2 Switch", AFE_CONN117_1,
				    I_DL1_CH2, 1, 0),
};

static const struct snd_soc_dapm_widget mtk_dai_etdm_widgets[] = {
	/* inter-connections: O116/O117 feed ETDM OUT4 CH1/CH2 */
	SND_SOC_DAPM_MIXER("I2SOUT4_CH1", SND_SOC_NOPM, 0, 0,
			   mtk_i2sout4_ch1_mix,
			   ARRAY_SIZE(mtk_i2sout4_ch1_mix)),
	SND_SOC_DAPM_MIXER("I2SOUT4_CH2", SND_SOC_NOPM, 0, 0,
			   mtk_i2sout4_ch2_mix,
			   ARRAY_SIZE(mtk_i2sout4_ch2_mix)),

	/* allow the BE to run without a codec widget behind it */
	SND_SOC_DAPM_OUTPUT("ETDM_OUTPUT"),
};

static const struct snd_soc_dapm_route mtk_dai_etdm_routes[] = {
	{"I2SOUT4_CH1", "DL0_CH1 Switch", "DL0"},
	{"I2SOUT4_CH2", "DL0_CH2 Switch", "DL0"},
	{"I2SOUT4_CH1", "DL1_CH1 Switch", "DL1"},
	{"I2SOUT4_CH2", "DL1_CH2 Switch", "DL1"},

	{"I2SOUT4", NULL, "I2SOUT4_CH1"},
	{"I2SOUT4", NULL, "I2SOUT4_CH2"},

	{"ETDM_OUTPUT", NULL, "I2SOUT4"},
};

/* dai ops */
static void mt6878_etdm_out4_config(struct mtk_base_afe *afe,
				    unsigned int fs_timing,
				    unsigned int conn_rate,
				    snd_pcm_format_t format)
{
	struct regmap *regmap = afe->regmap;

	regmap_update_bits(regmap, ETDM_OUT4_CON1,
			   OUT_REG_INITIAL_COUNT_MASK_SFT,
			   0x5 << OUT_REG_INITIAL_COUNT_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON1,
			   OUT_REG_INITIAL_POINT_MASK_SFT,
			   0x6 << OUT_REG_INITIAL_POINT_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON1,
			   BIT(OUT_REG_LRCK_RESET_SFT),
			   BIT(OUT_REG_LRCK_RESET_SFT));
	regmap_update_bits(regmap, ETDM_OUT4_CON4,
			   OUT_REG_FS_TIMING_SEL_MASK_SFT,
			   fs_timing << OUT_REG_FS_TIMING_SEL_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON4,
			   OUT_REG_CLOCK_SOURCE_SEL_MASK_SFT,
			   ETDM_CLK_SOURCE_APLL << OUT_REG_CLOCK_SOURCE_SEL_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON4,
			   OUT_REG_RELATCH_EN_SEL_MASK_SFT,
			   conn_rate << OUT_REG_RELATCH_EN_SEL_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON0,
			   OUT_REG_FMT_MASK_SFT,
			   ETDM_FMT_I2S << OUT_REG_FMT_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON0,
			   OUT_REG_RELATCH_DOMAIN_SEL_MASK_SFT,
			   ETDM_RELATCH_SEL_APLL << OUT_REG_RELATCH_DOMAIN_SEL_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON0,
			   OUT_REG_BIT_LENGTH_MASK_SFT,
			   get_etdm_lrck_width(format) << OUT_REG_BIT_LENGTH_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON0,
			   OUT_REG_WORD_LENGTH_MASK_SFT,
			   get_etdm_wlen(format) << OUT_REG_WORD_LENGTH_SFT);
	regmap_update_bits(regmap, ETDM_OUT4_CON0,
			   OUT_REG_CH_NUM_MASK_SFT,
			   (MT6878_ETDM_OUT4_CH_NUM - 1) << OUT_REG_CH_NUM_SFT);
	/* downstream relies on the reset value (master); make it explicit */
	regmap_update_bits(regmap, ETDM_OUT4_CON0,
			   BIT(OUT_REG_SLAVE_MODE_SFT), 0);

	regmap_update_bits(regmap, ETDM_4_7_COWORK_CON0,
			   ETDM_OUT4_SLAVE_SEL_MASK_SFT,
			   ETDM_SLAVE_SEL_ETDMIN4_MASTER << ETDM_OUT4_SLAVE_SEL_SFT);
}

static void mt6878_etdm_in4_config(struct mtk_base_afe *afe,
				   unsigned int fs_timing,
				   unsigned int conn_rate,
				   snd_pcm_format_t format)
{
	struct regmap *regmap = afe->regmap;

	regmap_update_bits(regmap, ETDM_IN4_CON1,
			   REG_INITIAL_COUNT_MASK_SFT,
			   0x5 << REG_INITIAL_COUNT_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON1,
			   REG_INITIAL_POINT_MASK_SFT,
			   0x4 << REG_INITIAL_POINT_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON1,
			   BIT(REG_LRCK_RESET_SFT), BIT(REG_LRCK_RESET_SFT));
	regmap_update_bits(regmap, ETDM_IN4_CON2,
			   REG_CLOCK_SOURCE_SEL_MASK_SFT,
			   ETDM_CLK_SOURCE_APLL << REG_CLOCK_SOURCE_SEL_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON2,
			   BIT(REG_CK_EN_SEL_AUTO_SFT), BIT(REG_CK_EN_SEL_AUTO_SFT));
	regmap_update_bits(regmap, ETDM_IN4_CON3,
			   REG_FS_TIMING_SEL_MASK_SFT,
			   fs_timing << REG_FS_TIMING_SEL_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON4,
			   REG_RELATCH_1X_EN_SEL_MASK_SFT,
			   conn_rate << REG_RELATCH_1X_EN_SEL_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON8,
			   BIT(REG_ETDM_USE_AFIFO_SFT), 0);
	regmap_update_bits(regmap, ETDM_IN4_CON8,
			   REG_AFIFO_MODE_MASK_SFT, 0);
	regmap_update_bits(regmap, ETDM_IN4_CON9,
			   REG_ALMOST_END_CH_COUNT_MASK_SFT, 0);
	regmap_update_bits(regmap, ETDM_IN4_CON9,
			   REG_ALMOST_END_BIT_COUNT_MASK_SFT, 0);
	regmap_update_bits(regmap, ETDM_IN4_CON9,
			   REG_OUT2LATCH_TIME_MASK_SFT,
			   0x6 << REG_OUT2LATCH_TIME_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON0,
			   REG_FMT_MASK_SFT, ETDM_FMT_I2S << REG_FMT_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON0,
			   REG_RELATCH_1X_EN_DOMAIN_SEL_MASK_SFT,
			   ETDM_RELATCH_SEL_APLL << REG_RELATCH_1X_EN_DOMAIN_SEL_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON0,
			   REG_BIT_LENGTH_MASK_SFT,
			   get_etdm_lrck_width(format) << REG_BIT_LENGTH_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON0,
			   REG_WORD_LENGTH_MASK_SFT,
			   get_etdm_wlen(format) << REG_WORD_LENGTH_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON0,
			   REG_CH_NUM_MASK_SFT,
			   (MT6878_ETDM_IN4_CH_NUM - 1) << REG_CH_NUM_SFT);
	regmap_update_bits(regmap, ETDM_IN4_CON0, BIT(REG_SYNC_MODE_SFT),
			   MT6878_ETDM_IN4_SYNC << REG_SYNC_MODE_SFT);
	/* downstream relies on the reset value (master); make it explicit */
	regmap_update_bits(regmap, ETDM_IN4_CON0,
			   BIT(REG_SLAVE_MODE_SFT), 0);
	regmap_update_bits(regmap, ETDM_IN4_CON2, BIT(REG_MULTI_IP_MODE_SFT),
			   (u32)MT6878_ETDM_IN4_IP_MODE << REG_MULTI_IP_MODE_SFT);

	regmap_update_bits(regmap, ETDM_4_7_COWORK_CON0,
			   ETDM_IN4_SLAVE_SEL_MASK_SFT,
			   ETDM_SLAVE_SEL_ETDMOUT4_MASTER << ETDM_IN4_SLAVE_SEL_SFT);
}

static void mt6878_etdm_out4_release_apll(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	if (afe_priv->etdm_out4_apll < 0)
		return;

	mt6878_apll_disable(afe, afe_priv->etdm_out4_apll);
	afe_priv->etdm_out4_apll = -1;
}

static int mtk_dai_etdm_startup(struct snd_pcm_substream *substream,
				struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	mt6878_i2s4_pins(afe, true);
	return 0;
}

static void mtk_dai_etdm_shutdown(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	mt6878_etdm_out4_release_apll(afe);
	mt6878_i2s4_pins(afe, false);
}

static int mtk_dai_etdm_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	unsigned int rate = params_rate(params);
	snd_pcm_format_t format = params_format(params);
	int fs_timing, conn_rate, apll, ret;

	dev_dbg(afe->dev, "%s(), rate %u, ch %u, fmt %d\n", __func__,
		rate, params_channels(params), format);

	fs_timing = get_etdm_fs_timing(rate);
	conn_rate = mt6878_rate_transform(afe->dev, rate);
	if (fs_timing < 0 || conn_rate < 0) {
		dev_err(afe->dev, "unsupported rate %u\n", rate);
		return -EINVAL;
	}

	apll = mt6878_get_apll_by_rate(rate);
	if (afe_priv->etdm_out4_apll != apll) {
		mt6878_etdm_out4_release_apll(afe);
		ret = mt6878_apll_enable(afe, apll);
		if (ret)
			return ret;
		afe_priv->etdm_out4_apll = apll;
	}

	/* downstream programs the "shared" ETDM IN4 right after OUT4 */
	mt6878_etdm_out4_config(afe, fs_timing, conn_rate, format);
	mt6878_etdm_in4_config(afe, fs_timing, conn_rate, format);

	return 0;
}

static int mtk_dai_etdm_hw_free(struct snd_pcm_substream *substream,
				struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	if (afe_priv->etdm_out4_on) {
		regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
				   BIT(OUT_REG_ETDM_OUT_EN_SFT), 0);
		regmap_update_bits(afe->regmap, ETDM_IN4_CON0,
				   BIT(REG_ETDM_IN_EN_SFT), 0);
		afe_priv->etdm_out4_on = false;
	}

	mt6878_etdm_out4_release_apll(afe);

	return 0;
}

/*
 * Downstream turns ETDM IN4 and OUT4 on from DAPM supply widgets, i.e. at
 * stream prepare time, before the memif is started, so the bit/frame clocks
 * are running before the codec is unmuted.
 */
static int mtk_dai_etdm_prepare(struct snd_pcm_substream *substream,
				struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	regmap_update_bits(afe->regmap, ETDM_IN4_CON0,
			   BIT(REG_ETDM_IN_EN_SFT), BIT(REG_ETDM_IN_EN_SFT));
	regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
			   BIT(OUT_REG_ETDM_OUT_EN_SFT),
			   BIT(OUT_REG_ETDM_OUT_EN_SFT));
	afe_priv->etdm_out4_on = true;

	return 0;
}

static int mtk_dai_etdm_trigger(struct snd_pcm_substream *substream, int cmd,
				struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
				   BIT(OUT_REG_ETDM_OUT_EN_SFT),
				   BIT(OUT_REG_ETDM_OUT_EN_SFT));
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
				   BIT(OUT_REG_ETDM_OUT_EN_SFT), 0);
		return 0;
	default:
		return -EINVAL;
	}
}

static int mtk_dai_etdm_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		goto err;

	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		goto err;

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case 0:
	case SND_SOC_DAIFMT_BP_FP:
		break;
	default:
		goto err;
	}

	return 0;
err:
	dev_err(afe->dev, "only I2S, normal polarity, SoC clock provider is supported (fmt 0x%x)\n",
		fmt);
	return -EINVAL;
}

static const struct snd_soc_dai_ops mtk_dai_etdm_ops = {
	.startup = mtk_dai_etdm_startup,
	.shutdown = mtk_dai_etdm_shutdown,
	.hw_params = mtk_dai_etdm_hw_params,
	.hw_free = mtk_dai_etdm_hw_free,
	.prepare = mtk_dai_etdm_prepare,
	.trigger = mtk_dai_etdm_trigger,
	.set_fmt = mtk_dai_etdm_set_fmt,
};

#define MTK_ETDM_RATES (SNDRV_PCM_RATE_8000_192000)
#define MTK_ETDM_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			  SNDRV_PCM_FMTBIT_S24_LE |\
			  SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtk_dai_etdm_driver[] = {
	{
		.name = "I2SOUT4",
		.id = MT6878_DAI_I2S_OUT4,
		.playback = {
			.stream_name = "I2SOUT4",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ETDM_RATES,
			.formats = MTK_ETDM_FORMATS,
		},
		.ops = &mtk_dai_etdm_ops,
	},
};

static void mt6878_i2s4_pinctrl_init(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	afe_priv->i2s4_on[I2S4_PIN_IN] =
		mt6878_afe_pin_state(afe, "aud-gpio-i2sin4-on");
	afe_priv->i2s4_on[I2S4_PIN_OUT] =
		mt6878_afe_pin_state(afe, "aud-gpio-i2sout4-on");
	afe_priv->i2s4_off[I2S4_PIN_IN] =
		mt6878_afe_pin_state(afe, "aud-gpio-i2sin4-off");
	afe_priv->i2s4_off[I2S4_PIN_OUT] =
		mt6878_afe_pin_state(afe, "aud-gpio-i2sout4-off");
}

int mt6878_dai_etdm_register(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mtk_dai_etdm_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_etdm_driver);
	dai->dapm_widgets = mtk_dai_etdm_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_etdm_widgets);
	dai->dapm_routes = mtk_dai_etdm_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_etdm_routes);

	afe_priv->etdm_out4_apll = -1;
	mt6878_i2s4_pinctrl_init(afe);

	return 0;
}
