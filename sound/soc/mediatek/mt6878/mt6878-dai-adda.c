// SPDX-License-Identifier: GPL-2.0
/*
 * mt6878-dai-adda.c  --  MediaTek MT6878 ADDA back-end DAI
 *
 * Port of the ADDA (ch1/ch2) part of MediaTek's downstream
 * mt6878-dai-adda.c: the AFE's DL SRC/SDM (DAC side) and UL0 SRC (ADC
 * side), which talk to the MT6369 PMIC codec over MTKAIF 2.0.  The
 * interface pins are AUD_CLK_MOSI (26 MHz interface clock to the PMIC),
 * AUD_DAT_MOSI0 (DL ch1/ch2) and AUD_DAT_MISO0/1 (UL ch1/ch2), switched by
 * the optional pin states "aud-clk-mosi-on" and
 * "aud-dat-{mosi,miso0,miso1}-{off,on}".
 *
 * Left out: the second ADDA (ch3/ch4, ADDA6), AP DMIC, sidetone filter,
 * hires (> 48 kHz) rates and the DC compensation / predistortion hooks the
 * vendor codec driver calls into.
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#include <linux/delay.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "mt6878-afe-common.h"

enum {
	UL_IIR_SW = 0,
};

enum {
	AUDIO_SDM_LEVEL_NORMAL = 0x1d,
};

enum {
	AUDIO_SDM_2ND = 0,
};

enum {
	DELAY_DATA_MISO1 = 0,
	DELAY_DATA_MISO2,
};

enum {
	MTK_AFE_ADDA_DL_RATE_8K = 0,
	MTK_AFE_ADDA_DL_RATE_11K = 1,
	MTK_AFE_ADDA_DL_RATE_12K = 2,
	MTK_AFE_ADDA_DL_RATE_16K = 4,
	MTK_AFE_ADDA_DL_RATE_22K = 5,
	MTK_AFE_ADDA_DL_RATE_24K = 6,
	MTK_AFE_ADDA_DL_RATE_32K = 8,
	MTK_AFE_ADDA_DL_RATE_44K = 9,
	MTK_AFE_ADDA_DL_RATE_48K = 10,
};

enum {
	MTK_AFE_ADDA_UL_RATE_8K = 0,
	MTK_AFE_ADDA_UL_RATE_16K = 1,
	MTK_AFE_ADDA_UL_RATE_32K = 2,
	MTK_AFE_ADDA_UL_RATE_48K = 3,
};

/* "SA suggest apply -0.3db to audio/speech path" */
#define MTK_AFE_ADDA_DL_GAIN_NORMAL	0xf74f

/* DL output mode: UP_SAMPLING_RATE_X8 */
#define MTK_AFE_ADDA_DL_OUTPUT_X8	0x3

#define SDM_AUTO_RESET_THRESHOLD	0x190000

enum {
	SUPPLY_SEQ_ADDA_AFE_ON,
	SUPPLY_SEQ_ADDA_DL_ON,
	SUPPLY_SEQ_ADDA_AUD_PAD_TOP,
	SUPPLY_SEQ_ADDA_MTKAIF_CFG,
	SUPPLY_SEQ_ADDA_UL_ON,
};

enum {
	PIN_OFF,
	PIN_ON,
};

static int adda_dl_rate_transform(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return MTK_AFE_ADDA_DL_RATE_8K;
	case 11025:
		return MTK_AFE_ADDA_DL_RATE_11K;
	case 12000:
		return MTK_AFE_ADDA_DL_RATE_12K;
	case 16000:
		return MTK_AFE_ADDA_DL_RATE_16K;
	case 22050:
		return MTK_AFE_ADDA_DL_RATE_22K;
	case 24000:
		return MTK_AFE_ADDA_DL_RATE_24K;
	case 32000:
		return MTK_AFE_ADDA_DL_RATE_32K;
	case 44100:
		return MTK_AFE_ADDA_DL_RATE_44K;
	case 48000:
		return MTK_AFE_ADDA_DL_RATE_48K;
	default:
		return -EINVAL;
	}
}

static int adda_ul_rate_transform(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return MTK_AFE_ADDA_UL_RATE_8K;
	case 16000:
		return MTK_AFE_ADDA_UL_RATE_16K;
	case 32000:
		return MTK_AFE_ADDA_UL_RATE_32K;
	case 48000:
		return MTK_AFE_ADDA_UL_RATE_48K;
	default:
		return -EINVAL;
	}
}

static void mt6878_adda_dl_pins(struct mtk_base_afe *afe, bool on)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	if (on)
		mt6878_afe_select_pins(afe, afe_priv->adda_clk_mosi_on);
	mt6878_afe_select_pins(afe, afe_priv->adda_dat_mosi[on]);
}

static void mt6878_adda_ul_pins(struct mtk_base_afe *afe, bool on)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	if (on)
		mt6878_afe_select_pins(afe, afe_priv->adda_clk_mosi_on);
	mt6878_afe_select_pins(afe, afe_priv->adda_dat_miso0[on]);
	mt6878_afe_select_pins(afe, afe_priv->adda_dat_miso1[on]);
}

/* dai component */
static const struct snd_kcontrol_new mtk_adda_dl_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH1 Switch", AFE_CONN014_1,
				    I_DL0_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH1 Switch", AFE_CONN014_1,
				    I_DL1_CH1, 1, 0),
};

static const struct snd_kcontrol_new mtk_adda_dl_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH1 Switch", AFE_CONN015_1,
				    I_DL0_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL0_CH2 Switch", AFE_CONN015_1,
				    I_DL0_CH2, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH2 Switch", AFE_CONN015_1,
				    I_DL1_CH2, 1, 0),
};

/* O018/O019 feed the UL0 (VUL0) memif */
static const struct snd_kcontrol_new memif_ul0_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1 Switch", AFE_CONN018_0,
				    I_ADDA_UL_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2 Switch", AFE_CONN018_0,
				    I_ADDA_UL_CH2, 1, 0),
};

static const struct snd_kcontrol_new memif_ul0_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1 Switch", AFE_CONN019_0,
				    I_ADDA_UL_CH1, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2 Switch", AFE_CONN019_0,
				    I_ADDA_UL_CH2, 1, 0),
};

static int mtk_adda_ul_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol,
			     int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6878_adda_ul_pins(afe, true);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* should delayed 1/fs(smallest is 8k) = 125us before afe off */
		usleep_range(125, 150);
		mt6878_adda_ul_pins(afe, false);
		break;
	default:
		break;
	}

	return 0;
}

static int mtk_adda_dl_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol,
			     int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6878_adda_dl_pins(afe, true);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* should delayed 1/fs(smallest is 8k) = 125us before afe off */
		usleep_range(125, 150);
		mt6878_adda_dl_pins(afe, false);
		break;
	default:
		break;
	}

	return 0;
}

static int mtk_adda_pad_top_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol,
				  int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	if (event != SND_SOC_DAPM_PRE_PMU)
		return 0;

	/* RX FIFO (bit 0) is then switched on by the supply itself */
	if (afe_priv->mtkaif_protocol == MT6878_MTKAIF_PROTOCOL_2_CLK_P2)
		regmap_write(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xb8);
	else
		regmap_write(afe->regmap, AFE_AUD_PAD_TOP_CFG0, 0xb0);

	return 0;
}

static bool mtk_adda_mtkaif_calibrated(struct mt6878_afe_private *afe_priv)
{
	return afe_priv->mtkaif_chosen_phase[0] >= 0 &&
	       afe_priv->mtkaif_chosen_phase[1] >= 0;
}

static int mtk_adda_mtkaif_cfg_event(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kcontrol,
				     int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	const int *cycle = afe_priv->mtkaif_phase_cycle;
	unsigned int delay_data, delay_cycle;

	if (event != SND_SOC_DAPM_PRE_PMU)
		return 0;

	switch (afe_priv->mtkaif_protocol) {
	case MT6878_MTKAIF_PROTOCOL_2_CLK_P2:
		/* set protocol 2 */
		regmap_write(afe->regmap, AFE_MTKAIF0_CFG0, 0x00010000);
		regmap_write(afe->regmap, AFE_MTKAIF1_CFG0, 0x00010000);

		/* mtkaif_rxif_clkinv_adc inverse for calibration */
		regmap_update_bits(afe->regmap, AFE_MTKAIF0_CFG0,
				   BIT(RG_MTKAIF_RXIF_CLKINV_SFT),
				   BIT(RG_MTKAIF_RXIF_CLKINV_SFT));
		regmap_update_bits(afe->regmap, AFE_MTKAIF1_CFG0,
				   BIT(RG_MTKAIF_RXIF_CLKINV_SFT),
				   BIT(RG_MTKAIF_RXIF_CLKINV_SFT));

		if (!mtk_adda_mtkaif_calibrated(afe_priv)) {
			dev_warn(afe->dev, "MTKAIF not calibrated, MISO0/1 not phase aligned\n");
			break;
		}

		/* delay the earlier of miso0/miso1 to align ch1 and ch2 */
		if (cycle[0] >= cycle[1]) {
			delay_data = DELAY_DATA_MISO1;
			delay_cycle = cycle[0] - cycle[1];
		} else {
			delay_data = DELAY_DATA_MISO2;
			delay_cycle = cycle[1] - cycle[0];
		}

		regmap_update_bits(afe->regmap, AFE_MTKAIF0_RX_CFG2,
				   RG_MTKAIF_RXIF_DELAY_DATA_MASK_SFT,
				   delay_data << RG_MTKAIF_RXIF_DELAY_DATA_SFT);
		regmap_update_bits(afe->regmap, AFE_MTKAIF0_RX_CFG2,
				   RG_MTKAIF_RXIF_DELAY_CYCLE_MASK_SFT,
				   delay_cycle << RG_MTKAIF_RXIF_DELAY_CYCLE_SFT);
		break;
	case MT6878_MTKAIF_PROTOCOL_2:
		regmap_write(afe->regmap, AFE_MTKAIF0_CFG0, 0x00010000);
		regmap_write(afe->regmap, AFE_MTKAIF1_CFG0, 0x00010000);
		break;
	default:
		regmap_write(afe->regmap, AFE_MTKAIF0_CFG0, 0x0);
		regmap_write(afe->regmap, AFE_MTKAIF1_CFG0, 0x0);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget mtk_dai_adda_widgets[] = {
	/* inter-connections */
	SND_SOC_DAPM_MIXER("ADDA_DL_CH1", SND_SOC_NOPM, 0, 0,
			   mtk_adda_dl_ch1_mix,
			   ARRAY_SIZE(mtk_adda_dl_ch1_mix)),
	SND_SOC_DAPM_MIXER("ADDA_DL_CH2", SND_SOC_NOPM, 0, 0,
			   mtk_adda_dl_ch2_mix,
			   ARRAY_SIZE(mtk_adda_dl_ch2_mix)),
	SND_SOC_DAPM_MIXER("UL0_CH1", SND_SOC_NOPM, 0, 0,
			   memif_ul0_ch1_mix, ARRAY_SIZE(memif_ul0_ch1_mix)),
	SND_SOC_DAPM_MIXER("UL0_CH2", SND_SOC_NOPM, 0, 0,
			   memif_ul0_ch2_mix, ARRAY_SIZE(memif_ul0_ch2_mix)),

	SND_SOC_DAPM_SUPPLY_S("ADDA Enable", SUPPLY_SEQ_ADDA_AFE_ON,
			      AUDIO_ENGEN_CON0, AUDIO_F3P25M_EN_ON_SFT, 0,
			      NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("ADDA Playback Enable", SUPPLY_SEQ_ADDA_DL_ON,
			      AFE_ADDA_DL_SRC_CON0,
			      AFE_DL_SRC_ON_TMP_CTL_PRE_SFT, 0,
			      mtk_adda_dl_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY_S("ADDA Capture Enable", SUPPLY_SEQ_ADDA_UL_ON,
			      AFE_ADDA_UL0_SRC_CON0,
			      UL_SRC_ON_TMP_CTL_SFT, 0,
			      mtk_adda_ul_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY_S("AUD_PAD_TOP", SUPPLY_SEQ_ADDA_AUD_PAD_TOP,
			      AFE_AUD_PAD_TOP_CFG0,
			      RG_RX_FIFO_ON_SFT, 0,
			      mtk_adda_pad_top_event,
			      SND_SOC_DAPM_PRE_PMU),
	SND_SOC_DAPM_SUPPLY_S("ADDA_MTKAIF_CFG", SUPPLY_SEQ_ADDA_MTKAIF_CFG,
			      SND_SOC_NOPM, 0, 0,
			      mtk_adda_mtkaif_cfg_event,
			      SND_SOC_DAPM_PRE_PMU),
};

static const struct snd_soc_dapm_route mtk_dai_adda_routes[] = {
	/* playback */
	{"ADDA_DL_CH1", "DL0_CH1 Switch", "DL0"},
	{"ADDA_DL_CH2", "DL0_CH1 Switch", "DL0"},
	{"ADDA_DL_CH2", "DL0_CH2 Switch", "DL0"},

	{"ADDA_DL_CH1", "DL1_CH1 Switch", "DL1"},
	{"ADDA_DL_CH2", "DL1_CH2 Switch", "DL1"},

	{"ADDA Playback", NULL, "ADDA_DL_CH1"},
	{"ADDA Playback", NULL, "ADDA_DL_CH2"},

	{"ADDA Playback", NULL, "ADDA Enable"},
	{"ADDA Playback", NULL, "ADDA Playback Enable"},
	{"ADDA Playback", NULL, "AUD_PAD_TOP"},

	/* capture */
	{"UL0_CH1", "ADDA_UL_CH1 Switch", "ADDA Capture"},
	{"UL0_CH1", "ADDA_UL_CH2 Switch", "ADDA Capture"},
	{"UL0_CH2", "ADDA_UL_CH1 Switch", "ADDA Capture"},
	{"UL0_CH2", "ADDA_UL_CH2 Switch", "ADDA Capture"},

	{"UL0", NULL, "UL0_CH1"},
	{"UL0", NULL, "UL0_CH2"},

	{"ADDA Capture", NULL, "ADDA Enable"},
	{"ADDA Capture", NULL, "ADDA Capture Enable"},
	{"ADDA Capture", NULL, "AUD_PAD_TOP"},
	{"ADDA Capture", NULL, "ADDA_MTKAIF_CFG"},
};

/* dai ops */
static int mtk_dai_adda_hw_params_dl(struct mtk_base_afe *afe,
				     unsigned int rate)
{
	unsigned int dl_src_con0, dl_src_con1;
	int mode = adda_dl_rate_transform(rate);

	if (mode < 0) {
		dev_err(afe->dev, "ADDA DL: unsupported rate %u\n", rate);
		return mode;
	}

	/* set sampling rate, output mode UP_SAMPLING_RATE_X8 */
	dl_src_con0 = mode << AFE_DL_INPUT_MODE_CTL_SFT;
	dl_src_con0 |= MTK_AFE_ADDA_DL_OUTPUT_X8 << AFE_DL_OUTPUT_SEL_CTL_SFT;

	/* turn off mute function */
	dl_src_con0 |= BIT(AFE_DL_MUTE_CH2_OFF_CTL_PRE_SFT);
	dl_src_con0 |= BIT(AFE_DL_MUTE_CH1_OFF_CTL_PRE_SFT);

	/* set voice input data if input sample rate is 8k or 16k */
	if (rate == 8000 || rate == 16000)
		dl_src_con0 |= BIT(AFE_DL_VOICE_MODE_CTL_PRE_SFT);

	/* turn on down-link gain, -0.3 dB */
	dl_src_con0 |= BIT(AFE_DL_GAIN_ON_CTL_PRE_SFT);
	dl_src_con1 = MTK_AFE_ADDA_DL_GAIN_NORMAL << AFE_DL_GAIN1_CTL_PRE_SFT;
	dl_src_con1 |= MTK_AFE_ADDA_DL_GAIN_NORMAL << AFE_DL_GAIN2_CTL_PRE_SFT;

	/* clean predistortion */
	regmap_write(afe->regmap, AFE_ADDA_DL_PREDIS_CON0, 0);
	regmap_write(afe->regmap, AFE_ADDA_DL_PREDIS_CON1, 0);

	/* DL SRC on stays with the "ADDA Playback Enable" supply */
	regmap_update_bits(afe->regmap, AFE_ADDA_DL_SRC_CON0,
			   (u32)~BIT(AFE_DL_SRC_ON_TMP_CTL_PRE_SFT), dl_src_con0);
	regmap_write(afe->regmap, AFE_ADDA_DL_SRC_CON1, dl_src_con1);

	/* set sdm gain */
	regmap_update_bits(afe->regmap, AFE_ADDA_DL_SDM_DCCOMP_CON,
			   AFE_DL_ATTGAIN_CTL_MASK_SFT,
			   AUDIO_SDM_LEVEL_NORMAL << AFE_DL_ATTGAIN_CTL_SFT);

	/* 2nd sdm */
	regmap_update_bits(afe->regmap, AFE_ADDA_DL_SDM_DCCOMP_CON,
			   AFE_DL_USE_3RD_SDM_MASK_SFT,
			   AUDIO_SDM_2ND << AFE_DL_USE_3RD_SDM_SFT);

	/* sdm auto reset */
	regmap_write(afe->regmap, AFE_ADDA_DL_SDM_AUTO_RESET_CON,
		     SDM_AUTO_RESET_THRESHOLD);
	regmap_update_bits(afe->regmap, AFE_ADDA_DL_SDM_AUTO_RESET_CON,
			   BIT(AFE_DL_SDM_AUTO_RESET_TEST_ON_SFT),
			   BIT(AFE_DL_SDM_AUTO_RESET_TEST_ON_SFT));

	return 0;
}

static int mtk_dai_adda_hw_params_ul(struct mtk_base_afe *afe,
				     unsigned int rate)
{
	unsigned int ul_src_con0;
	int voice_mode = adda_ul_rate_transform(rate);

	if (voice_mode < 0) {
		dev_err(afe->dev, "ADDA UL: unsupported rate %u\n", rate);
		return voice_mode;
	}

	ul_src_con0 = (voice_mode << UL_VOICE_MODE_CH1_CH2_CTL_SFT) &
		      UL_VOICE_MODE_CH1_CH2_CTL_MASK_SFT;

	/* enable iir */
	ul_src_con0 |= (1 << UL_IIR_ON_TMP_CTL_SFT) & UL_IIR_ON_TMP_CTL_MASK_SFT;
	ul_src_con0 |= (UL_IIR_SW << UL_IIRMODE_CTL_SFT) &
		       UL_IIRMODE_CTL_MASK_SFT;

	/* 35Hz @ 48k */
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_02_01, 0x00000000);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_04_03, 0x00003fb8);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_06_05, 0x3fb80000);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_08_07, 0x3fb80000);
	regmap_write(afe->regmap, AFE_ADDA_UL0_IIR_COEF_10_09, 0x0000c048);

	/* UL SRC on stays with the "ADDA Capture Enable" supply */
	regmap_update_bits(afe->regmap, AFE_ADDA_UL0_SRC_CON0,
			   (u32)~BIT(UL_SRC_ON_TMP_CTL_SFT), ul_src_con0);

	/* mtkaif_rxif_data_mode = 0, amic */
	regmap_update_bits(afe->regmap, AFE_MTKAIF0_RX_CFG0,
			   BIT(RG_MTKAIF0_RXIF_DATA_MODE_SFT), 0);

	return 0;
}

static int mtk_dai_adda_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);

	dev_dbg(afe->dev, "%s(), stream %d, rate %u\n", __func__,
		substream->stream, rate);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return mtk_dai_adda_hw_params_dl(afe, rate);

	return mtk_dai_adda_hw_params_ul(afe, rate);
}

static const struct snd_soc_dai_ops mtk_dai_adda_ops = {
	.hw_params = mtk_dai_adda_hw_params,
};

/* dai driver */
#define MTK_ADDA_PLAYBACK_RATES (SNDRV_PCM_RATE_8000_48000)

#define MTK_ADDA_CAPTURE_RATES (SNDRV_PCM_RATE_8000 |\
				SNDRV_PCM_RATE_16000 |\
				SNDRV_PCM_RATE_32000 |\
				SNDRV_PCM_RATE_48000)

#define MTK_ADDA_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			  SNDRV_PCM_FMTBIT_S24_LE |\
			  SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtk_dai_adda_driver[] = {
	{
		.name = "ADDA",
		.id = MT6878_DAI_ADDA,
		.playback = {
			.stream_name = "ADDA Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_PLAYBACK_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.capture = {
			.stream_name = "ADDA Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_CAPTURE_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.ops = &mtk_dai_adda_ops,
	},
};

static void mt6878_adda_pinctrl_init(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;

	afe_priv->adda_clk_mosi_on =
		mt6878_afe_pin_state(afe, "aud-clk-mosi-on");
	afe_priv->adda_dat_mosi[PIN_OFF] =
		mt6878_afe_pin_state(afe, "aud-dat-mosi-off");
	afe_priv->adda_dat_mosi[PIN_ON] =
		mt6878_afe_pin_state(afe, "aud-dat-mosi-on");
	afe_priv->adda_dat_miso0[PIN_OFF] =
		mt6878_afe_pin_state(afe, "aud-dat-miso0-off");
	afe_priv->adda_dat_miso0[PIN_ON] =
		mt6878_afe_pin_state(afe, "aud-dat-miso0-on");
	afe_priv->adda_dat_miso1[PIN_OFF] =
		mt6878_afe_pin_state(afe, "aud-dat-miso1-off");
	afe_priv->adda_dat_miso1[PIN_ON] =
		mt6878_afe_pin_state(afe, "aud-dat-miso1-on");

	/* the data pins start out in their "off" (GPIO) state */
	mt6878_adda_dl_pins(afe, false);
	mt6878_adda_ul_pins(afe, false);
}

int mt6878_dai_adda_register(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct mtk_base_afe_dai *dai;
	int i;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mtk_dai_adda_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_adda_driver);
	dai->dapm_widgets = mtk_dai_adda_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_adda_widgets);
	dai->dapm_routes = mtk_dai_adda_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_adda_routes);

	/* the machine driver sets the protocol and the MISO phases */
	for (i = 0; i < MT6878_MTKAIF_MISO_NUM; i++) {
		afe_priv->mtkaif_chosen_phase[i] = -1;
		afe_priv->mtkaif_phase_cycle[i] = 0;
	}

	mt6878_adda_pinctrl_init(afe);

	return 0;
}
