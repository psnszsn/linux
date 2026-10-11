// SPDX-License-Identifier: GPL-2.0
/*
 * MT6878 machine driver:
 *   AFE DL memifs (front ends) -> ETDM/I2S OUT4 (back end) -> speaker amp
 *   AFE DL memifs / UL0 memif  <-> ADDA (back end, MTKAIF) <-> MT6369 codec
 *
 * The back end CPU DAIs are real AFE DAIs (they carry the ETDM/ADDA
 * configuration) in the same component as the front ends.
 *
 * The ADDA back end and the capture front end are only added when the
 * device tree points at the PMIC codec ("mediatek,audio-codec" phandle).
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../../codecs/mt6369.h"
#include "../common/mtk-afe-platform-driver.h"
#include "mt6878-afe-common.h"

/*
 * MTKAIF calibration result of the stock Android kernel ("phase 3, 3",
 * "cycle 3, 3").  The boot time calibration needs the topckgen
 * CKSYS_AUD_TOP test registers and is not done; use the known good values.
 */
#define MT6878_MTKAIF_PHASE		3
#define MT6878_MTKAIF_PHASE_CYCLE	3

/* ETDM OUT4 always runs with two 32-bit slots */
static int mt6878_i2s4_fixup(struct snd_soc_pcm_runtime *rtd,
			     struct snd_pcm_hw_params *params)
{
	struct snd_interval *channels = hw_param_interval(params,
						SNDRV_PCM_HW_PARAM_CHANNELS);

	channels->min = 2;
	channels->max = 2;
	/* params_set_format() only adds a bit: clear the mask first */
	snd_mask_reset_range(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
			     0, (__force unsigned int)SNDRV_PCM_FORMAT_LAST);
	params_set_format(params, SNDRV_PCM_FORMAT_S32_LE);

	return 0;
}

SND_SOC_DAILINK_DEFS(dl0,
	DAILINK_COMP_ARRAY(COMP_CPU("DL0")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(dl1,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* codec filled in at probe (the speaker amplifier, or the dummy codec) */
SND_SOC_DAILINK_DEFS(i2sout4,
	DAILINK_COMP_ARRAY(COMP_CPU("I2SOUT4")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(ul0,
	DAILINK_COMP_ARRAY(COMP_CPU("UL0")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* codec of_node filled in at probe */
SND_SOC_DAILINK_DEFS(adda,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "mt6369-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static int mt6878_adda_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *afe_cmpnt =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct snd_soc_component *codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	struct mt6878_afe_private *afe_priv;
	struct mtk_base_afe *afe;
	int i;

	if (!afe_cmpnt)
		return -EINVAL;

	afe = snd_soc_component_get_drvdata(afe_cmpnt);
	afe_priv = afe->platform_priv;

	/* MTKAIF 2.0, clock phase 2, on both ends */
	afe_priv->mtkaif_protocol = MT6878_MTKAIF_PROTOCOL_2_CLK_P2;
	for (i = 0; i < 2; i++) {
		afe_priv->mtkaif_chosen_phase[i] = MT6878_MTKAIF_PHASE;
		afe_priv->mtkaif_phase_cycle[i] = MT6878_MTKAIF_PHASE_CYCLE;
	}

	if (IS_ENABLED(CONFIG_SND_SOC_MT6369)) {
		mt6369_set_mtkaif_protocol(codec,
					   MT6369_MTKAIF_PROTOCOL_2_CLK_P2);
		/* MISO0, MISO1; MISO2 (ADDA6) is unused */
		mt6369_set_mtkaif_calibration_phase(codec, MT6878_MTKAIF_PHASE,
						    MT6878_MTKAIF_PHASE, 0);
	}

	return 0;
}

/*
 * The link order fixes the PCM device numbers that userspace (UCM) uses:
 * Playback_1 is device 0 and Capture_1 device 3.
 */
enum {
	MT6878_LINK_CAPTURE_1 = 3,
	MT6878_LINK_ADDA,
	MT6878_LINK_NUM,
};

static struct snd_soc_dai_link mt6878_dai_links[MT6878_LINK_NUM] = {
	/* front ends */
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(dl0),
	},
	{
		.name = "Playback_2",
		.stream_name = "Playback_2",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(dl1),
	},
	/* back end */
	{
		.name = "I2SOUT4",
		.no_pcm = 1,
		.playback_only = 1,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.be_hw_params_fixup = mt6878_i2s4_fixup,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(i2sout4),
	},
	/* PMIC codec links, must stay last (dropped without a codec) */
	[MT6878_LINK_CAPTURE_1] = {
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		.dpcm_merged_rate = 1,
		SND_SOC_DAILINK_REG(ul0),
	},
	[MT6878_LINK_ADDA] = {
		.name = "Primary Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		.init = mt6878_adda_init,
		SND_SOC_DAILINK_REG(adda),
	},
};

static void mt6878_put_of_node(void *np)
{
	of_node_put(np);
}

static void mt6878_put_dlc(void *data)
{
	struct snd_soc_dai_link_component *dlc = data;

	of_node_put(dlc->of_node);
	dlc->of_node = NULL;
}

/* look up the speaker amplifier DAI, the node is put again on unbind */
static int mt6878_get_speaker_dlc(struct device *dev, struct device_node *np,
				  struct snd_soc_dai_link_component *dlc)
{
	struct of_phandle_args args;
	int ret;

	ret = of_parse_phandle_with_args(np, "sound-dai", "#sound-dai-cells",
					 0, &args);
	if (ret)
		return ret;

	ret = snd_soc_get_dlc(&args, dlc);
	if (ret) {
		of_node_put(args.np);
		return ret;
	}

	return devm_add_action_or_reset(dev, mt6878_put_dlc, dlc);
}

static const struct snd_soc_dapm_widget mt6878_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
};

static struct snd_soc_card mt6878_card = {
	.name = "mt6878",
	.owner = THIS_MODULE,
	.dai_link = mt6878_dai_links,
	.num_links = ARRAY_SIZE(mt6878_dai_links),
	.dapm_widgets = mt6878_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6878_widgets),
	.fully_routed = false,
};

static int mt6878_mach_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt6878_card;
	struct device *dev = &pdev->dev;
	struct device_node *platform, *codec, *pmic_codec;
	struct snd_soc_dai_link *link;
	int i, ret;

	card->dev = dev;
	card->num_links = ARRAY_SIZE(mt6878_dai_links);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	/* the card points at the platform and PMIC codec nodes until unbind */
	platform = of_parse_phandle(dev->of_node, "mediatek,platform", 0);
	if (!platform)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,platform\n");
	ret = devm_add_action_or_reset(dev, mt6878_put_of_node, platform);
	if (ret)
		return ret;

	/* optional: MT6369 codec on the ADDA back end */
	pmic_codec = of_parse_phandle(dev->of_node, "mediatek,audio-codec", 0);
	if (pmic_codec && (!IS_ENABLED(CONFIG_SND_SOC_MT6369) ||
			   !of_device_is_available(pmic_codec))) {
		dev_warn(dev, "MT6369 codec not available, skipping ADDA\n");
		of_node_put(pmic_codec);
		pmic_codec = NULL;
	}
	if (pmic_codec) {
		ret = devm_add_action_or_reset(dev, mt6878_put_of_node,
					       pmic_codec);
		if (ret)
			return ret;
		mt6878_dai_links[MT6878_LINK_ADDA].codecs->of_node = pmic_codec;
	} else {
		card->num_links = MT6878_LINK_CAPTURE_1;
	}

	codec = of_get_child_by_name(dev->of_node, "speaker-codecs");
	if (!codec)
		dev_warn(dev, "no speaker codec, I2SOUT4 runs with a dummy codec\n");

	for_each_card_prelinks(card, i, link) {
		link->cpus->of_node = platform;
		link->platforms->of_node = platform;
		if (!link->no_pcm || i == MT6878_LINK_ADDA)
			continue;
		if (codec) {
			ret = mt6878_get_speaker_dlc(dev, codec, link->codecs);
			if (ret) {
				of_node_put(codec);
				return dev_err_probe(dev, ret, "speaker codec\n");
			}
		} else {
			link->codecs = &snd_soc_dummy_dlc;
		}
	}
	of_node_put(codec);

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register card\n");

	return 0;
}

static const struct of_device_id mt6878_mach_dt_match[] = {
	{ .compatible = "mediatek,mt6878-sound-card" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_mach_dt_match);

static struct platform_driver mt6878_mach_driver = {
	.driver = {
		.name = "mt6878-sound-card",
		.of_match_table = mt6878_mach_dt_match,
	},
	.probe = mt6878_mach_probe,
};
module_platform_driver(mt6878_mach_driver);

MODULE_DESCRIPTION("MT6878 ALSA SoC machine driver");
MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_LICENSE("GPL");
