// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek ALSA SoC AFE platform driver for MT6878
 *
 * Two DL memory interfaces (DL0 "primary", DL1 "voip") and one UL memory
 * interface (UL0, primary capture) as front-end DAIs, ETDM/I2S OUT4
 * (speaker amplifier) and ADDA (PMIC codec over MTKAIF) as back-end DAIs.
 *
 * Copyright (c) 2023 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "mt6878-afe-clk.h"
#include "mt6878-afe-common.h"
#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"

/* all 27 AFE IRQs share one layout: CFG0 at 0x140 + 8 * n, CFG1 at + 4 */
#define MT6878_AFE_IRQ_HW_NUM		27
#define MT6878_AFE_IRQ_CFG1(n)		(AFE_IRQ0_MCU_CFG1 + 8 * (n))

static const struct snd_pcm_hardware mt6878_afe_hardware = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.period_bytes_min = 96,
	.period_bytes_max = 4 * 48 * 1024,
	.periods_min = 2,
	.periods_max = 256,
	.buffer_bytes_max = 256 * 1024,
	.fifo_size = 0,
};

int mt6878_rate_transform(struct device *dev, unsigned int rate)
{
	switch (rate) {
	case 8000:
		return MT6878_RATE_8K;
	case 11025:
		return MT6878_RATE_11K;
	case 12000:
		return MT6878_RATE_12K;
	case 16000:
		return MT6878_RATE_16K;
	case 22050:
		return MT6878_RATE_22K;
	case 24000:
		return MT6878_RATE_24K;
	case 32000:
		return MT6878_RATE_32K;
	case 44100:
		return MT6878_RATE_44K;
	case 48000:
		return MT6878_RATE_48K;
	case 88200:
		return MT6878_RATE_88K;
	case 96000:
		return MT6878_RATE_96K;
	case 176400:
		return MT6878_RATE_176K;
	case 192000:
		return MT6878_RATE_192K;
	case 352800:
		return MT6878_RATE_352K;
	case 384000:
		return MT6878_RATE_384K;
	default:
		dev_err(dev, "%s(), rate %u invalid\n", __func__, rate);
		return -EINVAL;
	}
}

static int mt6878_memif_fs(struct snd_pcm_substream *substream,
			   unsigned int rate)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	return mt6878_rate_transform(snd_soc_rtd_to_cpu(rtd, 0)->dev, rate);
}

static int mt6878_irq_fs(struct snd_pcm_substream *substream,
			 unsigned int rate)
{
	return mt6878_memif_fs(substream, rate);
}

static int mt6878_get_memif_pbuf_size(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;

	if ((runtime->period_size * 1000) / runtime->rate > 10)
		return MT6878_MEMIF_PBUF_SIZE_256_BYTES;

	return MT6878_MEMIF_PBUF_SIZE_32_BYTES;
}

/*
 * IRQ status is cleared by toggling the CLR bits of AFE_IRQn_MCU_CFG1
 * (downstream: read, xor 0xc0000000, write back).
 */
static void mt6878_afe_irq_clear(struct mtk_base_afe *afe, int irq)
{
	unsigned int reg = MT6878_AFE_IRQ_CFG1(irq);
	unsigned int val;

	if (regmap_read(afe->regmap, reg, &val))
		return;

	regmap_update_bits(afe->regmap, reg, AFE_IRQ_CLR_TOGGLE_BITS,
			   val ^ AFE_IRQ_CLR_TOGGLE_BITS);
}

static void mt6878_afe_irq_clear_all(struct mtk_base_afe *afe)
{
	int i;

	for (i = 0; i < MT6878_AFE_IRQ_HW_NUM; i++)
		mt6878_afe_irq_clear(afe, i);
}

/* FE DAIs */
/*
 * Same as mtk_afe_fe_trigger() except for clearing the pending IRQ, which
 * on MT6878 is a toggle of the CLR bits and shares the register with the
 * IRQ counter.
 */
static int mt6878_fe_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_pcm_runtime *const runtime = substream->runtime;
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	struct mtk_base_afe_memif *memif = &afe->memif[id];
	const struct mtk_base_irq_data *irq_data =
		afe->irqs[memif->irq_usage].irq_data;
	unsigned int counter = runtime->period_size;
	int fs, ret;

	dev_dbg(afe->dev, "%s(), %s cmd %d\n", __func__, memif->data->name, cmd);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		ret = mtk_memif_set_enable(afe, id);
		if (ret) {
			dev_err(afe->dev, "%s(), id %d, memif enable, ret %d\n",
				__func__, id, ret);
			return ret;
		}

		regmap_update_bits(afe->regmap, irq_data->irq_cnt_reg,
				   irq_data->irq_cnt_maskbit << irq_data->irq_cnt_shift,
				   counter << irq_data->irq_cnt_shift);

		fs = afe->irq_fs(substream, runtime->rate);
		if (fs < 0)
			return -EINVAL;

		regmap_update_bits(afe->regmap, irq_data->irq_fs_reg,
				   irq_data->irq_fs_maskbit << irq_data->irq_fs_shift,
				   fs << irq_data->irq_fs_shift);

		regmap_update_bits(afe->regmap, irq_data->irq_en_reg,
				   BIT(irq_data->irq_en_shift),
				   BIT(irq_data->irq_en_shift));
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		ret = mtk_memif_set_disable(afe, id);
		if (ret)
			dev_err(afe->dev, "%s(), id %d, memif disable, ret %d\n",
				__func__, id, ret);

		regmap_update_bits(afe->regmap, irq_data->irq_en_reg,
				   BIT(irq_data->irq_en_shift), 0);
		mt6878_afe_irq_clear(afe, irq_data->id);
		return ret;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops mt6878_memif_dai_ops = {
	.startup = mtk_afe_fe_startup,
	.shutdown = mtk_afe_fe_shutdown,
	.hw_params = mtk_afe_fe_hw_params,
	.hw_free = mtk_afe_fe_hw_free,
	.prepare = mtk_afe_fe_prepare,
	.trigger = mt6878_fe_trigger,
};

#define MTK_PCM_RATES (SNDRV_PCM_RATE_8000_48000 |\
		       SNDRV_PCM_RATE_88200 |\
		       SNDRV_PCM_RATE_96000 |\
		       SNDRV_PCM_RATE_176400 |\
		       SNDRV_PCM_RATE_192000)

#define MTK_PCM_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			 SNDRV_PCM_FMTBIT_S24_LE |\
			 SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mt6878_memif_dai_driver[] = {
	/* FE DAIs: memory interfaces to CPU */
	{
		.name = "DL0",
		.id = MT6878_MEMIF_DL0,
		.playback = {
			.stream_name = "DL0",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_PCM_RATES,
			.formats = MTK_PCM_FORMATS,
		},
		.ops = &mt6878_memif_dai_ops,
	},
	{
		.name = "DL1",
		.id = MT6878_MEMIF_DL1,
		.playback = {
			.stream_name = "DL1",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_PCM_RATES,
			.formats = MTK_PCM_FORMATS,
		},
		.ops = &mt6878_memif_dai_ops,
	},
	{
		.name = "UL0",
		.id = MT6878_MEMIF_VUL0,
		.capture = {
			.stream_name = "UL0",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_PCM_RATES,
			.formats = MTK_PCM_FORMATS,
		},
		.ops = &mt6878_memif_dai_ops,
	},
};

static const struct mtk_base_memif_data memif_data[MT6878_MEMIF_NUM] = {
	[MT6878_MEMIF_DL0] = {
		.name = "DL0",
		.id = MT6878_MEMIF_DL0,
		.reg_ofs_base = AFE_DL0_BASE,
		.reg_ofs_cur = AFE_DL0_CUR,
		.reg_ofs_end = AFE_DL0_END,
		.reg_ofs_base_msb = AFE_DL0_BASE_MSB,
		.reg_ofs_cur_msb = AFE_DL0_CUR_MSB,
		.reg_ofs_end_msb = AFE_DL0_END_MSB,
		.fs_reg = AFE_DL0_CON0,
		.fs_shift = DL_SEL_FS_SFT,
		.fs_maskbit = DL_SEL_FS_MASK,
		.mono_reg = AFE_DL0_CON0,
		.mono_shift = DL_MONO_SFT,
		.enable_reg = AFE_DL0_CON0,
		.enable_shift = DL_ON_SFT,
		.hd_reg = AFE_DL0_CON0,
		.hd_shift = DL_HD_MODE_SFT,
		.hd_align_reg = AFE_DL0_CON0,
		.hd_align_mshift = DL_HALIGN_SFT,
		.agent_disable_reg = -1,
		.agent_disable_shift = -1,
		.msb_reg = -1,
		.msb_shift = -1,
		.pbuf_reg = AFE_DL0_CON0,
		.pbuf_mask = DL_PBUF_SIZE_MASK,
		.pbuf_shift = DL_PBUF_SIZE_SFT,
		.minlen_reg = AFE_DL0_CON0,
		.minlen_mask = DL_MINLEN_MASK,
		.minlen_shift = DL_MINLEN_SFT,
	},
	[MT6878_MEMIF_DL1] = {
		.name = "DL1",
		.id = MT6878_MEMIF_DL1,
		.reg_ofs_base = AFE_DL1_BASE,
		.reg_ofs_cur = AFE_DL1_CUR,
		.reg_ofs_end = AFE_DL1_END,
		.reg_ofs_base_msb = AFE_DL1_BASE_MSB,
		.reg_ofs_cur_msb = AFE_DL1_CUR_MSB,
		.reg_ofs_end_msb = AFE_DL1_END_MSB,
		.fs_reg = AFE_DL1_CON0,
		.fs_shift = DL_SEL_FS_SFT,
		.fs_maskbit = DL_SEL_FS_MASK,
		.mono_reg = AFE_DL1_CON0,
		.mono_shift = DL_MONO_SFT,
		.enable_reg = AFE_DL1_CON0,
		.enable_shift = DL_ON_SFT,
		.hd_reg = AFE_DL1_CON0,
		.hd_shift = DL_HD_MODE_SFT,
		.hd_align_reg = AFE_DL1_CON0,
		.hd_align_mshift = DL_HALIGN_SFT,
		.agent_disable_reg = -1,
		.agent_disable_shift = -1,
		.msb_reg = -1,
		.msb_shift = -1,
		.pbuf_reg = AFE_DL1_CON0,
		.pbuf_mask = DL_PBUF_SIZE_MASK,
		.pbuf_shift = DL_PBUF_SIZE_SFT,
		.minlen_reg = AFE_DL1_CON0,
		.minlen_mask = DL_MINLEN_MASK,
		.minlen_shift = DL_MINLEN_SFT,
	},
	[MT6878_MEMIF_VUL0] = {
		.name = "VUL0",
		.id = MT6878_MEMIF_VUL0,
		.reg_ofs_base = AFE_VUL0_BASE,
		.reg_ofs_cur = AFE_VUL0_CUR,
		.reg_ofs_end = AFE_VUL0_END,
		.reg_ofs_base_msb = AFE_VUL0_BASE_MSB,
		.reg_ofs_cur_msb = AFE_VUL0_CUR_MSB,
		.reg_ofs_end_msb = AFE_VUL0_END_MSB,
		.fs_reg = AFE_VUL0_CON0,
		.fs_shift = VUL0_SEL_FS_SFT,
		.fs_maskbit = VUL0_SEL_FS_MASK,
		.mono_reg = AFE_VUL0_CON0,
		.mono_shift = VUL0_MONO_SFT,
		.enable_reg = AFE_VUL0_CON0,
		.enable_shift = VUL0_ON_SFT,
		.hd_reg = AFE_VUL0_CON0,
		.hd_shift = VUL0_HD_MODE_SFT,
		.hd_align_reg = AFE_VUL0_CON0,
		.hd_align_mshift = VUL0_HALIGN_SFT,
		.agent_disable_reg = -1,
		.agent_disable_shift = -1,
		.msb_reg = -1,
		.msb_shift = -1,
	},
};

static const struct mtk_base_irq_data irq_data[MT6878_IRQ_NUM] = {
	[MT6878_IRQ_0] = {
		.id = MT6878_IRQ_0,
		.irq_cnt_reg = AFE_IRQ0_MCU_CFG1,
		.irq_cnt_shift = AFE_IRQ_CNT_SFT,
		.irq_cnt_maskbit = AFE_IRQ_CNT_MASK,
		.irq_fs_reg = AFE_IRQ0_MCU_CFG0,
		.irq_fs_shift = AFE_IRQ_MCU_FS_SFT,
		.irq_fs_maskbit = AFE_IRQ_MCU_FS_MASK,
		.irq_en_reg = AFE_IRQ0_MCU_CFG0,
		.irq_en_shift = AFE_IRQ_MCU_ON_SFT,
		.irq_clr_reg = AFE_IRQ0_MCU_CFG1,
		.irq_clr_shift = AFE_IRQ_CLR_CFG_SFT,
		.irq_status_shift = MT6878_IRQ_0,
	},
	[MT6878_IRQ_1] = {
		.id = MT6878_IRQ_1,
		.irq_cnt_reg = AFE_IRQ1_MCU_CFG1,
		.irq_cnt_shift = AFE_IRQ_CNT_SFT,
		.irq_cnt_maskbit = AFE_IRQ_CNT_MASK,
		.irq_fs_reg = AFE_IRQ1_MCU_CFG0,
		.irq_fs_shift = AFE_IRQ_MCU_FS_SFT,
		.irq_fs_maskbit = AFE_IRQ_MCU_FS_MASK,
		.irq_en_reg = AFE_IRQ1_MCU_CFG0,
		.irq_en_shift = AFE_IRQ_MCU_ON_SFT,
		.irq_clr_reg = AFE_IRQ1_MCU_CFG1,
		.irq_clr_shift = AFE_IRQ_CLR_CFG_SFT,
		.irq_status_shift = MT6878_IRQ_1,
	},
	[MT6878_IRQ_13] = {
		.id = 13,
		.irq_cnt_reg = AFE_IRQ13_MCU_CFG1,
		.irq_cnt_shift = AFE_IRQ_CNT_SFT,
		.irq_cnt_maskbit = AFE_IRQ_CNT_MASK,
		.irq_fs_reg = AFE_IRQ13_MCU_CFG0,
		.irq_fs_shift = AFE_IRQ_MCU_FS_SFT,
		.irq_fs_maskbit = AFE_IRQ_MCU_FS_MASK,
		.irq_en_reg = AFE_IRQ13_MCU_CFG0,
		.irq_en_shift = AFE_IRQ_MCU_ON_SFT,
		.irq_clr_reg = AFE_IRQ13_MCU_CFG1,
		.irq_clr_shift = AFE_IRQ_CLR_CFG_SFT,
		.irq_status_shift = 13,
	},
};

static const int memif_irq_usage[MT6878_MEMIF_NUM] = {
	[MT6878_MEMIF_DL0] = MT6878_IRQ_0,
	[MT6878_MEMIF_DL1] = MT6878_IRQ_1,
	[MT6878_MEMIF_VUL0] = MT6878_IRQ_13,
};

static bool mt6878_is_volatile_reg(struct device *dev, unsigned int reg)
{
	/* AFE_IRQn_MCU_CFG0/1 hold status/clear bits and are shared with DSPs */
	if (reg >= AFE_IRQ0_MCU_CFG0 && reg <= AFE_IRQ26_MCU_CFG1)
		return true;

	/* IRQ monitors and counters */
	if (reg >= AFE_IRQ_MCU_MON0 && reg <= AFE_IRQ26_CNT_MON)
		return true;

	/* interconnect monitors */
	if (reg >= AFE_CONN_MON0 && reg <= AFE_CONN_MON5)
		return true;

	switch (reg) {
	/* clock gates, rewritten on every power up */
	case AUDIO_TOP_CON0:
	case AUDIO_TOP_CON1:
	case AUDIO_TOP_CON2:
	case AUDIO_TOP_CON3:
	case AUDIO_TOP_CON4:
	case AFE_APLL1_TUNER_MON0:
	case AFE_APLL2_TUNER_MON0:
	case AFE_SPM_CONTROL_ACK:
	case AUDIO_TOP_IP_VERSION:
	case AUDIO_ENGEN_CON0_MON:
	/* irq routing may be changed by the SCP/ADSP */
	case AFE_IRQ_MCU_EN:
	case AFE_IRQ_MCU_DSP_EN:
	case AFE_IRQ_MCU_DSP2_EN:
	case AFE_IRQ_MCU_SCP_EN:
	case AFE_IRQ_MCU_STATUS:
	case AFE_CUSTOM_IRQ_MCU_STATUS:
	case ETDM_IN4_MON:
	case ETDM_OUT4_MON:
	case AFE_DL0_CUR_MSB:
	case AFE_DL0_CUR:
	case AFE_DL0_RCH_MON:
	case AFE_DL0_LCH_MON:
	case AFE_DL0_MON0:
	case AFE_DL1_CUR_MSB:
	case AFE_DL1_CUR:
	case AFE_DL1_RCH_MON:
	case AFE_DL1_LCH_MON:
	case AFE_DL1_MON0:
	case AFE_VUL0_CUR_MSB:
	case AFE_VUL0_CUR:
	case AFE_VUL0_RCH_MON:
	case AFE_VUL0_LCH_MON:
	case AFE_VUL0_MON0:
	/* ADDA / MTKAIF monitors */
	case AFE_ADDA_DL_SRC_DEBUG_MON0:
	case AFE_ADDA_DL_SDM_OUT_MON:
	case AFE_ADDA_DL_SRC_LCH_MON:
	case AFE_ADDA_DL_SRC_RCH_MON:
	case AFE_ADDA_UL0_SRC_DEBUG_MON0:
	case AFE_ADDA_UL0_SRC_MON0:
	case AFE_ADDA_UL0_SRC_MON1:
	case AFE_AUD_PAD_TOP_MON:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config mt6878_afe_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.volatile_reg = mt6878_is_volatile_reg,
	.max_register = AFE_MAX_REGISTER,
	.num_reg_defaults_raw = ((AFE_MAX_REGISTER / 4) + 1),
	.cache_type = REGCACHE_FLAT,
};

static irqreturn_t mt6878_afe_irq_handler(int irq, void *dev_id)
{
	struct mtk_base_afe *afe = dev_id;
	unsigned int status, mcu_en, status_mcu;
	int i;

	if (regmap_read(afe->regmap, AFE_IRQ_MCU_EN, &mcu_en) ||
	    regmap_read(afe->regmap, AFE_IRQ_MCU_STATUS, &status))
		return IRQ_NONE;

	/* only care about the IRQs routed to the AP */
	status_mcu = status & mcu_en & AFE_IRQ_STATUS_BITS;
	if (!status_mcu)
		return IRQ_NONE;

	for (i = 0; i < afe->memif_size; i++) {
		struct mtk_base_afe_memif *memif = &afe->memif[i];
		const struct mtk_base_irq_data *data;

		if (!memif->substream || memif->irq_usage < 0)
			continue;

		data = afe->irqs[memif->irq_usage].irq_data;
		if (status_mcu & BIT(data->irq_status_shift))
			snd_pcm_period_elapsed(memif->substream);
	}

	for (i = 0; i < MT6878_AFE_IRQ_HW_NUM; i++)
		if (status_mcu & BIT(i))
			mt6878_afe_irq_clear(afe, i);

	return IRQ_HANDLED;
}

/* register setup done on every power up, from runtime resume */
static void mt6878_afe_hw_init(struct mtk_base_afe *afe)
{
	int i;

	/*
	 * Ungate all module clocks of the AFE; runtime suspend gates them as
	 * a whole through AUDIO_TOP_CON4.
	 */
	regmap_write(afe->regmap, AUDIO_TOP_CON4, 0x0);
	regmap_write(afe->regmap, AUDIO_TOP_CON0, 0x0);
	regmap_write(afe->regmap, AUDIO_TOP_CON1, 0x0);
	regmap_write(afe->regmap, AUDIO_TOP_CON2, 0x0);
	regmap_write(afe->regmap, AUDIO_TOP_CON3, 0x0);

	regmap_update_bits(afe->regmap, AFE_CBIP_CFG0, 0x1, 0x1);

	/* force cpu use 8_24 format when writing 32bit data */
	regmap_update_bits(afe->regmap, AFE_MEMIF_CON0,
			   BIT(CPU_HD_ALIGN_SFT), 0);

	/* route our memif IRQs to the AP */
	for (i = 0; i < afe->irqs_size; i++) {
		unsigned int bit = BIT(afe->irqs[i].irq_data->irq_status_shift);

		regmap_update_bits(afe->regmap, AFE_IRQ_MCU_EN, bit, bit);
	}

	/* enable AFE */
	regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
			   BIT(AUDIO_26M_EN_ON_SFT), BIT(AUDIO_26M_EN_ON_SFT));
}

static int mt6878_afe_runtime_suspend(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct arm_smccc_res res;
	unsigned int value;
	int ret;

	if (!afe->regmap)
		goto skip_regmap;

	/* disable AFE and wait for the engine to stop */
	regmap_update_bits(afe->regmap, AUDIO_ENGEN_CON0,
			   BIT(AUDIO_26M_EN_ON_SFT), 0);
	ret = regmap_read_poll_timeout(afe->regmap, AUDIO_ENGEN_CON0_MON,
				       value, !value, 20, 1000000);
	if (ret)
		dev_warn(dev, "AFE engine still busy: %d\n", ret);

	/* make sure all irq status are cleared */
	mt6878_afe_irq_clear_all(afe);

	regmap_write(afe->regmap, AUDIO_TOP_CON4, AUDIO_TOP_CON4_ALL_GATED);

	regcache_cache_only(afe->regmap, true);
	regcache_mark_dirty(afe->regmap);

skip_regmap:
	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_SRAM_RELEASE,
		      0, 0, 0, 0, 0, 0, &res);
	mt6878_afe_disable_clock(afe);

	return 0;
}

static int mt6878_afe_runtime_resume(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct arm_smccc_res res;
	int ret;

	ret = mt6878_afe_enable_clock(afe);
	if (ret)
		return ret;

	/* let the secure world / SPM know the audio domain is in use */
	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_DOMAIN_SIDEBANDS,
		      0, 0, 0, 0, 0, 0, &res);
	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_SRAM_REQUEST,
		      0, 0, 0, 0, 0, 0, &res);

	/* first power up in probe, before the regmap exists */
	if (!afe->regmap)
		return 0;

	regcache_cache_only(afe->regmap, false);
	regcache_sync(afe->regmap);

	mt6878_afe_hw_init(afe);

	return 0;
}

/* vote for DRAM in SPM while a DL memif reads from DRAM */
static int mt6878_afe_dram_request(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct arm_smccc_res res;

	mutex_lock(&afe_priv->dram_lock);
	if (afe_priv->dram_resource_counter++ == 0)
		arm_smccc_smc(MTK_SIP_AUDIO_CONTROL,
			      MTK_AUDIO_SMC_OP_DRAM_REQUEST,
			      0, 0, 0, 0, 0, 0, &res);
	mutex_unlock(&afe_priv->dram_lock);

	return 0;
}

static int mt6878_afe_dram_release(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct arm_smccc_res res;

	mutex_lock(&afe_priv->dram_lock);
	if (afe_priv->dram_resource_counter > 0 &&
	    --afe_priv->dram_resource_counter == 0)
		arm_smccc_smc(MTK_SIP_AUDIO_CONTROL,
			      MTK_AUDIO_SMC_OP_DRAM_RELEASE,
			      0, 0, 0, 0, 0, 0, &res);
	mutex_unlock(&afe_priv->dram_lock);

	return 0;
}

struct pinctrl_state *mt6878_afe_pin_state(struct mtk_base_afe *afe,
					   const char *name)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct pinctrl_state *state;

	if (!afe_priv->pinctrl)
		return NULL;

	state = pinctrl_lookup_state(afe_priv->pinctrl, name);

	return IS_ERR(state) ? NULL : state;
}

void mt6878_afe_select_pins(struct mtk_base_afe *afe,
			    struct pinctrl_state *state)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	int ret;

	if (!state)
		return;

	ret = pinctrl_select_state(afe_priv->pinctrl, state);
	if (ret)
		dev_warn(afe->dev, "failed to select pin state: %d\n", ret);
}

static int mt6878_dai_memif_register(struct mtk_base_afe *afe)
{
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mt6878_memif_dai_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mt6878_memif_dai_driver);

	return 0;
}

typedef int (*dai_register_cb)(struct mtk_base_afe *);
static const dai_register_cb dai_register_cbs[] = {
	mt6878_dai_etdm_register,
	mt6878_dai_adda_register,
	mt6878_dai_memif_register,
};

static int mt6878_afe_pcm_dev_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6878_afe_private *afe_priv;
	struct mtk_base_afe *afe;
	struct arm_smccc_res res;
	int i, irq_id, ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	if (!afe)
		return -ENOMEM;

	afe_priv = devm_kzalloc(dev, sizeof(*afe_priv), GFP_KERNEL);
	if (!afe_priv)
		return -ENOMEM;

	afe->platform_priv = afe_priv;
	afe->dev = dev;
	platform_set_drvdata(pdev, afe);
	mutex_init(&afe_priv->dram_lock);

	afe->base_addr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(afe->base_addr))
		return dev_err_probe(dev, PTR_ERR(afe->base_addr),
				     "AFE base_addr not found\n");

	ret = mt6878_init_clock(afe);
	if (ret)
		return ret;

	/* irq initialize */
	mutex_init(&afe->irq_alloc_lock);
	afe->irqs_size = MT6878_IRQ_NUM;
	afe->irqs = devm_kcalloc(dev, afe->irqs_size, sizeof(*afe->irqs),
				 GFP_KERNEL);
	if (!afe->irqs)
		return -ENOMEM;

	for (i = 0; i < afe->irqs_size; i++)
		afe->irqs[i].irq_data = &irq_data[i];

	/* init memif */
	afe->memif_32bit_supported = 1;
	afe->memif_size = MT6878_MEMIF_NUM;
	afe->memif = devm_kcalloc(dev, afe->memif_size, sizeof(*afe->memif),
				  GFP_KERNEL);
	if (!afe->memif)
		return -ENOMEM;

	for (i = 0; i < afe->memif_size; i++) {
		afe->memif[i].data = &memif_data[i];
		afe->memif[i].irq_usage = memif_irq_usage[i];
		afe->memif[i].const_irq = 1;
		afe->irqs[afe->memif[i].irq_usage].irq_occupyed = 1;
	}

	afe_priv->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(afe_priv->pinctrl))
		afe_priv->pinctrl = NULL;

	/* init sub_dais */
	INIT_LIST_HEAD(&afe->sub_dais);

	for (i = 0; i < ARRAY_SIZE(dai_register_cbs); i++) {
		ret = dai_register_cbs[i](afe);
		if (ret)
			return dev_err_probe(dev, ret, "dai register i %d fail\n", i);
	}

	/* init dai_driver and component_driver */
	ret = mtk_afe_combine_sub_dai(afe);
	if (ret)
		return dev_err_probe(dev, ret, "mtk_afe_combine_sub_dai fail\n");

	afe->mtk_afe_hardware = &mt6878_afe_hardware;
	afe->memif_fs = mt6878_memif_fs;
	afe->irq_fs = mt6878_irq_fs;
	afe->get_memif_pbuf_size = mt6878_get_memif_pbuf_size;
	afe->request_dram_resource = mt6878_afe_dram_request;
	afe->release_dram_resource = mt6878_afe_dram_release;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* power up so the regmap cache can read the defaults from hardware */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to resume device\n");

	afe->regmap = devm_regmap_init_mmio(dev, afe->base_addr,
					    &mt6878_afe_regmap_config);
	if (IS_ERR(afe->regmap)) {
		ret = dev_err_probe(dev, PTR_ERR(afe->regmap),
				    "regmap init failed\n");
		afe->regmap = NULL;
		goto err_pm_put;
	}

	mt6878_afe_hw_init(afe);

	/*
	 * Downstream only ever uses the memifs in SRAM "normal" mode (the
	 * compact mode is only requested for 24-bit SRAM buffers).  The bit
	 * sits at the same position in AFE_DLn_CON0 and AFE_VUL0_CON0.
	 */
	BUILD_BUG_ON(DL_NORMAL_MODE_SFT != VUL0_NORMAL_MODE_SFT);
	for (i = 0; i < afe->memif_size; i++)
		regmap_update_bits(afe->regmap, memif_data[i].enable_reg,
				   BIT(DL_NORMAL_MODE_SFT),
				   BIT(DL_NORMAL_MODE_SFT));

	mt6878_afe_irq_clear_all(afe);

	/* let the secure world set up the AFE (security/domain settings) */
	arm_smccc_smc(MTK_SIP_AUDIO_CONTROL, MTK_AUDIO_SMC_OP_INIT,
		      0, 0, 0, 0, 0, 0, &res);

	irq_id = platform_get_irq(pdev, 0);
	if (irq_id < 0) {
		ret = irq_id;
		goto err_pm_put;
	}

	ret = devm_request_irq(dev, irq_id, mt6878_afe_irq_handler,
			       IRQF_TRIGGER_NONE, "mt6878-afe", afe);
	if (ret) {
		dev_err_probe(dev, ret, "could not request irq\n");
		goto err_pm_put;
	}

	ret = devm_snd_soc_register_component(dev, &mtk_afe_pcm_platform,
					      afe->dai_drivers,
					      afe->num_dai_drivers);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register AFE component\n");
		goto err_pm_put;
	}

	/* runtime suspend switches the regmap to cache-only */
	pm_runtime_put_sync(dev);

	return 0;

err_pm_put:
	pm_runtime_put_sync(dev);
	return ret;
}

static const struct of_device_id mt6878_afe_pcm_dt_match[] = {
	{ .compatible = "mediatek,mt6878-sound", },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, mt6878_afe_pcm_dt_match);

static const struct dev_pm_ops mt6878_afe_pm_ops = {
	RUNTIME_PM_OPS(mt6878_afe_runtime_suspend,
		       mt6878_afe_runtime_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				 pm_runtime_force_resume)
};

static struct platform_driver mt6878_afe_pcm_driver = {
	.driver = {
		.name = "mt6878-afe-pcm",
		.of_match_table = mt6878_afe_pcm_dt_match,
		.pm = pm_ptr(&mt6878_afe_pm_ops),
	},
	.probe = mt6878_afe_pcm_dev_probe,
};

module_platform_driver(mt6878_afe_pcm_driver);

MODULE_DESCRIPTION("MediaTek SoC AFE platform driver for ALSA MT6878");
MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_LICENSE("GPL");
