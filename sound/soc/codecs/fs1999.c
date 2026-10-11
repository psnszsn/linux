// SPDX-License-Identifier: GPL-2.0
//
// fs1999.c -- Driver for the FourSemi FS1999 speaker amplifier
//
// Based on FourSemi's frsm_i2c driver.
//
// Copyright (C) 2016-2023 Shanghai FourSemi Semiconductor Co.,Ltd.

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "fs-amp-lib.h"

#define FS1999_03H_DEVID		0x03
#define FS1999_06H_DIGSTAT		0x06
#define FS1999_0BH_ACCKEY		0x0B
#define FS1999_0EH_CHIPINI		0x0E
#define FS1999_10H_PWRCTRL		0x10
#define FS1999_11H_SYSCTRL		0x11
#define FS1999_14H_SPKCOEF		0x14
#define FS1999_16H_AUDIOCTRL		0x16
#define FS1999_17H_I2SCTRL		0x17
#define FS1999_4CH_TSCTRL		0x4C
#define FS1999_62H_DACEQWL		0x62
#define FS1999_66H_DACEQA		0x66
#define FS1999_82H_SDGEQWL		0x82
#define FS1999_86H_SDGEQA		0x86
#define FS1999_95H_TCCTRL2		0x95
#define FS1999_96H_TCTCOEF1		0x96
#define FS1999_97H_TCTCOEF2		0x97
#define FS1999_A1H_PLLCTRL1		0xA1
#define FS1999_A2H_PLLCTRL2		0xA2
#define FS1999_A3H_PLLCTRL3		0xA3
#define FS1999_ABH_INTSTAT		0xAB
#define FS1999_F0H_OTPPG2W0		0xF0
#define FS1999_F1H_OTPPG2W1		0xF1
#define FS1999_REG_MAX			0xF8

#define FS1999_06H_RUNOFF		GENMASK(2, 0)
#define FS1999_06H_DACRUN		BIT(1)
#define FS1999_0EH_INIST		GENMASK(1, 0)
#define FS1999_0EH_INIST_OK		0x3
#define FS1999_16H_VOL			GENMASK(15, 6)
#define FS1999_17H_I2SSR		GENMASK(15, 12)
#define FS1999_17H_I2SF			GENMASK(2, 0)
#define FS1999_4CH_OFFSTAT		BIT(14)
#define FS1999_F0H_OTP_COUNT		GENMASK(3, 0)

#define FS1999_0BH_ACCKEY_ON		0xCA91
#define FS1999_0BH_ACCKEY_OFF		0x0000
#define FS1999_10H_POWER_UP		0x0000
#define FS1999_10H_POWER_DOWN		0x0001
#define FS1999_10H_I2C_RESET		0x0002
#define FS1999_11H_SYSTEM_UP		0x00EF
#define FS1999_11H_SYSTEM_DOWN		0x0022
#define FS1999_14H_SPKCOEF_INITED	0x5A5A
#define FS1999_66H_CAM_CLEAR		0x0000
#define FS1999_66H_DAC1_BURST		0x8000
#define FS1999_66H_SDG1_BURST		0x803C
#define FS1999_66H_DAC2_BURST		0x8091
#define FS1999_86H_CAM_CLEAR		0x0000
#define FS1999_86H_SDG2_BURST		0x8000

/* DSP RAM sizes in bytes: speaker model (SDG1 + SDG2), effect (DAC1 + DAC2) */
#define FS1999_SDG1_RAM_SIZE		0x154
#define FS1999_SDG2_RAM_SIZE		0x168
#define FS1999_DAC1_RAM_SIZE		0x0F0
#define FS1999_DAC2_RAM_SIZE		0x3CC

/* Speaker model words used for the temperature/resistance tracking */
#define FS1999_MODEL_TC_T_COEF		104
#define FS1999_MODEL_TC_R_APP		108
#define FS1999_MODEL_TC_SPK_R_RATIO	109
#define FS1999_MODEL_KEY		0x001801AD

#define FS1999_DEVICE_ID		0x37
/* some FS1999 parts report the FS18xx family ID; the vendor driver treats them alike */
#define FS1999_DEVICE_ID_ALT		0x05
#define FS1999_INIT_SCENE		0
#define FS1999_DEFAULT_SCENE		1
#define FS1999_VOLUME_MAX		0x3FF

#define FS1999_RATES	(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
			 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 | \
			 SNDRV_PCM_RATE_96000)
#define FS1999_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | \
			 SNDRV_PCM_FMTBIT_S24_3LE | SNDRV_PCM_FMTBIT_S32_LE)

struct fs1999_priv {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	struct fs_amp_lib amp_lib;
	const char *fwm_name;
	/* serializes the DAI, DAPM and init paths */
	struct mutex lock;
	u16 i2sf;
	/* speaker resistance at calibration (Q12 ohm), 0 if unknown */
	int spkre;
	bool spkre_read;
	bool params_set;
	bool dac_on;
	bool unmute_req;
	bool started;
	bool unmuted;
};

static const struct fs_i2s_srate fs1999_srates[] = {
	{  8000, 0x1 },
	{ 16000, 0x3 },
	{ 32000, 0x7 },
	{ 44100, 0x8 },
	{ 48000, 0x9 },
	{ 88200, 0xA },
	{ 96000, 0xB },
};

static const struct fs_pll_div fs1999_pll_div[] = {
	/*    bclk,   pll1,   pll2,   pll3 */
	{  1024000, 0x0264, 0x0B40, 0x000C },
	{  1411200, 0x0260, 0x0540, 0x0006 },
	{  1536000, 0x0260, 0x0540, 0x0006 },
	{  2048000, 0x0264, 0x05A0, 0x000C },
	{  2822400, 0x0260, 0x0540, 0x000C },
	{  3072000, 0x0264, 0x03C0, 0x000C },
	{  5644800, 0x0260, 0x0540, 0x0018 },
	{  6144000, 0x0264, 0x01E0, 0x000C },
	{ 12288000, 0x0260, 0x0540, 0x0030 },
};

static int fs1999_write(struct fs1999_priv *fs, u8 reg, u16 val)
{
	int ret;

	ret = regmap_write(fs->regmap, reg, val);
	if (ret)
		dev_err(fs->dev, "Failed to write %02Xh: %d\n", reg, ret);

	return ret;
}

static int fs1999_wait(struct fs1999_priv *fs, u8 reg, u16 mask, u16 val)
{
	unsigned int status;
	int ret;

	fsleep(5000);
	ret = regmap_read_poll_timeout(fs->regmap, reg, status,
				       (status & mask) == val, 2000, 50000);
	if (ret)
		dev_err(fs->dev, "Timeout waiting for %02Xh: %04x\n", reg, status);

	return ret;
}

/* reading the interrupt status clears it */
static void fs1999_clear_int_status(struct fs1999_priv *fs)
{
	unsigned int val;

	regmap_read(fs->regmap, FS1999_ABH_INTSTAT, &val);
}

static int fs1999_write_reg_table(struct fs1999_priv *fs,
				  const struct fs_reg_table *reg)
{
	const struct fs_cmd_pkg *pkg;
	unsigned int index = 0;
	int ret;

	while (index < reg->size) {
		pkg = (const struct fs_cmd_pkg *)(reg->buf + index);

		if (pkg->cmd <= FS1999_REG_MAX) {
			ret = fs1999_write(fs, pkg->regv.reg, pkg->regv.val);
			index += sizeof(pkg->regv);
		} else if (pkg->cmd == FS_CMD_UPDATE) {
			ret = regmap_update_bits(fs->regmap, pkg->regb.reg,
						 pkg->regb.mask, pkg->regb.val);
			index += sizeof(pkg->regb);
		} else if (pkg->cmd == FS_CMD_DELAY &&
			   pkg->regv.val <= FS_CMD_DELAY_MS_MAX) {
			fsleep(pkg->regv.val * 1000);
			index += sizeof(pkg->regv);
			ret = 0;
		} else {
			dev_err(fs->dev, "Invalid register table command %02X\n",
				pkg->cmd);
			return -EINVAL;
		}

		if (ret)
			return ret;
	}

	return 0;
}

static int fs1999_access_ram(struct fs1999_priv *fs, bool enable)
{
	int ret;

	if (enable) {
		ret = fs1999_write(fs, FS1999_11H_SYSCTRL, FS1999_11H_SYSTEM_DOWN);
		ret = ret ?: fs1999_write(fs, FS1999_10H_PWRCTRL, FS1999_10H_POWER_UP);
		ret = ret ?: fs1999_write(fs, FS1999_0BH_ACCKEY, FS1999_0BH_ACCKEY_ON);
	} else {
		ret = fs1999_write(fs, FS1999_0BH_ACCKEY, FS1999_0BH_ACCKEY_OFF);
		ret = ret ?: fs1999_write(fs, FS1999_10H_PWRCTRL, FS1999_10H_POWER_DOWN);
		ret = ret ?: fs1999_write(fs, FS1999_11H_SYSCTRL, FS1999_11H_SYSTEM_DOWN);
	}

	return ret ?: fs1999_wait(fs, FS1999_06H_DIGSTAT, FS1999_06H_RUNOFF, 0);
}

static int fs1999_write_ram(struct fs1999_priv *fs, u8 addr_reg, u16 addr,
			    u8 data_reg, const u8 *buf, unsigned int size)
{
	int ret;

	ret = fs1999_write(fs, addr_reg, addr);
	if (ret)
		return ret;

	/* 16-bit words, written through the data port in one transfer */
	ret = regmap_bulk_write(fs->regmap, data_reg, buf, size / 2);
	if (ret)
		dev_err(fs->dev, "Failed to write DSP RAM: %d\n", ret);

	return ret;
}

static int fs1999_write_model(struct fs1999_priv *fs,
			      const struct fs_file_table *model)
{
	int ret;

	if (model->size < FS1999_SDG1_RAM_SIZE + FS1999_SDG2_RAM_SIZE) {
		dev_err(fs->dev, "Invalid speaker model size: %u\n", model->size);
		return -EINVAL;
	}

	ret = fs1999_write_ram(fs, FS1999_66H_DACEQA, FS1999_66H_SDG1_BURST,
			       FS1999_62H_DACEQWL, model->buf,
			       FS1999_SDG1_RAM_SIZE);
	ret = ret ?: fs1999_write_ram(fs, FS1999_86H_SDGEQA,
				      FS1999_86H_SDG2_BURST, FS1999_82H_SDGEQWL,
				      model->buf + FS1999_SDG1_RAM_SIZE,
				      FS1999_SDG2_RAM_SIZE);
	ret = ret ?: fs1999_write(fs, FS1999_66H_DACEQA, FS1999_66H_CAM_CLEAR);

	return ret ?: fs1999_write(fs, FS1999_86H_SDGEQA, FS1999_86H_CAM_CLEAR);
}

static int fs1999_write_effect(struct fs1999_priv *fs,
			       const struct fs_file_table *effect)
{
	int ret;

	if (effect->size < FS1999_DAC1_RAM_SIZE + FS1999_DAC2_RAM_SIZE) {
		dev_err(fs->dev, "Invalid effect size: %u\n", effect->size);
		return -EINVAL;
	}

	ret = fs1999_write_ram(fs, FS1999_66H_DACEQA, FS1999_66H_DAC1_BURST,
			       FS1999_62H_DACEQWL, effect->buf,
			       FS1999_DAC1_RAM_SIZE);
	ret = ret ?: fs1999_write_ram(fs, FS1999_66H_DACEQA,
				      FS1999_66H_DAC2_BURST, FS1999_62H_DACEQWL,
				      effect->buf + FS1999_DAC1_RAM_SIZE,
				      FS1999_DAC2_RAM_SIZE);

	return ret ?: fs1999_write(fs, FS1999_66H_DACEQA, FS1999_66H_CAM_CLEAR);
}

/* load the registers and the DSP RAM that differ from the current scene */
static int fs1999_set_scene(struct fs1999_priv *fs,
			    const struct fs_amp_scene *scene,
			    const struct fs_amp_scene *cur)
{
	int ret = 0, ret2;

	if (scene->reg && (!cur || cur->reg != scene->reg)) {
		ret = fs1999_write_reg_table(fs, scene->reg);
		if (ret)
			return ret;
	}

	ret = fs1999_access_ram(fs, true);
	if (!ret && scene->model && (!cur || cur->model != scene->model))
		ret = fs1999_write_model(fs, scene->model);
	if (!ret && scene->effect && (!cur || cur->effect != scene->effect))
		ret = fs1999_write_effect(fs, scene->effect);

	ret2 = fs1999_access_ram(fs, false);

	return ret ?: ret2;
}

static int fs1999_mute(struct fs1999_priv *fs)
{
	int ret;

	ret = fs1999_write(fs, FS1999_10H_PWRCTRL, FS1999_10H_POWER_DOWN);
	ret = ret ?: fs1999_wait(fs, FS1999_4CH_TSCTRL, FS1999_4CH_OFFSTAT,
				 FS1999_4CH_OFFSTAT);
	ret = ret ?: fs1999_wait(fs, FS1999_06H_DIGSTAT, FS1999_06H_DACRUN, 0);
	fs1999_clear_int_status(fs);

	return ret;
}

static int fs1999_init_chip(struct fs1999_priv *fs)
{
	const struct fs_amp_scene *init = &fs->amp_lib.scene[FS1999_INIT_SCENE];
	int ret;

	ret = fs1999_write(fs, FS1999_10H_PWRCTRL, FS1999_10H_I2C_RESET);
	if (ret)
		return ret;

	fsleep(5000);
	ret = fs1999_wait(fs, FS1999_0EH_CHIPINI, FS1999_0EH_INIST,
			  FS1999_0EH_INIST_OK);
	if (ret)
		return ret;

	ret = fs1999_set_scene(fs, init, NULL);
	ret = ret ?: fs1999_mute(fs);
	ret = ret ?: fs1999_write(fs, FS1999_11H_SYSCTRL, FS1999_11H_SYSTEM_DOWN);
	/* registers loaded: a reset of the amplifier clears this mark */
	ret = ret ?: fs1999_write(fs, FS1999_14H_SPKCOEF, FS1999_14H_SPKCOEF_INITED);
	if (ret)
		return ret;

	fs->started = false;
	fs->unmuted = false;

	if (fs->amp_lib.scene_count > FS1999_DEFAULT_SCENE)
		ret = fs1999_set_scene(fs, &fs->amp_lib.scene[FS1999_DEFAULT_SCENE],
				       init);

	return ret;
}

/* read the calibrated speaker resistance from the OTP */
static void fs1999_read_spkre(struct fs1999_priv *fs)
{
	unsigned int count, spkre;
	int ret;

	fs->spkre_read = true;

	ret = fs1999_write(fs, FS1999_0BH_ACCKEY, FS1999_0BH_ACCKEY_ON);
	ret = ret ?: regmap_read(fs->regmap, FS1999_F0H_OTPPG2W0, &count);
	ret = ret ?: regmap_read(fs->regmap, FS1999_F1H_OTPPG2W1, &spkre);
	fs1999_write(fs, FS1999_0BH_ACCKEY, FS1999_0BH_ACCKEY_OFF);

	if (ret || !FIELD_GET(FS1999_F0H_OTP_COUNT, count) || spkre == 0xFFFF) {
		dev_warn(fs->dev, "No speaker calibration, protection disabled\n");
		return;
	}

	fs->spkre = spkre << 2; /* Q10 -> Q12 */
}

static u32 fs1999_model_param(const struct fs_file_table *model, int index)
{
	return get_unaligned_le32(model->buf + index * 4) ^ FS1999_MODEL_KEY;
}

/* program the speaker temperature tracking from the calibration */
static int fs1999_set_spkr_prot(struct fs1999_priv *fs)
{
	const struct fs_file_table *model;
	s32 r_app, ratio, t_coef;
	u64 tc_ctrl, tc_coef;
	int ret;

	if (!fs->spkre_read)
		fs1999_read_spkre(fs);

	model = fs->amp_lib.scene[FS1999_INIT_SCENE].model;
	if (!fs->spkre || !model ||
	    model->size < (FS1999_MODEL_TC_SPK_R_RATIO + 1) * 4)
		return 0;

	r_app = fs1999_model_param(model, FS1999_MODEL_TC_R_APP);
	ratio = fs1999_model_param(model, FS1999_MODEL_TC_SPK_R_RATIO);
	t_coef = fs1999_model_param(model, FS1999_MODEL_TC_T_COEF);
	if (r_app < 0 || ratio <= 0 || t_coef <= 0)
		return -EINVAL;

	tc_ctrl = div_u64((u64)(fs->spkre + r_app) << 18, ratio);
	tc_ctrl = min_t(u64, tc_ctrl, U16_MAX);
	tc_coef = div_u64(div_u64(1ULL << 47, fs->spkre), t_coef);
	tc_coef = min_t(u64, tc_coef, U32_MAX);

	ret = fs1999_write(fs, FS1999_0BH_ACCKEY, FS1999_0BH_ACCKEY_ON);
	ret = ret ?: fs1999_write(fs, FS1999_95H_TCCTRL2, tc_ctrl);
	ret = ret ?: fs1999_write(fs, FS1999_96H_TCTCOEF1, upper_16_bits(tc_coef));
	ret = ret ?: fs1999_write(fs, FS1999_97H_TCTCOEF2, lower_16_bits(tc_coef));
	ret = ret ?: fs1999_write(fs, FS1999_F1H_OTPPG2W1,
				  min_t(int, fs->spkre >> 2, U16_MAX));
	fs1999_write(fs, FS1999_0BH_ACCKEY, FS1999_0BH_ACCKEY_OFF);

	return ret;
}

static int fs1999_unmute(struct fs1999_priv *fs)
{
	int ret;

	ret = fs1999_write(fs, FS1999_10H_PWRCTRL, FS1999_10H_POWER_UP);
	fs1999_clear_int_status(fs);
	if (!ret)
		fs->unmuted = true;

	return ret;
}

/* start the amplifier once the interface is set up and the output enabled */
static int fs1999_power_up(struct fs1999_priv *fs)
{
	int ret;

	if (!fs->params_set || !fs->dac_on || fs->started)
		return 0;

	ret = fs1999_write(fs, FS1999_11H_SYSCTRL, FS1999_11H_SYSTEM_UP);
	ret = ret ?: fs1999_write(fs, FS1999_16H_AUDIOCTRL,
				  FIELD_PREP(FS1999_16H_VOL, FS1999_VOLUME_MAX));
	if (ret)
		return ret;

	fs->started = true;

	ret = fs1999_set_spkr_prot(fs);
	if (ret)
		dev_err(fs->dev, "Failed to set speaker protection: %d\n", ret);

	if (fs->unmute_req)
		return fs1999_unmute(fs);

	return 0;
}

static int fs1999_power_down(struct fs1999_priv *fs)
{
	int ret = 0;

	if (fs->unmuted) {
		ret = fs1999_mute(fs);
		fs->unmuted = false;
	}

	if (fs->started) {
		ret = fs1999_write(fs, FS1999_11H_SYSCTRL, FS1999_11H_SYSTEM_DOWN) ?: ret;
		fs->started = false;
	}

	return ret;
}

static int fs1999_dai_startup(struct snd_pcm_substream *substream,
			      struct snd_soc_dai *dai)
{
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(dai->component);
	unsigned int val;
	int ret;

	mutex_lock(&fs->lock);

	/* reload the firmware if the amplifier was reset */
	ret = regmap_read(fs->regmap, FS1999_14H_SPKCOEF, &val);
	if (!ret && !val)
		ret = fs1999_init_chip(fs);

	mutex_unlock(&fs->lock);

	/* keep the other outputs sharing the front end usable */
	if (ret)
		dev_err(fs->dev, "Failed to initialize the amplifier: %d\n", ret);

	return 0;
}

static void fs1999_dai_shutdown(struct snd_pcm_substream *substream,
				struct snd_soc_dai *dai)
{
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&fs->lock);
	fs1999_power_down(fs);
	fs->params_set = false;
	mutex_unlock(&fs->lock);
}

static int fs1999_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(dai->component);

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		fs->i2sf = 3;
		break;
	case SND_SOC_DAIFMT_RIGHT_J:
		fs->i2sf = 7;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		fs->i2sf = 2;
		break;
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		fs->i2sf = 1;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int fs1999_dai_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params,
				struct snd_soc_dai *dai)
{
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	const struct fs_pll_div *pll;
	unsigned int bclk;
	u16 i2ssr;
	int i, ret;

	/* the I2S frame always has two slots */
	bclk = rate * max(params_channels(params), 2U) *
	       snd_pcm_format_physical_width(params_format(params));

	for (i = 0; i < ARRAY_SIZE(fs1999_pll_div); i++)
		if (fs1999_pll_div[i].bclk == bclk)
			break;
	if (i == ARRAY_SIZE(fs1999_pll_div)) {
		dev_err(fs->dev, "Unsupported bit clock: %u\n", bclk);
		return -EINVAL;
	}
	pll = &fs1999_pll_div[i];

	for (i = 0; i < ARRAY_SIZE(fs1999_srates); i++)
		if (fs1999_srates[i].srate == rate)
			break;
	if (i == ARRAY_SIZE(fs1999_srates))
		return -EINVAL;
	i2ssr = fs1999_srates[i].i2ssr;

	mutex_lock(&fs->lock);

	ret = regmap_update_bits(fs->regmap, FS1999_17H_I2SCTRL,
				 FS1999_17H_I2SSR | FS1999_17H_I2SF,
				 FIELD_PREP(FS1999_17H_I2SSR, i2ssr) |
				 FIELD_PREP(FS1999_17H_I2SF, fs->i2sf));
	ret = ret ?: fs1999_write(fs, FS1999_A1H_PLLCTRL1, pll->pll1);
	ret = ret ?: fs1999_write(fs, FS1999_A2H_PLLCTRL2, pll->pll2);
	ret = ret ?: fs1999_write(fs, FS1999_A3H_PLLCTRL3, pll->pll3);
	if (!ret) {
		fs->params_set = true;
		ret = fs1999_power_up(fs);
	}

	mutex_unlock(&fs->lock);

	return ret;
}

static int fs1999_dai_mute(struct snd_soc_dai *dai, int mute, int stream)
{
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	mutex_lock(&fs->lock);

	fs->unmute_req = !mute;
	if (mute && fs->unmuted) {
		ret = fs1999_mute(fs);
		fs->unmuted = false;
	} else if (!mute && fs->started && !fs->unmuted) {
		ret = fs1999_unmute(fs);
	}

	mutex_unlock(&fs->lock);

	if (ret)
		dev_err(fs->dev, "Failed to %smute: %d\n", mute ? "" : "un", ret);

	return 0;
}

static const struct snd_soc_dai_ops fs1999_dai_ops = {
	.startup	= fs1999_dai_startup,
	.shutdown	= fs1999_dai_shutdown,
	.set_fmt	= fs1999_dai_set_fmt,
	.hw_params	= fs1999_dai_hw_params,
	.mute_stream	= fs1999_dai_mute,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver fs1999_dai = {
	.name = "fs1999-aif",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = FS1999_RATES,
		.formats = FS1999_FORMATS,
	},
	.ops = &fs1999_dai_ops,
};

static int fs1999_dac_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(cmpnt);
	int ret = 0;

	mutex_lock(&fs->lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		fs->dac_on = true;
		ret = fs1999_power_up(fs);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		fs->dac_on = false;
		ret = fs1999_power_down(fs);
		break;
	}

	mutex_unlock(&fs->lock);

	return ret;
}

static const struct snd_kcontrol_new fs1999_dac_switch[] = {
	SOC_DAPM_SINGLE("Switch", SND_SOC_NOPM, 0, 1, 0),
};

static const struct snd_soc_dapm_widget fs1999_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("AIF IN", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER_E("FSAMP DAC_Port", SND_SOC_NOPM, 0, 0,
			     fs1999_dac_switch, ARRAY_SIZE(fs1999_dac_switch),
			     fs1999_dac_event,
			     SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route fs1999_dapm_routes[] = {
	{ "FSAMP DAC_Port", "Switch", "AIF IN" },
	{ "OUT", NULL, "FSAMP DAC_Port" },
};

static int fs1999_component_probe(struct snd_soc_component *cmpnt)
{
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(cmpnt);
	struct fs1999_priv *fs = snd_soc_component_get_drvdata(cmpnt);
	int ret;

	fs->amp_lib.dev = fs->dev;
	fs->amp_lib.devid = FS1999_DEVICE_ID;
	ret = fs_amp_load_firmware(&fs->amp_lib, fs->fwm_name);
	if (ret)
		return ret;

	mutex_lock(&fs->lock);
	ret = fs1999_init_chip(fs);
	mutex_unlock(&fs->lock);
	if (ret)
		return dev_err_probe(fs->dev, ret, "Failed to initialize the amplifier\n");

	/* keep the speaker running across system suspend */
	snd_soc_dapm_ignore_suspend(dapm, "Playback");
	snd_soc_dapm_ignore_suspend(dapm, "OUT");

	return 0;
}

static const struct snd_soc_component_driver fs1999_component_driver = {
	.probe			= fs1999_component_probe,
	.dapm_widgets		= fs1999_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(fs1999_dapm_widgets),
	.dapm_routes		= fs1999_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(fs1999_dapm_routes),
};

static const struct regmap_config fs1999_regmap = {
	.reg_bits		= 8,
	.val_bits		= 16,
	.max_register		= FS1999_REG_MAX,
	.val_format_endian	= REGMAP_ENDIAN_BIG,
	.cache_type		= REGCACHE_NONE,
};

static void fs1999_assert_reset(void *data)
{
	struct fs1999_priv *fs = data;

	gpiod_set_value_cansleep(fs->reset_gpio, 1);
}

static int fs1999_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct fs1999_priv *fs;
	unsigned int devid;
	int ret;

	fs = devm_kzalloc(dev, sizeof(*fs), GFP_KERNEL);
	if (!fs)
		return -ENOMEM;

	fs->dev = dev;
	fs->i2sf = 3; /* I2S */
	i2c_set_clientdata(client, fs);

	ret = devm_mutex_init(dev, &fs->lock);
	if (ret)
		return ret;

	fs->regmap = devm_regmap_init_i2c(client, &fs1999_regmap);
	if (IS_ERR(fs->regmap))
		return dev_err_probe(dev, PTR_ERR(fs->regmap),
				     "Failed to init regmap\n");

	ret = device_property_read_string(dev, "firmware-name", &fs->fwm_name);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get firmware-name\n");

	/* hold the amplifier in shutdown, then release it */
	fs->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fs->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fs->reset_gpio),
				     "Failed to get reset GPIO\n");

	if (fs->reset_gpio) {
		fsleep(15000);
		gpiod_set_value_cansleep(fs->reset_gpio, 0);
		fsleep(15000);

		ret = devm_add_action_or_reset(dev, fs1999_assert_reset, fs);
		if (ret)
			return ret;
	}

	ret = regmap_read(fs->regmap, FS1999_03H_DEVID, &devid);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read device ID\n");

	switch (FIELD_GET(GENMASK(15, 8), devid)) {
	case FS1999_DEVICE_ID:
	case FS1999_DEVICE_ID_ALT:
		break;
	default:
		return dev_err_probe(dev, -ENODEV, "Unknown device ID %04x\n", devid);
	}

	return devm_snd_soc_register_component(dev, &fs1999_component_driver,
					       &fs1999_dai, 1);
}

static void fs1999_i2c_shutdown(struct i2c_client *client)
{
	struct fs1999_priv *fs = i2c_get_clientdata(client);

	mutex_lock(&fs->lock);
	fs1999_power_down(fs);
	gpiod_set_value_cansleep(fs->reset_gpio, 1);
	mutex_unlock(&fs->lock);
}

static const struct i2c_device_id fs1999_i2c_id[] = {
	{ "fs1999" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fs1999_i2c_id);

static const struct of_device_id fs1999_of_match[] = {
	{ .compatible = "foursemi,fs1999" },
	{ }
};
MODULE_DEVICE_TABLE(of, fs1999_of_match);

static struct i2c_driver fs1999_i2c_driver = {
	.driver = {
		.name = "fs1999",
		.of_match_table = fs1999_of_match,
	},
	.id_table = fs1999_i2c_id,
	.probe = fs1999_i2c_probe,
	.shutdown = fs1999_i2c_shutdown,
};
module_i2c_driver(fs1999_i2c_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("FourSemi FS1999 speaker amplifier driver");
MODULE_LICENSE("GPL");
