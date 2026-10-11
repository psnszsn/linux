// SPDX-License-Identifier: GPL-2.0
//
// mt6369.c  --  MediaTek MT6369 PMIC audio codec driver
//
// The codec has a stereo DAC driving the headphone (HPL/HPR) and receiver
// (RCV) outputs and two analog microphone channels (PGA -> ADC -> UL SRC),
// connected to the SoC audio front end over MTKAIF.
//
// The codec is a function of the MT6369 PMIC on SPMI.  The PMIC's SPMI
// device owns the regmap (16-bit address, 8-bit data); this driver only
// does single-register accesses on it, because the MT6878 PMIF moves at
// most 4 bytes per SPMI transfer.
//
// Copyright (c) 2018 MediaTek Inc.

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "mt6369.h"

enum {
	MT6369_AIF_1 = 0,	/* dl: hp, rcv; ul: ch1/ch2 */
};

enum {
	AUDIO_ANALOG_VOLUME_HSOUTL,
	AUDIO_ANALOG_VOLUME_HPOUTL,
	AUDIO_ANALOG_VOLUME_HPOUTR,
	AUDIO_ANALOG_VOLUME_MICAMP1,
	AUDIO_ANALOG_VOLUME_MICAMP2,
	AUDIO_ANALOG_VOLUME_TYPE_MAX
};

enum {
	DEVICE_HP,
	DEVICE_RCV,
	DEVICE_NUM
};

/* Supply widget subseq */
enum {
	/* common */
	SUPPLY_SEQ_CLK_BUF,
	SUPPLY_SEQ_AUD_GLB,
	SUPPLY_SEQ_DL_GPIO,
	SUPPLY_SEQ_UL_GPIO,
	SUPPLY_SEQ_CLKSQ,
	SUPPLY_SEQ_ADC_CLKGEN,
	SUPPLY_SEQ_TOP_CK,
	SUPPLY_SEQ_TOP_CK_LAST,
	SUPPLY_SEQ_MIC_BIAS,
	SUPPLY_SEQ_AUD_TOP,
	SUPPLY_SEQ_AUD_TOP_LAST,
	SUPPLY_SEQ_DL_SDM_FIFO_CLK,
	SUPPLY_SEQ_DL_SDM,
	SUPPLY_SEQ_DL_NCP,
	SUPPLY_SEQ_AFE,
	/* playback */
	SUPPLY_SEQ_DL_SRC,
	SUPPLY_SEQ_DL_ESD_RESIST,
	SUPPLY_SEQ_HP_MUTE,
	SUPPLY_SEQ_DL_LDO_VA33REFGEN,
	SUPPLY_SEQ_DL_LCLDO_REMOTE_SENSE,
	SUPPLY_SEQ_DL_HCLDO_REMOTE_SENSE,
	SUPPLY_SEQ_DL_LCLDO,
	SUPPLY_SEQ_DL_HCLDO,
	SUPPLY_SEQ_DL_NV,
	SUPPLY_SEQ_DL_IBIST,
	/* capture */
	SUPPLY_SEQ_UL_PGA,
	SUPPLY_SEQ_UL_ADC,
	SUPPLY_SEQ_UL_MTKAIF,
	SUPPLY_SEQ_UL_SRC,
};

enum {
	DRBIAS_6UA = 2,
};

enum {
	IBIAS_5UA = 1,
};

enum {
	IBIAS_ZCD_4UA = 1,
};

enum {
	MIC_BIAS_1P9 = 2,
};

enum {
	DL_GAIN_N_10DB = 18,
	DL_GAIN_N_40DB = 0x1f,
};

enum {
	HP_MUX_OPEN = 0,
	HP_MUX_HP = 2,
	HP_MUX_MASK = 0x7,
};

enum {
	RCV_MUX_OPEN = 0,
	RCV_MUX_MUTE,
	RCV_MUX_VOICE_PLAYBACK,
	RCV_MUX_MASK = 0x3,
};

enum {
	PGA_MUX_NONE = 0,
	PGA_MUX_AIN0,
	PGA_MUX_AIN1,
	PGA_MUX_AIN2,
};

enum {
	UL_SRC_MUX_AMIC = 0,
};

enum {
	MISO_MUX_UL1_CH1 = 0,
	MISO_MUX_UL1_CH2,
	MISO_MUX_UL2_CH1,
	MISO_MUX_UL2_CH2,
};

enum {
	ADC_MUX_IDLE = 0,
	ADC_MUX_AIN0,
	ADC_MUX_PREAMPLIFIER,
	ADC_MUX_IDLE1,
};

/* dl bias */
#define DRBIAS_MASK		0x7
#define DRBIAS_HP_SFT		(RG_AUDBIASADJ_0_HP_VAUDP15_SFT)
#define DRBIAS_HP_MASK_SFT	(DRBIAS_MASK << DRBIAS_HP_SFT)
#define DRBIAS_HS_SFT		(RG_AUDBIASADJ_0_HS_VAUDP15_SFT)
#define DRBIAS_HS_MASK_SFT	(DRBIAS_MASK << DRBIAS_HS_SFT)
#define IBIAS_MASK		0x3
#define IBIAS_HP_SFT		(RG_AUDBIASADJ_1_VAUDP15_SFT + 0)
#define IBIAS_HP_MASK_SFT	(IBIAS_MASK << IBIAS_HP_SFT)
#define IBIAS_HS_SFT		(RG_AUDBIASADJ_1_VAUDP15_SFT + 2)
#define IBIAS_HS_MASK_SFT	(IBIAS_MASK << IBIAS_HS_SFT)
#define IBIAS_LO_SFT		(RG_AUDBIASADJ_1_VAUDP15_SFT + 4)
#define IBIAS_LO_MASK_SFT	(IBIAS_MASK << IBIAS_LO_SFT)
#define IBIAS_ZCD_SFT		(RG_AUDBIASADJ_1_VAUDP15_SFT + 6)
#define IBIAS_ZCD_MASK_SFT	(IBIAS_MASK << IBIAS_ZCD_SFT)

#define DL_GAIN_REG_MASK	0xff

#define MT6369_HP_GAIN_MAX	DL_GAIN_N_10DB	/* 0: -10 dB ... 18: +8 dB */
#define MT6369_PGA_GAIN_MAX	4		/* 0 ... 24 dB, 6 dB steps */

struct mt6369_priv {
	struct device *dev;
	struct regmap *regmap;
	int ana_gain[AUDIO_ANALOG_VOLUME_TYPE_MAX];
	unsigned int hp_mux;
	int dev_counter[DEVICE_NUM];
	int mtkaif_protocol;
	/* MT6685 regmap: its DCXO buffer 5 (XO_BBCK5) feeds the codec's 26 MHz clock */
	struct regmap *clkbuf;
};

#define MT6685_DCXO_EXTBUF5_CW0		0x79e
#define MT6685_XO_BBCK5_MODE_MASK	GENMASK(1, 0)	/* 0: EN_M register control */
#define MT6685_XO_BBCK5_EN_M		BIT(2)

/* PMIC pads of the MTKAIF interface */
static void mt6369_set_gpio_smt(struct mt6369_priv *priv)
{
	/* set gpio SMT mode */
	regmap_update_bits(priv->regmap, MT6369_SMT_CON2, 0xff, 0xfc);
	regmap_update_bits(priv->regmap, MT6369_SMT_CON3, 0xf, 0xf);
}

static void mt6369_set_gpio_driving(struct mt6369_priv *priv)
{
	/* 8:4mA(default), a:8mA, c:12mA, e:16mA */
	regmap_update_bits(priv->regmap, MT6369_DRV_CON3, 0xff, 0x88);
	regmap_update_bits(priv->regmap, MT6369_DRV_CON4, 0xff, 0x88);
	regmap_update_bits(priv->regmap, MT6369_DRV_CON5, 0xff, 0x88);
	regmap_update_bits(priv->regmap, MT6369_DRV_CON6, 0xff, 0x88);
}

static void mt6369_set_playback_gpio(struct mt6369_priv *priv)
{
	unsigned int val = 0;

	/* set gpio mosi mode, clk / data / sync */
	regmap_read(priv->regmap, MT6369_GPIO_MODE4, &val);
	/* only reset the IO mode if necessary */
	if ((val & 0x38) != 0x8) {
		regmap_write(priv->regmap, MT6369_GPIO_MODE4_CLR, 0x38);
		regmap_write(priv->regmap, MT6369_GPIO_MODE4_SET, 0x8);
	}

	regmap_write(priv->regmap, MT6369_GPIO_MODE5_CLR, 0x3f);
	regmap_write(priv->regmap, MT6369_GPIO_MODE5_SET, 0x9);
	regmap_write(priv->regmap, MT6369_GPIO_MODE6_CLR, 0x7);
	regmap_write(priv->regmap, MT6369_GPIO_MODE6_SET, 0x1);
}

static void mt6369_reset_playback_gpio(struct mt6369_priv *priv)
{
	/*
	 * Set pad_aud_dat_mosi* to GPIO mode, direction input: the pins are
	 * boot straps.  clk/sync are left alone for MTKAIF protocol 2.
	 */
	regmap_write(priv->regmap, MT6369_GPIO_MODE5_CLR, 0x3f);
	regmap_update_bits(priv->regmap, MT6369_GPIO_DIR1, 0x3 << 2, 0x0);
}

static void mt6369_set_capture_gpio(struct mt6369_priv *priv)
{
	/* set gpio miso mode */
	regmap_write(priv->regmap, MT6369_GPIO_MODE7_CLR, 0x3f);
	regmap_write(priv->regmap, MT6369_GPIO_MODE7_SET, 0x09);
}

static void mt6369_reset_capture_gpio(struct mt6369_priv *priv)
{
	/*
	 * Set pad_aud_*_miso to GPIO mode, direction input: clk_miso would
	 * leak the 26 MHz clock during playback only, dat_miso* are boot
	 * straps.
	 */
	regmap_write(priv->regmap, MT6369_GPIO_MODE7_CLR, 0x3f);
	regmap_update_bits(priv->regmap, MT6369_GPIO_DIR1, 0x3 << 6, 0x0);
}

static void mt6369_set_decoder_clk(struct mt6369_priv *priv, bool enable)
{
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON24,
			   RG_RSTB_DECODER_VA28_MASK_SFT,
			   (enable ? 1 : 0) << RG_RSTB_DECODER_VA28_SFT);
}

static void mt6369_mtkaif_tx_enable(struct mt6369_priv *priv)
{
	switch (priv->mtkaif_protocol) {
	case MT6369_MTKAIF_PROTOCOL_2_CLK_P2:
		/* MTKAIF TX format setting */
		regmap_update_bits(priv->regmap, MT6369_AFE_ADDA_MTKAIF_CFG0,
				   0xff, 0x10);
		regmap_update_bits(priv->regmap, MT6369_AFE_ADDA_MTKAIF_CFG1,
				   0xff, 0x2);
		/* enable aud_pad TX fifos */
		regmap_update_bits(priv->regmap, MT6369_AFE_AUD_PAD_TOP,
				   0xff, 0x12);
		regmap_update_bits(priv->regmap, MT6369_AFE_AUD_PAD_TOP,
				   0xff, 0x13);
		break;
	case MT6369_MTKAIF_PROTOCOL_2:
		regmap_update_bits(priv->regmap, MT6369_AFE_ADDA_MTKAIF_CFG0,
				   0xff, 0x10);
		regmap_update_bits(priv->regmap, MT6369_AFE_ADDA_MTKAIF_CFG1,
				   0xff, 0x2);
		regmap_update_bits(priv->regmap, MT6369_AFE_AUD_PAD_TOP,
				   0xff, 0x11);
		break;
	case MT6369_MTKAIF_PROTOCOL_1:
	default:
		regmap_update_bits(priv->regmap, MT6369_AFE_ADDA_MTKAIF_CFG0,
				   0xff, 0x0);
		regmap_update_bits(priv->regmap, MT6369_AFE_ADDA_MTKAIF_CFG1,
				   0xff, 0x0);
		regmap_update_bits(priv->regmap, MT6369_AFE_AUD_PAD_TOP,
				   0xff, 0x11);
		break;
	}
}

static void mt6369_mtkaif_tx_disable(struct mt6369_priv *priv)
{
	/* disable aud_pad TX fifos */
	regmap_update_bits(priv->regmap, MT6369_AFE_AUD_PAD_TOP, 0xff, 0x10);
}

int mt6369_set_mtkaif_protocol(struct snd_soc_component *cmpnt,
			       int mtkaif_protocol)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	priv->mtkaif_protocol = mtkaif_protocol;
	return 0;
}
EXPORT_SYMBOL_GPL(mt6369_set_mtkaif_protocol);

void mt6369_set_mtkaif_calibration_phase(struct snd_soc_component *cmpnt,
					 int phase_1, int phase_2, int phase_3)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	regmap_update_bits(priv->regmap, MT6369_AUDIO_DIG_CFG0,
			   RG_AUD_PAD_TOP_PHASE_MODE_MASK_SFT,
			   phase_1 << RG_AUD_PAD_TOP_PHASE_MODE_SFT);
	regmap_update_bits(priv->regmap, MT6369_AUDIO_DIG_CFG1,
			   RG_AUD_PAD_TOP_PHASE_MODE2_MASK_SFT,
			   phase_2 << RG_AUD_PAD_TOP_PHASE_MODE2_SFT);
	regmap_update_bits(priv->regmap, MT6369_AUDIO_DIG_CFG2,
			   RG_AUD_PAD_TOP_PHASE_MODE3_MASK_SFT,
			   phase_3 << RG_AUD_PAD_TOP_PHASE_MODE3_SFT);
}
EXPORT_SYMBOL_GPL(mt6369_set_mtkaif_calibration_phase);

static void zcd_enable(struct mt6369_priv *priv, bool enable, int device)
{
	if (enable) {
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON20,
				   RG_AUDZCDMUXSEL_VAUDP15_MASK_SFT,
				   (device == DEVICE_RCV ? 0x2 : 0x1) <<
				   RG_AUDZCDMUXSEL_VAUDP15_SFT);
		/* Enable ZCD, for minimize pop noise */
		/* timeout, 1 = 5ms, 0 = 30ms */
		regmap_update_bits(priv->regmap, MT6369_ZCD_CON0,
				   RG_AUDZCDTIMEOUTMODESEL_MASK_SFT,
				   0x0 << RG_AUDZCDTIMEOUTMODESEL_SFT);
		regmap_update_bits(priv->regmap, MT6369_ZCD_CON0,
				   RG_AUDZCDGAINSTEPSIZE_MASK_SFT,
				   0x0 << RG_AUDZCDGAINSTEPSIZE_SFT);
		regmap_update_bits(priv->regmap, MT6369_ZCD_CON0,
				   RG_AUDZCDGAINSTEPTIME_MASK_SFT,
				   0x5 << RG_AUDZCDGAINSTEPTIME_SFT);
		regmap_update_bits(priv->regmap, MT6369_ZCD_CON0,
				   RG_AUDZCDENABLE_MASK_SFT,
				   0x1 << RG_AUDZCDENABLE_SFT);
	} else {
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON20,
				   RG_AUDZCDMUXSEL_VAUDP15_MASK_SFT,
				   0x4 << RG_AUDZCDMUXSEL_VAUDP15_SFT);
		regmap_write(priv->regmap, MT6369_ZCD_CON0, 0x0);
	}
}

static void hp_main_output_ramp(struct mt6369_priv *priv, bool up)
{
	int i, stage;
	const int target = 7;

	/* Enable/Reduce HPL/R main output stage step by step */
	for (i = 0; i <= target; i++) {
		stage = up ? i : target - i;
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON3,
				   RG_HPLOUTSTGCTRL_VAUDP15_MASK_SFT,
				   stage << RG_HPLOUTSTGCTRL_VAUDP15_SFT);
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON3,
				   RG_HPROUTSTGCTRL_VAUDP15_MASK_SFT,
				   stage << RG_HPROUTSTGCTRL_VAUDP15_SFT);
		usleep_range(100, 120);
	}
}

static void hp_aux_feedback_loop_gain_ramp(struct mt6369_priv *priv, bool up)
{
	int i, stage;
	const int target = 0xf;

	/* Enable/Reduce HP aux feedback loop gain step by step */
	for (i = 0; i <= target; i++) {
		stage = up ? i : target - i;
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON17,
				   0xf << 4, stage << 4);
		usleep_range(100, 120);
	}
}

static void hp_pull_down(struct mt6369_priv *priv, bool enable)
{
	int i;

	for (i = 0; i <= 0x7; i++) {
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON8,
				   0x7, enable ? i : 0x7 - i);
		usleep_range(100, 150);
	}
}

/* step HPL/HPR together from one gain register index to another */
static void headset_volume_ramp(struct mt6369_priv *priv, int from, int to)
{
	int step = to > from ? 1 : -1;
	int idx = from;

	while (idx != to) {
		idx += step;
		regmap_update_bits(priv->regmap, MT6369_ZCD_CON3,
				   DL_GAIN_REG_MASK, idx);
		regmap_update_bits(priv->regmap, MT6369_ZCD_CON4,
				   DL_GAIN_REG_MASK, idx);
		usleep_range(100, 150);
	}
}

static void mt6369_enable_ncp(struct mt6369_priv *priv)
{
	/* Turn on DA_600K_NCP_VA18 */
	regmap_update_bits(priv->regmap, MT6369_AUDNCP_CLKDIV_CON1,
			   RG_DIVCKS_ON_MASK_SFT, 0x1 << RG_DIVCKS_ON_SFT);
	/* Set NCP clock as 604kHz // 26MHz/43 = 604KHz */
	regmap_write(priv->regmap, MT6369_AUDNCP_CLKDIV_CON2, 0x2c);
	/* Toggle RG_DIVCKS_CHG */
	regmap_update_bits(priv->regmap, MT6369_AUDNCP_CLKDIV_CON0,
			   RG_DIVCKS_CHG_MASK_SFT, 0x1 << RG_DIVCKS_CHG_SFT);
	/* Set NCP soft start mode as default mode: 100us */
	regmap_update_bits(priv->regmap, MT6369_AUDNCP_CLKDIV_CON4,
			   RG_DIVCKS_PWD_NCP_ST_SEL_MASK_SFT,
			   0x3 << RG_DIVCKS_PWD_NCP_ST_SEL_SFT);
	/* Enable NCP */
	regmap_update_bits(priv->regmap, MT6369_AUDNCP_CLKDIV_CON3,
			   RG_DIVCKS_PWD_NCP_MASK_SFT, 0x0 << RG_DIVCKS_PWD_NCP_SFT);
	usleep_range(250, 270);
}

static void mt6369_enable_dl_ldos(struct mt6369_priv *priv)
{
	/* Enable cap-less LDOs (1.5V) */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
			   RG_VA33REFGEN_EN_VA18_MASK_SFT,
			   0x1 << RG_VA33REFGEN_EN_VA18_SFT);
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON25, 0x55);
	/* Enable NV regulator (-1.2V) */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON27,
			   RG_NVREG_EN_VAUDP15_MASK_SFT,
			   0x1 << RG_NVREG_EN_VAUDP15_SFT);
	usleep_range(100, 120);
}

/* HP/HS/LO driver and ZCD bias currents (01: ZCD 4uA, HP/HS/LO 5uA) */
static void mt6369_set_dl_ibias(struct mt6369_priv *priv)
{
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON23,
			   IBIAS_ZCD_MASK_SFT, IBIAS_ZCD_4UA << IBIAS_ZCD_SFT);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON23,
			   IBIAS_HS_MASK_SFT, IBIAS_5UA << IBIAS_HS_SFT);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON23,
			   IBIAS_HP_MASK_SFT, IBIAS_5UA << IBIAS_HP_SFT);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON23,
			   IBIAS_LO_MASK_SFT, IBIAS_5UA << IBIAS_LO_SFT);
}

static void mtk_hp_enable(struct mt6369_priv *priv)
{
	/* Pull-down HPL/R to AVSS28_AUD */
	hp_pull_down(priv, true);
	/* release HP CMFB gate rstb */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON8,
			   0x1 << 6, 0x1 << 6);
	/* Reduce ESD resistance of AU_REFN */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON5,
			   RG_AUDREFN_DERES_EN_VAUDP15_MASK_SFT,
			   0x1 << RG_AUDREFN_DERES_EN_VAUDP15_SFT);
	/* Set HPL/HPR gain to -10dB */
	regmap_write(priv->regmap, MT6369_ZCD_CON3, DL_GAIN_N_10DB);
	regmap_write(priv->regmap, MT6369_ZCD_CON4, DL_GAIN_N_10DB);

	mt6369_enable_ncp(priv);
	mt6369_enable_dl_ldos(priv);

	/* Enable AUD_ZCD */
	zcd_enable(priv, true, DEVICE_HP);

	/* Disable headphone short-circuit protection */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON1, 0x30);

	/* Enable IBIST */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON22,
			   RG_AUDIBIASPWRDN_VAUDP15_MASK_SFT,
			   0x0 << RG_AUDIBIASPWRDN_VAUDP15_SFT);

	/* Set HP DR bias current optimization, 010: 6uA */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON21,
			   DRBIAS_HP_MASK_SFT, DRBIAS_6UA << DRBIAS_HP_SFT);
	mt6369_set_dl_ibias(priv);

	/* Set HPP/N STB enhance circuits */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON4, 0x33);

	/* Enable HP aux output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xc);
	/* Enable HP aux feedback loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0x3c);
	/* Enable HP aux CMFB loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0x0c);
	/* Enable HP driver bias circuits */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON0, 0xc0);
	/* Enable HP driver core circuits */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON0, 0xf0);
	/* Short HP main output to HP aux output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xfc);
	/* Enable HP main CMFB loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0xe);
	/* Disable HP aux CMFB loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0x2);

	/* Select CMFB resistor bulk to AC mode, HS/LO cap size 6.5pF */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON18, 0x0);
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON19, 0x0);

	/* Enable HP main output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xff);
	/* Enable HPR/L main output stage step by step */
	hp_main_output_ramp(priv, true);

	/* Reduce HP aux feedback loop gain */
	hp_aux_feedback_loop_gain_ramp(priv, true);
	/* Disable HP aux feedback loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xcf);

	/* apply volume setting */
	headset_volume_ramp(priv, DL_GAIN_N_10DB,
			    priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL]);
	regmap_write(priv->regmap, MT6369_ZCD_CON4,
		     priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTR]);

	/* Disable HP aux output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xc3);
	/* Unshort HP main output to HP aux output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0x03);
	usleep_range(100, 120);

	/* Enable AUD_CLK */
	mt6369_set_decoder_clk(priv, true);
	/* Enable Audio DAC  */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON0, 0xf, 0xf);
	/* Enable low-noise mode of DAC */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON16, 0x1, 0x1);
	usleep_range(100, 120);

	/* Switch HPL MUX to audio DACL */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON1,
			   RG_AUDHPLMUXINPUTSEL_VAUDP15_MASK_SFT,
			   2 << RG_AUDHPLMUXINPUTSEL_VAUDP15_SFT);
	/* Switch HPR MUX to audio DACR */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON1,
			   RG_AUDHPRMUXINPUTSEL_VAUDP15_MASK_SFT,
			   2 << RG_AUDHPRMUXINPUTSEL_VAUDP15_SFT);

	/* Disable Pull-down HPL/R to AVSS28_AUD */
	hp_pull_down(priv, false);
}

static void mtk_hp_disable(struct mt6369_priv *priv)
{
	/* Pull-down HPL/R to AVSS28_AUD */
	hp_pull_down(priv, true);

	/* HPR/HPL mux to open */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON1, 0x0f, 0x0);

	/* Disable low-noise mode of DAC */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON16, 0x1, 0x0);

	/* Disable Audio DAC */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON0, 0xf, 0x0);

	/* Disable AUD_CLK */
	mt6369_set_decoder_clk(priv, false);

	/* Short HP main output to HP aux output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xc3);
	/* Enable HP aux output stage */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xcf);

	/* decrease HPL/R gain to normal gain step by step */
	regmap_write(priv->regmap, MT6369_ZCD_CON4,
		     priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL]);
	headset_volume_ramp(priv, priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL],
			    DL_GAIN_N_10DB);

	/* set HP aux feedback loop gain to max */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0xf2);

	/* Enable HP aux feedback loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0xff);

	/* Reduce HP aux feedback loop gain */
	hp_aux_feedback_loop_gain_ramp(priv, false);

	/* decrease HPR/L main output stage step by step */
	hp_main_output_ramp(priv, false);

	/* Disable HP main output stage */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0x3, 0x0);

	/* Enable HP aux CMFB loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0xe);
	/* Disable HP main CMFB loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0xc);

	/* Unshort HP main output to HP aux output stage */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0x3 << 6, 0x0);

	/* Disable HP driver core circuits */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON0, 0x3 << 4, 0x0);

	/* Disable HP driver bias circuits */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON0, 0x3 << 6, 0x0);

	/* Disable HP aux CMFB loop */
	regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0x0);

	/* Open HP aux feedback loop */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0x3 << 4, 0x0);

	/* Disable HP aux output stage */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON2, 0x3 << 2, 0x0);

	/* Disable AUD_ZCD */
	zcd_enable(priv, false, DEVICE_HP);

	/* Set HPL/HPR gain to mute */
	regmap_write(priv->regmap, MT6369_ZCD_CON3, DL_GAIN_N_40DB);
	regmap_write(priv->regmap, MT6369_ZCD_CON4, DL_GAIN_N_40DB);

	/* Increase ESD resistance of AU_REFN */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON5,
			   RG_AUDREFN_DERES_EN_VAUDP15_MASK_SFT,
			   0x0 << RG_AUDREFN_DERES_EN_VAUDP15_SFT);

	/* Set HP CMFB gate rstb */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON8,
			   0x1 << 6, 0x0 << 6);
	/* disable Pull-down HPL/R to AVSS28_AUD */
	hp_pull_down(priv, false);
}

static int mt_hp_event(struct snd_soc_dapm_widget *w,
		       struct snd_kcontrol *kcontrol,
		       int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	unsigned int mux = snd_soc_dapm_kcontrol_get_value(w->kcontrols[0]);
	int *counter = &priv->dev_counter[DEVICE_HP];

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* HPL and HPR Mux both get here: enable on the first one */
		if (++(*counter) > 1)
			break;

		priv->hp_mux = mux;
		if (mux == HP_MUX_HP)
			mtk_hp_enable(priv);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		if (--(*counter) > 0)
			break;

		if (priv->hp_mux == HP_MUX_HP)
			mtk_hp_disable(priv);
		priv->hp_mux = mux;
		break;
	default:
		break;
	}

	return 0;
}

static int mt_rcv_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol,
			int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* Reduce ESD resistance of AU_REFN */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON5,
				   RG_AUDREFN_DERES_EN_VAUDP15_MASK_SFT,
				   0x1 << RG_AUDREFN_DERES_EN_VAUDP15_SFT);
		mt6369_enable_ncp(priv);
		mt6369_enable_dl_ldos(priv);

		/* Disable handset short-circuit protection */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON10,
				   RG_AUDHSSCDISABLE_VAUDP15_MASK_SFT,
				   0x1 << RG_AUDHSSCDISABLE_VAUDP15_SFT);

		/* Enable IBIST */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON22,
				   RG_AUDIBIASPWRDN_VAUDP15_MASK_SFT,
				   0x0 << RG_AUDIBIASPWRDN_VAUDP15_SFT);
		/* Set HS DR bias current optimization, 010: 6uA */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON21,
				   DRBIAS_HS_MASK_SFT,
				   DRBIAS_6UA << DRBIAS_HS_SFT);
		mt6369_set_dl_ibias(priv);

		/* Set HS STB enhance circuits */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON10, 0x90);

		/* Disable HP main CMFB loop */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON17, 0x0);
		/* Select CMFB resistor bulk to AC mode */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON18, 0x0);
		/* Selec HS/LO cap size (6.5pF default) */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON19, 0x0);

		/* Enable HS driver bias circuits */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON10, 0x92);
		/* Enable HS driver core circuits */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON10, 0x93);

		/* Set HS gain to normal gain */
		regmap_write(priv->regmap, MT6369_ZCD_CON5,
			     priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL]);

		/* Enable AUD_CLK */
		mt6369_set_decoder_clk(priv, true);

		/* Enable Audio DAC L  */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON0,
				   RG_AUDDACLPWRUP_VAUDP15_MASK_SFT |
				   RG_AUD_DAC_PWL_UP_VA28_MASK_SFT, 0x9);
		/* Enable low-noise mode of DAC */
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON16, 0x1);
		/* Switch HS MUX to audio DAC L */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON10,
				   RG_AUDHSMUXINPUTSEL_VAUDP15_MASK_SFT,
				   RCV_MUX_VOICE_PLAYBACK <<
				   RG_AUDHSMUXINPUTSEL_VAUDP15_SFT);
		/* Enable AUD_ZCD */
		zcd_enable(priv, true, DEVICE_RCV);
		priv->dev_counter[DEVICE_RCV] = 1;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		priv->dev_counter[DEVICE_RCV] = 0;
		/* HS mux to open */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON10,
				   RG_AUDHSMUXINPUTSEL_VAUDP15_MASK_SFT,
				   RCV_MUX_OPEN << RG_AUDHSMUXINPUTSEL_VAUDP15_SFT);

		/* Disable Audio DAC L */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON0,
				   RG_AUDDACLPWRUP_VAUDP15_MASK_SFT |
				   RG_AUD_DAC_PWL_UP_VA28_MASK_SFT, 0x0);

		/* Disable AUD_CLK */
		mt6369_set_decoder_clk(priv, false);

		/* decrease HS gain to minimum gain step by step */
		regmap_write(priv->regmap, MT6369_ZCD_CON5, DL_GAIN_N_40DB);

		/* Disable HS driver core circuits */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON10,
				   RG_AUDHSPWRUP_VAUDP15_MASK_SFT, 0x0);

		/* Disable HS driver bias circuits */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON10,
				   RG_AUDHSPWRUP_IBIAS_VAUDP15_MASK_SFT, 0x0);
		/* Disable AUD_ZCD */
		zcd_enable(priv, false, DEVICE_RCV);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_adc_clk_gen_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol,
				int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		/* Enable audio ADC CLKGEN */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON24,
				   RG_RSTB_ENCODER_VA28_MASK_SFT,
				   0x1 << RG_RSTB_ENCODER_VA28_SFT);
		/* ADC CLK from CLKGEN (13MHz) */
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON6,
				   RG_AUDADCCLKSOURCE_MASK_SFT,
				   0x0 << RG_AUDADCCLKSOURCE_SFT);
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON6,
				   RG_AUDADCCLKSEL_MASK_SFT,
				   0x0 << RG_AUDADCCLKSEL_SFT);
		/* Enable LCLDO_ENC 1P8V */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
				   RG_LCLDO_ENC_EN_VA28_MASK_SFT,
				   0x1 << RG_LCLDO_ENC_EN_VA28_SFT);
		/* LCLDO_ENC remote sense */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
				   RG_LCLDO_ENC_REMOTE_SENSE_VA28_MASK_SFT,
				   0x1 << RG_LCLDO_ENC_REMOTE_SENSE_VA28_SFT);
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
				   RG_VA28REFGEN_EN_VA28_MASK_SFT,
				   0x1 << RG_VA28REFGEN_EN_VA28_SFT);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* LCLDO_ENC remote sense off */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
				   RG_LCLDO_ENC_REMOTE_SENSE_VA28_MASK_SFT, 0x0);
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
				   RG_VA28REFGEN_EN_VA28_MASK_SFT, 0x0);
		/* disable LCLDO_ENC 1P8V */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON26,
				   RG_LCLDO_ENC_EN_VA28_MASK_SFT, 0x0);
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON6,
				   RG_AUDADCCLKSOURCE_MASK_SFT, 0x0);
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON6,
				   RG_AUDADCCLKSEL_MASK_SFT, 0x0);
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON24,
				   RG_RSTB_ENCODER_VA28_MASK_SFT, 0x0);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_mic_bias_0_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol,
			       int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* ACC (AC coupled) microphone */
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON18,
				   0xff, 0x00);

		/* MISBIAS0 = 1P9V, no low power mode */
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON17,
				   RG_AUDMICBIAS0VREF_MASK_SFT,
				   MIC_BIAS_1P9 << RG_AUDMICBIAS0VREF_SFT);
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON17,
				   RG_AUDMICBIAS0LOWPEN_MASK_SFT, 0);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* Disable MICBIAS0, MISBIAS0 = 1P7V */
		regmap_write(priv->regmap, MT6369_AUDENC_ANA_CON17, 0x0);
		regmap_write(priv->regmap, MT6369_AUDENC_ANA_CON18, 0x0);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_mic_bias_1_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol,
			       int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* MISBIAS1 = 2P6V */
		regmap_write(priv->regmap, MT6369_AUDENC_ANA_CON20, 0x0);
		/* no low power mode */
		regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON19,
				   RG_AUDMICBIAS1LOWPEN_MASK_SFT, 0);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_mtkaif_tx_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol,
			      int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6369_mtkaif_tx_enable(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mt6369_mtkaif_tx_disable(priv);
		break;
	default:
		break;
	}

	return 0;
}

static void mt_adc_check_rc_tune(struct mt6369_priv *priv, const char *name,
				 unsigned int tune_reg, unsigned int pwr_reg,
				 unsigned int pwr_mask)
{
	unsigned int rc_tune = 0;

	usleep_range(500, 520);

	/* adc reset mechanism: redo the RC calibration if it railed */
	regmap_read(priv->regmap, tune_reg, &rc_tune);
	rc_tune &= 0x1f;
	if (rc_tune == 0x0 || rc_tune == 0x1f) {
		dev_dbg(priv->dev, "%s RC calibration railed (0x%x), resetting\n",
			name, rc_tune);
		regmap_update_bits(priv->regmap, pwr_reg, pwr_mask, 0);
		regmap_update_bits(priv->regmap, pwr_reg, pwr_mask, pwr_mask);
	}
	usleep_range(500, 520);
}

static int mt_adc_l_event(struct snd_soc_dapm_widget *w,
			  struct snd_kcontrol *kcontrol,
			  int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (event != SND_SOC_DAPM_POST_PMU)
		return 0;

	mt_adc_check_rc_tune(priv, "adc_l", MT6369_AUDENC_ANA_CON10,
			     MT6369_AUDENC_ANA_CON1, RG_AUDADCLPWRUP_MASK_SFT);
	/* Audio L preamplifier DCC precharge off */
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON0,
			   RG_AUDPREAMPLDCPRECHARGE_MASK_SFT, 0x0);
	return 0;
}

static int mt_adc_r_event(struct snd_soc_dapm_widget *w,
			  struct snd_kcontrol *kcontrol,
			  int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (event != SND_SOC_DAPM_POST_PMU)
		return 0;

	mt_adc_check_rc_tune(priv, "adc_r", MT6369_AUDENC_ANA_CON11,
			     MT6369_AUDENC_ANA_CON3, RG_AUDADCRPWRUP_MASK_SFT);
	/* Audio R preamplifier DCC precharge off */
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON2,
			   RG_AUDPREAMPRDCPRECHARGE_MASK_SFT, 0x0);
	return 0;
}

static int mt_pga_l_event(struct snd_soc_dapm_widget *w,
			  struct snd_kcontrol *kcontrol,
			  int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (event != SND_SOC_DAPM_POST_PMU)
		return 0;

	/* set mic pga gain */
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON1,
			   RG_AUDPREAMPLGAIN_MASK_SFT,
			   priv->ana_gain[AUDIO_ANALOG_VOLUME_MICAMP1] <<
			   RG_AUDPREAMPLGAIN_SFT);
	usleep_range(1000, 1050);
	return 0;
}

static int mt_pga_r_event(struct snd_soc_dapm_widget *w,
			  struct snd_kcontrol *kcontrol,
			  int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (event != SND_SOC_DAPM_POST_PMU)
		return 0;

	/* set mic pga gain */
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON3,
			   RG_AUDPREAMPRGAIN_MASK_SFT,
			   priv->ana_gain[AUDIO_ANALOG_VOLUME_MICAMP2] <<
			   RG_AUDPREAMPRGAIN_SFT);
	usleep_range(1000, 1050);
	return 0;
}

/* It is based on hw's control sequenece to add some delay when PMU/PMD */
static int mt_delay_250_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol,
			      int event)
{
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
	case SND_SOC_DAPM_PRE_PMD:
		usleep_range(250, 270);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_delay_100_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol,
			      int event)
{
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
	case SND_SOC_DAPM_PRE_PMD:
		usleep_range(100, 120);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_hp_mute_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol,
			    int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* Set HPR/HPL gain to -10dB */
		regmap_write(priv->regmap, MT6369_ZCD_CON3, DL_GAIN_N_10DB);
		regmap_write(priv->regmap, MT6369_ZCD_CON4, DL_GAIN_N_10DB);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* Set HPL/HPR gain to mute */
		regmap_write(priv->regmap, MT6369_ZCD_CON3, DL_GAIN_N_40DB);
		regmap_write(priv->regmap, MT6369_ZCD_CON4, DL_GAIN_N_40DB);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_esd_resist_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol,
			       int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* Reduce ESD resistance of AU_REFN */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON5,
				   RG_AUDREFN_DERES_EN_VAUDP15_MASK_SFT,
				   0x1 << RG_AUDREFN_DERES_EN_VAUDP15_SFT);
		usleep_range(250, 270);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* Increase ESD resistance of AU_REFN */
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON5,
				   RG_AUDREFN_DERES_EN_VAUDP15_MASK_SFT, 0x0);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_sdm_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol,
			int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* sdm audio fifo clock power on */
		regmap_update_bits(priv->regmap, MT6369_AFUNC_AUD_CON4,
				   0xfd, 0x06);
		/* scrambler clock on enable */
		regmap_write(priv->regmap, MT6369_AFUNC_AUD_CON1, 0xcb);
		regmap_write(priv->regmap, MT6369_AFUNC_AUD_CON0, 0xa1);
		/* sdm power on */
		regmap_update_bits(priv->regmap, MT6369_AFUNC_AUD_CON4,
				   0xfd, 0x03);
		/* sdm fifo enable */
		regmap_update_bits(priv->regmap, MT6369_AFUNC_AUD_CON4,
				   0xfd, 0x0b);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* DL scrambler disabling sequence */
		regmap_update_bits(priv->regmap, MT6369_AFUNC_AUD_CON4,
				   0xfd, 0x0);
		regmap_write(priv->regmap, MT6369_AFUNC_AUD_CON1, 0xcb);
		regmap_write(priv->regmap, MT6369_AFUNC_AUD_CON0, 0xa0);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_ncp_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol,
			int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6369_enable_ncp(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* Disable NCP */
		regmap_update_bits(priv->regmap, MT6369_AUDNCP_CLKDIV_CON3,
				   RG_DIVCKS_PWD_NCP_MASK_SFT,
				   0x1 << RG_DIVCKS_PWD_NCP_SFT);
		/* Turn off DA_600K_NCP_VA18 */
		regmap_update_bits(priv->regmap, MT6369_AUDNCP_CLKDIV_CON1,
				   RG_DIVCKS_ON_MASK_SFT, 0x0);
		break;
	default:
		break;
	}

	return 0;
}

static int mt_dl_gpio_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol,
			    int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6369_set_playback_gpio(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mt6369_reset_playback_gpio(priv);
		break;
	default:
		break;
	}
	return 0;
}

static int mt_ul_gpio_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol,
			    int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6369_set_capture_gpio(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mt6369_reset_capture_gpio(priv);
		break;
	default:
		break;
	}
	return 0;
}

/* controls */

/*
 * The analog gains are cached and written when the path powers up (the
 * power sequences ramp to them); a change while the output/PGA is on is
 * applied right away.  Reading back the hardware would not work: the gain
 * registers are parked at -40 dB while the output is off.
 */
static int mt6369_hp_vol_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	ucontrol->value.integer.value[0] = MT6369_HP_GAIN_MAX -
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL];
	ucontrol->value.integer.value[1] = MT6369_HP_GAIN_MAX -
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTR];
	return 0;
}

static int mt6369_hp_vol_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	long l = ucontrol->value.integer.value[0];
	long r = ucontrol->value.integer.value[1];
	int *gain = priv->ana_gain;
	int changed;

	if (l < 0 || l > MT6369_HP_GAIN_MAX || r < 0 || r > MT6369_HP_GAIN_MAX)
		return -EINVAL;

	changed = gain[AUDIO_ANALOG_VOLUME_HPOUTL] != MT6369_HP_GAIN_MAX - l ||
		  gain[AUDIO_ANALOG_VOLUME_HPOUTR] != MT6369_HP_GAIN_MAX - r;
	gain[AUDIO_ANALOG_VOLUME_HPOUTL] = MT6369_HP_GAIN_MAX - l;
	gain[AUDIO_ANALOG_VOLUME_HPOUTR] = MT6369_HP_GAIN_MAX - r;

	if (changed && priv->dev_counter[DEVICE_HP] > 0) {
		/* ZCD is on while the headphone driver runs */
		regmap_write(priv->regmap, MT6369_ZCD_CON3,
			     gain[AUDIO_ANALOG_VOLUME_HPOUTL]);
		regmap_write(priv->regmap, MT6369_ZCD_CON4,
			     gain[AUDIO_ANALOG_VOLUME_HPOUTR]);
	}

	return changed;
}

static int mt6369_hs_vol_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	ucontrol->value.integer.value[0] = MT6369_HP_GAIN_MAX -
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL];
	return 0;
}

static int mt6369_hs_vol_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	long v = ucontrol->value.integer.value[0];
	int *gain = &priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL];

	if (v < 0 || v > MT6369_HP_GAIN_MAX)
		return -EINVAL;

	if (*gain == MT6369_HP_GAIN_MAX - v)
		return 0;

	*gain = MT6369_HP_GAIN_MAX - v;
	if (priv->dev_counter[DEVICE_RCV] > 0)
		regmap_write(priv->regmap, MT6369_ZCD_CON5, *gain);

	return 1;
}

static int mt6369_pga_vol_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	int idx = mc->reg == MT6369_AUDENC_ANA_CON1 ?
		  AUDIO_ANALOG_VOLUME_MICAMP1 : AUDIO_ANALOG_VOLUME_MICAMP2;

	ucontrol->value.integer.value[0] = priv->ana_gain[idx];
	return 0;
}

static int mt6369_pga_vol_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	int idx = mc->reg == MT6369_AUDENC_ANA_CON1 ?
		  AUDIO_ANALOG_VOLUME_MICAMP1 : AUDIO_ANALOG_VOLUME_MICAMP2;
	long v = ucontrol->value.integer.value[0];

	if (v < 0 || v > mc->max)
		return -EINVAL;

	if (priv->ana_gain[idx] == v)
		return 0;

	priv->ana_gain[idx] = v;
	/* the PGA ignores the gain field while it is off */
	regmap_update_bits(priv->regmap, mc->reg,
			   RG_AUDPREAMPLGAIN_MASK << mc->shift, v << mc->shift);

	return 1;
}

static const DECLARE_TLV_DB_SCALE(playback_tlv, -1000, 100, 0);
static const DECLARE_TLV_DB_SCALE(capture_tlv, 0, 600, 0);

static const struct snd_kcontrol_new mt6369_snd_controls[] = {
	/* dl pga gain */
	SOC_DOUBLE_EXT_TLV("Headset Volume", SND_SOC_NOPM, 0, 8,
			   MT6369_HP_GAIN_MAX, 0,
			   mt6369_hp_vol_get, mt6369_hp_vol_put, playback_tlv),
	SOC_SINGLE_EXT_TLV("Handset Volume", SND_SOC_NOPM, 0,
			   MT6369_HP_GAIN_MAX, 0,
			   mt6369_hs_vol_get, mt6369_hs_vol_put, playback_tlv),

	/* ul pga gain */
	SOC_SINGLE_EXT_TLV("PGA1 Volume",
			   MT6369_AUDENC_ANA_CON1, RG_AUDPREAMPLGAIN_SFT,
			   MT6369_PGA_GAIN_MAX, 0,
			   mt6369_pga_vol_get, mt6369_pga_vol_put, capture_tlv),
	SOC_SINGLE_EXT_TLV("PGA2 Volume",
			   MT6369_AUDENC_ANA_CON3, RG_AUDPREAMPRGAIN_SFT,
			   MT6369_PGA_GAIN_MAX, 0,
			   mt6369_pga_vol_get, mt6369_pga_vol_put, capture_tlv),
};

/* HP MUX */
static const char *const hp_in_mux_map[] = {
	"Open", "Audio Playback",
};

static const unsigned int hp_in_mux_map_value[] = {
	HP_MUX_OPEN, HP_MUX_HP,
};

static SOC_VALUE_ENUM_SINGLE_DECL(hpl_in_mux_map_enum, SND_SOC_NOPM, 0,
				  HP_MUX_MASK, hp_in_mux_map,
				  hp_in_mux_map_value);

static const struct snd_kcontrol_new hpl_in_mux_control =
	SOC_DAPM_ENUM("HPL Select", hpl_in_mux_map_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(hpr_in_mux_map_enum, SND_SOC_NOPM, 0,
				  HP_MUX_MASK, hp_in_mux_map,
				  hp_in_mux_map_value);

static const struct snd_kcontrol_new hpr_in_mux_control =
	SOC_DAPM_ENUM("HPR Select", hpr_in_mux_map_enum);

/* RCV MUX */
static const char *const rcv_in_mux_map[] = {
	"Open", "Mute", "Voice Playback",
};

static const unsigned int rcv_in_mux_map_value[] = {
	RCV_MUX_OPEN, RCV_MUX_MUTE, RCV_MUX_VOICE_PLAYBACK,
};

static SOC_VALUE_ENUM_SINGLE_DECL(rcv_in_mux_map_enum, SND_SOC_NOPM, 0,
				  RCV_MUX_MASK, rcv_in_mux_map,
				  rcv_in_mux_map_value);

static const struct snd_kcontrol_new rcv_in_mux_control =
	SOC_DAPM_ENUM("RCV Select", rcv_in_mux_map_enum);

/* UL SRC MUX */
static const char *const ul_src_mux_map[] = {
	"AMIC",
};

static const unsigned int ul_src_mux_map_value[] = {
	UL_SRC_MUX_AMIC,
};

static SOC_VALUE_ENUM_SINGLE_DECL(ul_src_mux_map_enum, MT6369_AFE_UL_SRC_CON1,
				  UL_SDM_3_LEVEL_CTL_SFT,
				  UL_SDM_3_LEVEL_CTL_MASK,
				  ul_src_mux_map, ul_src_mux_map_value);

static const struct snd_kcontrol_new ul_src_mux_control =
	SOC_DAPM_ENUM("UL_SRC_MUX Select", ul_src_mux_map_enum);

/* MISO MUX */
static const char *const miso_mux_map[] = {
	"UL1_CH1", "UL1_CH2", "UL2_CH1", "UL2_CH2",
};

static const unsigned int miso_mux_map_value[] = {
	MISO_MUX_UL1_CH1, MISO_MUX_UL1_CH2,
	MISO_MUX_UL2_CH1, MISO_MUX_UL2_CH2,
};

static SOC_VALUE_ENUM_SINGLE_DECL(miso0_mux_map_enum,
				  MT6369_AFE_MTKAIF_MUX_CFG0,
				  RG_ADDA_CH1_SEL_SFT, RG_ADDA_CH1_SEL_MASK,
				  miso_mux_map, miso_mux_map_value);

static const struct snd_kcontrol_new miso0_mux_control =
	SOC_DAPM_ENUM("MISO0_MUX Select", miso0_mux_map_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(miso1_mux_map_enum,
				  MT6369_AFE_MTKAIF_MUX_CFG0,
				  RG_ADDA_CH2_SEL_SFT, RG_ADDA_CH2_SEL_MASK,
				  miso_mux_map, miso_mux_map_value);

static const struct snd_kcontrol_new miso1_mux_control =
	SOC_DAPM_ENUM("MISO1_MUX Select", miso1_mux_map_enum);

/* ADC L MUX */
static const char *const adc_left_mux_map[] = {
	"Idle", "AIN0", "Left Preamplifier", "Idle_1",
};

static const unsigned int adc_mux_map_value[] = {
	ADC_MUX_IDLE, ADC_MUX_AIN0, ADC_MUX_PREAMPLIFIER, ADC_MUX_IDLE1,
};

static SOC_VALUE_ENUM_SINGLE_DECL(adc_left_mux_map_enum,
				  MT6369_AUDENC_ANA_CON1,
				  RG_AUDADCLINPUTSEL_SFT,
				  RG_AUDADCLINPUTSEL_MASK,
				  adc_left_mux_map, adc_mux_map_value);

static const struct snd_kcontrol_new adc_left_mux_control =
	SOC_DAPM_ENUM("ADC L Select", adc_left_mux_map_enum);

/* ADC R MUX */
static const char *const adc_right_mux_map[] = {
	"Idle", "AIN0", "Right Preamplifier", "Idle_1",
};

static SOC_VALUE_ENUM_SINGLE_DECL(adc_right_mux_map_enum,
				  MT6369_AUDENC_ANA_CON3,
				  RG_AUDADCRINPUTSEL_SFT,
				  RG_AUDADCRINPUTSEL_MASK,
				  adc_right_mux_map, adc_mux_map_value);

static const struct snd_kcontrol_new adc_right_mux_control =
	SOC_DAPM_ENUM("ADC R Select", adc_right_mux_map_enum);

/* PGA L/R MUX */
static const char *const pga_mux_map[] = {
	"None", "AIN0", "AIN1", "AIN2",
};

static const unsigned int pga_mux_map_value[] = {
	PGA_MUX_NONE, PGA_MUX_AIN0, PGA_MUX_AIN1, PGA_MUX_AIN2,
};

static SOC_VALUE_ENUM_SINGLE_DECL(pga_left_mux_map_enum,
				  MT6369_AUDENC_ANA_CON0,
				  RG_AUDPREAMPLINPUTSEL_SFT,
				  RG_AUDPREAMPLINPUTSEL_MASK,
				  pga_mux_map, pga_mux_map_value);

static const struct snd_kcontrol_new pga_left_mux_control =
	SOC_DAPM_ENUM("PGA L Select", pga_left_mux_map_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(pga_right_mux_map_enum,
				  MT6369_AUDENC_ANA_CON2,
				  RG_AUDPREAMPRINPUTSEL_SFT,
				  RG_AUDPREAMPRINPUTSEL_MASK,
				  pga_mux_map, pga_mux_map_value);

static const struct snd_kcontrol_new pga_right_mux_control =
	SOC_DAPM_ENUM("PGA R Select", pga_right_mux_map_enum);

static int mt6369_clkbuf_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (!priv->clkbuf)
		return 0;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		regmap_update_bits(priv->clkbuf, MT6685_DCXO_EXTBUF5_CW0,
				   MT6685_XO_BBCK5_EN_M, MT6685_XO_BBCK5_EN_M);
		usleep_range(400, 420);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(priv->clkbuf, MT6685_DCXO_EXTBUF5_CW0,
				   MT6685_XO_BBCK5_EN_M, 0);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget mt6369_dapm_widgets[] = {
	SND_SOC_DAPM_SUPPLY_S("CLK_BUF", SUPPLY_SEQ_CLK_BUF, SND_SOC_NOPM, 0, 0,
			      mt6369_clkbuf_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	/* Global Supply */
	SND_SOC_DAPM_SUPPLY_S("AUDGLB", SUPPLY_SEQ_AUD_GLB,
			      MT6369_AUDDEC_ANA_CON24,
			      RG_AUDGLB_PWRDN_VA28_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("CLKSQ Audio", SUPPLY_SEQ_CLKSQ,
			      MT6369_AUDENC_ANA_CON12,
			      RG_CLKSQ_EN_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDNCP_CK", SUPPLY_SEQ_TOP_CK,
			      MT6369_AUD_TOP_CKPDN_CON0,
			      RG_AUDNCP_CK_PDN_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("ZCD13M_CK", SUPPLY_SEQ_TOP_CK,
			      MT6369_AUD_TOP_CKPDN_CON0,
			      RG_ZCD13M_CK_PDN_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUD_CK", SUPPLY_SEQ_TOP_CK_LAST,
			      MT6369_AUD_TOP_CKPDN_CON0,
			      RG_AUD_CK_PDN_SFT, 1, mt_delay_250_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY_S("AUDIF_CK", SUPPLY_SEQ_TOP_CK,
			      MT6369_AUD_TOP_CKPDN_CON0,
			      RG_AUDIF_CK_PDN_SFT, 1, NULL, 0),

	/* Digital Clock */
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_AFE_CTL", SUPPLY_SEQ_AUD_TOP_LAST,
			      MT6369_AUDIO_TOP_CON0,
			      PDN_AFE_CTL_SFT, 1,
			      mt_delay_250_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_DAC_CTL", SUPPLY_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0,
			      PDN_DAC_CTL_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_ADC_CTL", SUPPLY_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0,
			      PDN_ADC_CTL_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_ADDA6_ADC_CTL", SUPPLY_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0,
			      PDN_ADDA6_ADC_CTL_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_PWR_CLK", SUPPLY_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0,
			      PWR_CLK_DIS_CTL_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_PDN_RESERVED", SUPPLY_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0,
			      PDN_AFE_DL_PREDIST_CTL_SFT, 1, NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("SDM", SUPPLY_SEQ_DL_SDM,
			      SND_SOC_NOPM, 0, 0,
			      mt_sdm_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("SDM_FIFO_CLK", SUPPLY_SEQ_DL_SDM_FIFO_CLK,
			      MT6369_AFUNC_AUD_CON4,
			      CCI_AFIFO_CLK_PWDB_SFT, 0,
			      NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("NCP", SUPPLY_SEQ_DL_NCP,
			      SND_SOC_NOPM, 0, 0,
			      mt_ncp_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY("DL Digital Clock", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY("DL Digital Clock CH_1_2", SND_SOC_NOPM,
			    0, 0, NULL, 0),

	/* AFE ON */
	SND_SOC_DAPM_SUPPLY_S("AFE_ON", SUPPLY_SEQ_AFE,
			      MT6369_AFE_UL_DL_CON0, AFE_ON_SFT, 0,
			      NULL, 0),

	/* GPIO */
	SND_SOC_DAPM_SUPPLY_S("DL_GPIO", SUPPLY_SEQ_DL_GPIO,
			      SND_SOC_NOPM, 0, 0,
			      mt_dl_gpio_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("UL_GPIO", SUPPLY_SEQ_UL_GPIO,
			      SND_SOC_NOPM, 0, 0,
			      mt_ul_gpio_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* AIF Rx */
	SND_SOC_DAPM_AIF_IN("AIF_RX", "AIF1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_SUPPLY_S("AFE_DL_SRC", SUPPLY_SEQ_DL_SRC,
			      MT6369_AFE_DL_SRC2_CON0,
			      DL_2_SRC_ON_TMP_CTL_PRE_SFT, 0,
			      NULL, 0),

	/* DL Supply */
	SND_SOC_DAPM_SUPPLY("DL Power Supply", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("ESD_RESIST", SUPPLY_SEQ_DL_ESD_RESIST,
			      SND_SOC_NOPM, 0, 0,
			      mt_esd_resist_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("LDO_VA33REFGEN", SUPPLY_SEQ_DL_LDO_VA33REFGEN,
			      MT6369_AUDDEC_ANA_CON26,
			      RG_VA33REFGEN_EN_VA18_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("LCLDO", SUPPLY_SEQ_DL_LCLDO,
			      MT6369_AUDDEC_ANA_CON25,
			      RG_LCLDO_EN_VA18_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("LCLDO_REMOTE", SUPPLY_SEQ_DL_LCLDO_REMOTE_SENSE,
			      MT6369_AUDDEC_ANA_CON25,
			      RG_LCLDO_REMOTE_SENSE_VA18_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("HCLDO", SUPPLY_SEQ_DL_HCLDO,
			      MT6369_AUDDEC_ANA_CON25,
			      RG_HCLDO_EN_VA18_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("HCLDO_REMOTE", SUPPLY_SEQ_DL_HCLDO_REMOTE_SENSE,
			      MT6369_AUDDEC_ANA_CON25,
			      RG_HCLDO_REMOTE_SENSE_VA18_SFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("NV_REGULATOR", SUPPLY_SEQ_DL_NV,
			      MT6369_AUDDEC_ANA_CON27,
			      RG_NVREG_EN_VAUDP15_SFT, 0,
			      mt_delay_100_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY_S("IBIST", SUPPLY_SEQ_DL_IBIST,
			      MT6369_AUDDEC_ANA_CON22,
			      RG_AUDIBIASPWRDN_VAUDP15_SFT, 1, NULL, 0),

	/* DAC */
	SND_SOC_DAPM_DAC("DACL", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_DAC("DACR", NULL, SND_SOC_NOPM, 0, 0),

	/* Headphone */
	SND_SOC_DAPM_MUX_E("HPL Mux", SND_SOC_NOPM, 0, 0,
			   &hpl_in_mux_control,
			   mt_hp_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_MUX_E("HPR Mux", SND_SOC_NOPM, 0, 0,
			   &hpr_in_mux_control,
			   mt_hp_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_SUPPLY("HP_Supply", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("HP_MUTE", SUPPLY_SEQ_HP_MUTE,
			      SND_SOC_NOPM, 0, 0,
			      mt_hp_mute_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* Receiver */
	SND_SOC_DAPM_MUX_E("RCV Mux", SND_SOC_NOPM, 0, 0,
			   &rcv_in_mux_control,
			   mt_rcv_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	/* Outputs */
	SND_SOC_DAPM_OUTPUT("Receiver"),
	SND_SOC_DAPM_OUTPUT("Headphone L"),
	SND_SOC_DAPM_OUTPUT("Headphone R"),

	/* Uplinks */
	SND_SOC_DAPM_AIF_OUT("AIF1TX", "AIF1 Capture", 0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_SUPPLY_S("ADC_CLKGEN", SUPPLY_SEQ_ADC_CLKGEN,
			      SND_SOC_NOPM, 0, 0,
			      mt_adc_clk_gen_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_SUPPLY("AIFTX_Supply", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("MTKAIF_TX", SUPPLY_SEQ_UL_MTKAIF,
			      SND_SOC_NOPM, 0, 0,
			      mt_mtkaif_tx_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("UL_SRC", SUPPLY_SEQ_UL_SRC,
			      MT6369_AFE_UL_SRC_CON1,
			      UL_SRC_ON_TMP_CTL_SFT, 0,
			      NULL, 0),

	SND_SOC_DAPM_MUX("MISO0_MUX", SND_SOC_NOPM, 0, 0, &miso0_mux_control),
	SND_SOC_DAPM_MUX("MISO1_MUX", SND_SOC_NOPM, 0, 0, &miso1_mux_control),
	SND_SOC_DAPM_MUX("UL_SRC_MUX", SND_SOC_NOPM, 0, 0,
			 &ul_src_mux_control),

	SND_SOC_DAPM_MUX("ADC_L_Mux", SND_SOC_NOPM, 0, 0,
			 &adc_left_mux_control),
	SND_SOC_DAPM_MUX("ADC_R_Mux", SND_SOC_NOPM, 0, 0,
			 &adc_right_mux_control),

	SND_SOC_DAPM_ADC("ADC_L", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_ADC("ADC_R", NULL, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_SUPPLY_S("ADC_L_EN", SUPPLY_SEQ_UL_ADC,
			      MT6369_AUDENC_ANA_CON1,
			      RG_AUDADCLPWRUP_SFT, 0,
			      mt_adc_l_event,
			      SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY_S("ADC_R_EN", SUPPLY_SEQ_UL_ADC,
			      MT6369_AUDENC_ANA_CON3,
			      RG_AUDADCRPWRUP_SFT, 0,
			      mt_adc_r_event,
			      SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MUX("PGA_L_Mux", SND_SOC_NOPM, 0, 0,
			 &pga_left_mux_control),
	SND_SOC_DAPM_MUX("PGA_R_Mux", SND_SOC_NOPM, 0, 0,
			 &pga_right_mux_control),

	SND_SOC_DAPM_PGA("PGA_L", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_PGA("PGA_R", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("PGA_L_EN", SUPPLY_SEQ_UL_PGA,
			      MT6369_AUDENC_ANA_CON0,
			      RG_AUDPREAMPLON_SFT, 0,
			      mt_pga_l_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY_S("PGA_R_EN", SUPPLY_SEQ_UL_PGA,
			      MT6369_AUDENC_ANA_CON2,
			      RG_AUDPREAMPRON_SFT, 0,
			      mt_pga_r_event, SND_SOC_DAPM_POST_PMU),

	/* UL input */
	SND_SOC_DAPM_INPUT("AIN0"),
	SND_SOC_DAPM_INPUT("AIN1"),
	SND_SOC_DAPM_INPUT("AIN2"),

	/* mic bias */
	SND_SOC_DAPM_SUPPLY_S("MIC_BIAS_0", SUPPLY_SEQ_MIC_BIAS,
			      MT6369_AUDENC_ANA_CON17,
			      RG_AUDPWDBMICBIAS0_SFT, 0,
			      mt_mic_bias_0_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("MIC_BIAS_1", SUPPLY_SEQ_MIC_BIAS,
			      MT6369_AUDENC_ANA_CON19,
			      RG_AUDPWDBMICBIAS1_SFT, 0,
			      mt_mic_bias_1_event,
			      SND_SOC_DAPM_PRE_PMU),
};

static const struct snd_soc_dapm_route mt6369_dapm_routes[] = {
	/* Capture */
	{"AIFTX_Supply", NULL, "CLK_BUF"},
	{"AIFTX_Supply", NULL, "AUDGLB"},
	{"AIFTX_Supply", NULL, "CLKSQ Audio"},
	{"AIFTX_Supply", NULL, "AUD_CK"},
	{"AIFTX_Supply", NULL, "AUDIF_CK"},
	{"AIFTX_Supply", NULL, "AUDIO_TOP_AFE_CTL"},
	{"AIFTX_Supply", NULL, "AUDIO_TOP_PWR_CLK"},
	{"AIFTX_Supply", NULL, "AUDIO_TOP_PDN_RESERVED"},
	/*
	 * *_ADC_CTL should enable only if UL_SRC in use,
	 * but dm ck may be needed even UL_SRC_x not in use
	 */
	{"AIFTX_Supply", NULL, "AUDIO_TOP_ADC_CTL"},
	{"AIFTX_Supply", NULL, "AUDIO_TOP_ADDA6_ADC_CTL"},
	{"AIFTX_Supply", NULL, "AFE_ON"},

	/* ul ch 12 */
	{"AIF1TX", NULL, "MISO0_MUX"},
	{"AIF1TX", NULL, "MISO1_MUX"},
	{"AIF1TX", NULL, "AIFTX_Supply"},
	{"AIF1TX", NULL, "MTKAIF_TX"},
	{"AIF1TX", NULL, "UL_GPIO"},

	{"MISO0_MUX", "UL1_CH1", "UL_SRC_MUX"},
	{"MISO0_MUX", "UL1_CH2", "UL_SRC_MUX"},
	{"MISO1_MUX", "UL1_CH1", "UL_SRC_MUX"},
	{"MISO1_MUX", "UL1_CH2", "UL_SRC_MUX"},

	{"UL_SRC_MUX", "AMIC", "ADC_L"},
	{"UL_SRC_MUX", "AMIC", "ADC_R"},
	{"UL_SRC_MUX", NULL, "UL_SRC"},

	/* adc */
	{"ADC_L", NULL, "ADC_L_Mux"},
	{"ADC_L", NULL, "ADC_CLKGEN"},
	{"ADC_L", NULL, "ADC_L_EN"},
	{"ADC_R", NULL, "ADC_R_Mux"},
	{"ADC_R", NULL, "ADC_CLKGEN"},
	{"ADC_R", NULL, "ADC_R_EN"},
	/*
	 * amic fifo ch1/2 clk from ADC_L,
	 * enable ADC_L even use ADC_R only
	 */
	{"ADC_R", NULL, "ADC_L_EN"},

	{"ADC_L_Mux", "Left Preamplifier", "PGA_L"},
	{"ADC_R_Mux", "Right Preamplifier", "PGA_R"},

	{"PGA_L", NULL, "PGA_L_Mux"},
	{"PGA_L", NULL, "PGA_L_EN"},
	{"PGA_R", NULL, "PGA_R_Mux"},
	{"PGA_R", NULL, "PGA_R_EN"},

	{"PGA_L_Mux", "AIN0", "AIN0"},
	{"PGA_L_Mux", "AIN1", "AIN1"},
	{"PGA_L_Mux", "AIN2", "AIN2"},

	{"PGA_R_Mux", "AIN0", "AIN0"},
	{"PGA_R_Mux", "AIN2", "AIN2"},

	{"AIN0", NULL, "MIC_BIAS_0"},
	{"AIN1", NULL, "MIC_BIAS_1"},
	{"AIN2", NULL, "MIC_BIAS_0"},

	/* DL Supply */
	{"DL Power Supply", NULL, "CLK_BUF"},
	{"DL Power Supply", NULL, "AUDGLB"},
	{"DL Power Supply", NULL, "CLKSQ Audio"},
	{"DL Power Supply", NULL, "AUDNCP_CK"},
	{"DL Power Supply", NULL, "ZCD13M_CK"},
	{"DL Power Supply", NULL, "AUD_CK"},
	{"DL Power Supply", NULL, "AUDIF_CK"},
	{"DL Power Supply", NULL, "ESD_RESIST"},
	{"DL Power Supply", NULL, "LDO_VA33REFGEN"},
	{"DL Power Supply", NULL, "LCLDO"},
	{"DL Power Supply", NULL, "LCLDO_REMOTE"},
	{"DL Power Supply", NULL, "HCLDO"},
	{"DL Power Supply", NULL, "HCLDO_REMOTE"},
	{"DL Power Supply", NULL, "NV_REGULATOR"},
	{"DL Power Supply", NULL, "IBIST"},

	/* DL Digital Supply */
	{"DL Digital Clock", NULL, "AUDIO_TOP_AFE_CTL"},
	{"DL Digital Clock", NULL, "AUDIO_TOP_DAC_CTL"},
	{"DL Digital Clock", NULL, "AUDIO_TOP_PWR_CLK"},
	{"DL Digital Clock", NULL, "AUDIO_TOP_PDN_RESERVED"},
	{"DL Digital Clock", NULL, "SDM_FIFO_CLK"},
	{"DL Digital Clock", NULL, "NCP"},
	{"DL Digital Clock", NULL, "AFE_ON"},
	{"DL Digital Clock", NULL, "AFE_DL_SRC"},

	{"DL Digital Clock CH_1_2", NULL, "DL Digital Clock"},
	{"DL Digital Clock CH_1_2", NULL, "SDM"},

	{"AIF_RX", NULL, "DL Digital Clock CH_1_2"},
	{"AIF_RX", NULL, "DL_GPIO"},

	/* DL Path */
	{"DACL", NULL, "AIF_RX"},
	{"DACL", NULL, "DL Power Supply"},
	{"DACR", NULL, "AIF_RX"},
	{"DACR", NULL, "DL Power Supply"},

	/* Headphone Path */
	{"HP_Supply", NULL, "HP_MUTE"},
	{"HPL Mux", NULL, "HP_Supply"},
	{"HPR Mux", NULL, "HP_Supply"},

	{"HPL Mux", "Audio Playback", "DACL"},
	{"HPR Mux", "Audio Playback", "DACR"},

	{"Headphone L", NULL, "HPL Mux"},
	{"Headphone R", NULL, "HPR Mux"},

	/* Receiver Path */
	{"RCV Mux", "Voice Playback", "DACL"},
	{"Receiver", NULL, "RCV Mux"},
};

#define MT6369_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			SNDRV_PCM_FMTBIT_S24_LE |\
			SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mt6369_dai_driver[] = {
	{
		.id = MT6369_AIF_1,
		.name = "mt6369-snd-codec-aif1",
		.playback = {
			.stream_name = "AIF1 Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_48000,
			.formats = MT6369_FORMATS,
		},
		.capture = {
			.stream_name = "AIF1 Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000 |
				 SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_32000 |
				 SNDRV_PCM_RATE_48000,
			.formats = MT6369_FORMATS,
		},
	},
};

static void mt6369_codec_init_reg(struct mt6369_priv *priv)
{
	/* audio clk source from internal dcxo */
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON12,
			   RG_CLKSQ_IN_SEL_TEST_MASK_SFT, 0x0);

	/* Disable HeadphoneL/HeadphoneR short circuit protection */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON1,
			   RG_AUDHPLSCDISABLE_VAUDP15_MASK_SFT,
			   0x1 << RG_AUDHPLSCDISABLE_VAUDP15_SFT);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON1,
			   RG_AUDHPRSCDISABLE_VAUDP15_MASK_SFT,
			   0x1 << RG_AUDHPRSCDISABLE_VAUDP15_SFT);
	/* Disable voice short circuit protection */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON10,
			   RG_AUDHSSCDISABLE_VAUDP15_MASK_SFT,
			   0x1 << RG_AUDHSSCDISABLE_VAUDP15_SFT);
	/* disable LO buffer left short circuit protection */
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON12,
			   RG_AUDLOLSCDISABLE_VAUDP15_MASK_SFT,
			   0x1 << RG_AUDLOLSCDISABLE_VAUDP15_SFT);
	/* Set HP_EINT trigger level to 2.0v */
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON23,
			   RG_EINTCOMPVTH_MASK_SFT, 0x2 << RG_EINTCOMPVTH_SFT);

	/* set gpio */
	mt6369_set_gpio_smt(priv);
	mt6369_set_gpio_driving(priv);
	mt6369_reset_playback_gpio(priv);
	mt6369_reset_capture_gpio(priv);

	/* hp gain ctl: ZCD (not NLE) */
	regmap_update_bits(priv->regmap, MT6369_AFE_DL_NLE_CFG,
			   NLE_LCH_HPGAIN_SEL_MASK_SFT, 0);
	regmap_update_bits(priv->regmap, MT6369_AFE_DL_NLE_CFG,
			   NLE_RCH_HPGAIN_SEL_MASK_SFT, 0);

	/* Disable AUD_ZCD */
	zcd_enable(priv, false, DEVICE_HP);
}

static int mt6369_codec_probe(struct snd_soc_component *cmpnt)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	snd_soc_component_init_regmap(cmpnt, priv->regmap);

	mt6369_codec_init_reg(priv);

	return 0;
}

static void mt6369_codec_remove(struct snd_soc_component *cmpnt)
{
	snd_soc_component_exit_regmap(cmpnt);
}

static const struct snd_soc_component_driver mt6369_soc_component_driver = {
	.name = "mtk-codec-mt6369",
	.probe = mt6369_codec_probe,
	.remove = mt6369_codec_remove,
	.controls = mt6369_snd_controls,
	.num_controls = ARRAY_SIZE(mt6369_snd_controls),
	.dapm_widgets = mt6369_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6369_dapm_widgets),
	.dapm_routes = mt6369_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6369_dapm_routes),
	.endianness = 1,
};

/*
 * The 26 MHz audio clock comes from the MT6685 clock buffer XO_BBCK5:
 * "mediatek,clkbuf-pmic" points at the MT6685 SPMI device, whose driver
 * (rtc-mt6685) owns the regmap.  A device link makes sure that this driver
 * is unbound before that one.
 */
static int mt6369_get_clkbuf(struct mt6369_priv *priv)
{
	struct device_node *np;
	struct spmi_device *sdev;
	struct device_link *link;

	np = of_parse_phandle(priv->dev->of_node, "mediatek,clkbuf-pmic", 0);
	if (!np)
		return 0;

	sdev = spmi_find_device_by_of_node(np);
	of_node_put(np);
	if (!sdev)
		return -EPROBE_DEFER;

	priv->clkbuf = dev_get_regmap(&sdev->dev, NULL);
	if (!priv->clkbuf) {
		put_device(&sdev->dev);
		return dev_err_probe(priv->dev, -EPROBE_DEFER,
				     "clock buffer PMIC regmap not ready\n");
	}

	link = device_link_add(priv->dev, &sdev->dev,
			       DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&sdev->dev);
	if (!link)
		return dev_err_probe(priv->dev, -EINVAL,
				     "failed to link to the clock buffer PMIC\n");

	/* put buffer 5 under register control (EN_M) */
	return regmap_update_bits(priv->clkbuf, MT6685_DCXO_EXTBUF5_CW0,
				  MT6685_XO_BBCK5_MODE_MASK, 0);
}

static int mt6369_platform_driver_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6369_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;

	/* the MT6369 SPMI device (our parent) owns the PMIC regmap */
	if (!dev->parent)
		return -ENODEV;
	priv->regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "no PMIC regmap\n");

	dev_set_drvdata(dev, priv);

	ret = mt6369_get_clkbuf(priv);
	if (ret)
		return ret;

	priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL] = DL_GAIN_N_10DB;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTR] = DL_GAIN_N_10DB;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL] = DL_GAIN_N_10DB;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_MICAMP1] = 2;	/* 12 dB */
	priv->ana_gain[AUDIO_ANALOG_VOLUME_MICAMP2] = 2;

	return devm_snd_soc_register_component(dev,
					       &mt6369_soc_component_driver,
					       mt6369_dai_driver,
					       ARRAY_SIZE(mt6369_dai_driver));
}

static const struct of_device_id mt6369_of_match[] = {
	{ .compatible = "mediatek,mt6369-sound", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6369_of_match);

static struct platform_driver mt6369_platform_driver = {
	.driver = {
		.name = "mt6369-sound",
		.of_match_table = mt6369_of_match,
	},
	.probe = mt6369_platform_driver_probe,
};
module_platform_driver(mt6369_platform_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6369 ALSA SoC codec driver");
MODULE_LICENSE("GPL");
