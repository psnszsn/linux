/* SPDX-License-Identifier: GPL-2.0 */
/*
 * mt6369.h  --  MediaTek MT6369 PMIC audio codec
 *
 * Only the registers and fields used by the driver are listed; offsets and
 * bit fields are taken from MediaTek's downstream mt6369.h.
 *
 * Copyright (C) 2021 MediaTek Inc.
 */

#ifndef _MT6369_H_
#define _MT6369_H_

struct snd_soc_component;

/* registers (16-bit address, 8-bit data) */
#define MT6369_SMT_CON2                      0x23
#define MT6369_SMT_CON3                      0x24
#define MT6369_DRV_CON3                      0x2a
#define MT6369_DRV_CON4                      0x2b
#define MT6369_DRV_CON5                      0x2c
#define MT6369_DRV_CON6                      0x2d
#define MT6369_GPIO_DIR1                     0x8b
#define MT6369_GPIO_MODE4                    0xc7
#define MT6369_GPIO_MODE4_SET                0xc8
#define MT6369_GPIO_MODE4_CLR                0xc9
#define MT6369_GPIO_MODE5_SET                0xcb
#define MT6369_GPIO_MODE5_CLR                0xcc
#define MT6369_GPIO_MODE6_SET                0xce
#define MT6369_GPIO_MODE6_CLR                0xcf
#define MT6369_GPIO_MODE7_SET                0xd1
#define MT6369_GPIO_MODE7_CLR                0xd2
#define MT6369_AUD_TOP_CKPDN_CON0            0x230c
#define MT6369_AFE_UL_DL_CON0                0x2388
#define MT6369_AFE_DL_SRC2_CON0              0x2389
#define MT6369_AFE_UL_SRC_CON1               0x238b
#define MT6369_AUDIO_TOP_CON0                0x238f
#define MT6369_AFUNC_AUD_CON0                0x2392
#define MT6369_AFUNC_AUD_CON1                0x2393
#define MT6369_AFUNC_AUD_CON4                0x2396
#define MT6369_AFE_ADDA_MTKAIF_CFG0          0x23bc
#define MT6369_AFE_ADDA_MTKAIF_CFG1          0x23bd
#define MT6369_AUDIO_DIG_CFG0                0x23d0
#define MT6369_AUDIO_DIG_CFG1                0x23d1
#define MT6369_AUDIO_DIG_CFG2                0x23d2
#define MT6369_AFE_AUD_PAD_TOP               0x23d3
#define MT6369_AFE_DL_NLE_CFG                0x23d7
#define MT6369_AFE_MTKAIF_MUX_CFG0           0x23de
#define MT6369_AUDNCP_CLKDIV_CON0            0x248d
#define MT6369_AUDNCP_CLKDIV_CON1            0x248e
#define MT6369_AUDNCP_CLKDIV_CON2            0x248f
#define MT6369_AUDNCP_CLKDIV_CON3            0x2490
#define MT6369_AUDNCP_CLKDIV_CON4            0x2491
#define MT6369_AUDENC_ANA_CON0               0x2508
#define MT6369_AUDENC_ANA_CON1               0x2509
#define MT6369_AUDENC_ANA_CON2               0x250a
#define MT6369_AUDENC_ANA_CON3               0x250b
#define MT6369_AUDENC_ANA_CON6               0x250e
#define MT6369_AUDENC_ANA_CON10              0x2512
#define MT6369_AUDENC_ANA_CON11              0x2513
#define MT6369_AUDENC_ANA_CON12              0x2514
#define MT6369_AUDENC_ANA_CON17              0x2519
#define MT6369_AUDENC_ANA_CON18              0x251a
#define MT6369_AUDENC_ANA_CON19              0x251b
#define MT6369_AUDENC_ANA_CON20              0x251c
#define MT6369_AUDENC_ANA_CON23              0x251f
#define MT6369_AUDDEC_ANA_CON0               0x2588
#define MT6369_AUDDEC_ANA_CON1               0x2589
#define MT6369_AUDDEC_ANA_CON2               0x258a
#define MT6369_AUDDEC_ANA_CON3               0x258b
#define MT6369_AUDDEC_ANA_CON4               0x258c
#define MT6369_AUDDEC_ANA_CON5               0x258d
#define MT6369_AUDDEC_ANA_CON8               0x2590
#define MT6369_AUDDEC_ANA_CON10              0x2592
#define MT6369_AUDDEC_ANA_CON12              0x2594
#define MT6369_AUDDEC_ANA_CON16              0x2598
#define MT6369_AUDDEC_ANA_CON17              0x2599
#define MT6369_AUDDEC_ANA_CON18              0x259a
#define MT6369_AUDDEC_ANA_CON19              0x259b
#define MT6369_AUDDEC_ANA_CON20              0x259c
#define MT6369_AUDDEC_ANA_CON21              0x259d
#define MT6369_AUDDEC_ANA_CON22              0x259e
#define MT6369_AUDDEC_ANA_CON23              0x259f
#define MT6369_AUDDEC_ANA_CON24              0x25a0
#define MT6369_AUDDEC_ANA_CON25              0x25a1
#define MT6369_AUDDEC_ANA_CON26              0x25a2
#define MT6369_AUDDEC_ANA_CON27              0x25a3
#define MT6369_ZCD_CON0                      0x2608
#define MT6369_ZCD_CON3                      0x260b
#define MT6369_ZCD_CON4                      0x260c
#define MT6369_ZCD_CON5                      0x260d

/* AUD_TOP_CKPDN_CON0 */
#define RG_AUDNCP_CK_PDN_SFT                         6
#define RG_ZCD13M_CK_PDN_SFT                         5
#define RG_AUDIF_CK_PDN_SFT                          2
#define RG_AUD_CK_PDN_SFT                            1

/* AFE_UL_DL_CON0 */
#define AFE_ON_SFT                                   0

/* AFE_DL_SRC2_CON0 */
#define DL_2_SRC_ON_TMP_CTL_PRE_SFT                  0

/* AFE_UL_SRC_CON1 */
#define UL_SDM_3_LEVEL_CTL_SFT                       1
#define UL_SDM_3_LEVEL_CTL_MASK                      0x1
#define UL_SRC_ON_TMP_CTL_SFT                        0

/* AUDIO_TOP_CON0 */
#define PDN_AFE_CTL_SFT                              7
#define PDN_DAC_CTL_SFT                              6
#define PDN_ADC_CTL_SFT                              5
#define PDN_ADDA6_ADC_CTL_SFT                        4
#define PWR_CLK_DIS_CTL_SFT                          2
#define PDN_AFE_DL_PREDIST_CTL_SFT                   0

/* AFUNC_AUD_CON4 */
#define CCI_AFIFO_CLK_PWDB_SFT                       1

/* AUDIO_DIG_CFG0 */
#define RG_AUD_PAD_TOP_PHASE_MODE_SFT                0
#define RG_AUD_PAD_TOP_PHASE_MODE_MASK_SFT           (0x7f << 0)

/* AUDIO_DIG_CFG1 */
#define RG_AUD_PAD_TOP_PHASE_MODE2_SFT               0
#define RG_AUD_PAD_TOP_PHASE_MODE2_MASK_SFT          (0x7f << 0)

/* AUDIO_DIG_CFG2 */
#define RG_AUD_PAD_TOP_PHASE_MODE3_SFT               0
#define RG_AUD_PAD_TOP_PHASE_MODE3_MASK_SFT          (0x7f << 0)

/* AFE_DL_NLE_CFG */
#define NLE_RCH_HPGAIN_SEL_MASK_SFT                  (0x1 << 5)
#define NLE_LCH_HPGAIN_SEL_MASK_SFT                  (0x1 << 2)

/* AFE_MTKAIF_MUX_CFG0 */
#define RG_ADDA_CH2_SEL_SFT                          2
#define RG_ADDA_CH2_SEL_MASK                         0x3
#define RG_ADDA_CH1_SEL_SFT                          0
#define RG_ADDA_CH1_SEL_MASK                         0x3

/* AUDNCP_CLKDIV_CON0 */
#define RG_DIVCKS_CHG_SFT                            0
#define RG_DIVCKS_CHG_MASK_SFT                       (0x1 << 0)

/* AUDNCP_CLKDIV_CON1 */
#define RG_DIVCKS_ON_SFT                             0
#define RG_DIVCKS_ON_MASK_SFT                        (0x1 << 0)

/* AUDNCP_CLKDIV_CON3 */
#define RG_DIVCKS_PWD_NCP_SFT                        0
#define RG_DIVCKS_PWD_NCP_MASK_SFT                   (0x1 << 0)

/* AUDNCP_CLKDIV_CON4 */
#define RG_DIVCKS_PWD_NCP_ST_SEL_SFT                 0
#define RG_DIVCKS_PWD_NCP_ST_SEL_MASK_SFT            (0x3 << 0)

/* AUDENC_ANA_CON0 */
#define RG_AUDPREAMPLON_SFT                          0
#define RG_AUDPREAMPLDCPRECHARGE_MASK_SFT            (0x1 << 2)
#define RG_AUDPREAMPLINPUTSEL_SFT                    6
#define RG_AUDPREAMPLINPUTSEL_MASK                   0x3

/* AUDENC_ANA_CON1 */
#define RG_AUDPREAMPLGAIN_SFT                        0
#define RG_AUDPREAMPLGAIN_MASK                       0x7
#define RG_AUDPREAMPLGAIN_MASK_SFT                   (0x7 << 0)
#define RG_AUDADCLPWRUP_SFT                          4
#define RG_AUDADCLPWRUP_MASK_SFT                     (0x1 << 4)
#define RG_AUDADCLINPUTSEL_SFT                       5
#define RG_AUDADCLINPUTSEL_MASK                      0x3

/* AUDENC_ANA_CON2 */
#define RG_AUDPREAMPRON_SFT                          0
#define RG_AUDPREAMPRDCPRECHARGE_MASK_SFT            (0x1 << 2)
#define RG_AUDPREAMPRINPUTSEL_SFT                    6
#define RG_AUDPREAMPRINPUTSEL_MASK                   0x3

/* AUDENC_ANA_CON3 */
#define RG_AUDPREAMPRGAIN_SFT                        0
#define RG_AUDPREAMPRGAIN_MASK_SFT                   (0x7 << 0)
#define RG_AUDADCRPWRUP_SFT                          4
#define RG_AUDADCRPWRUP_MASK_SFT                     (0x1 << 4)
#define RG_AUDADCRINPUTSEL_SFT                       5
#define RG_AUDADCRINPUTSEL_MASK                      0x3

/* AUDENC_ANA_CON6 */
#define RG_AUDADCCLKSEL_SFT                          1
#define RG_AUDADCCLKSEL_MASK_SFT                     (0x1 << 1)
#define RG_AUDADCCLKSOURCE_SFT                       2
#define RG_AUDADCCLKSOURCE_MASK_SFT                  (0x3 << 2)

/* AUDENC_ANA_CON12 */
#define RG_CLKSQ_EN_SFT                              0
#define RG_CLKSQ_IN_SEL_TEST_MASK_SFT                (0x1 << 1)

/* AUDENC_ANA_CON17 */
#define RG_AUDPWDBMICBIAS0_SFT                       0
#define RG_AUDMICBIAS0LOWPEN_MASK_SFT                (0x1 << 2)
#define RG_AUDMICBIAS0VREF_SFT                       4
#define RG_AUDMICBIAS0VREF_MASK_SFT                  (0x7 << 4)

/* AUDENC_ANA_CON19 */
#define RG_AUDPWDBMICBIAS1_SFT                       0
#define RG_AUDMICBIAS1LOWPEN_MASK_SFT                (0x1 << 2)

/* AUDENC_ANA_CON23 */
#define RG_EINTCOMPVTH_SFT                           4
#define RG_EINTCOMPVTH_MASK_SFT                      (0xf << 4)

/* AUDDEC_ANA_CON0 */
#define RG_AUDDACLPWRUP_VAUDP15_MASK_SFT             (0x1 << 0)
#define RG_AUD_DAC_PWL_UP_VA28_MASK_SFT              (0x1 << 3)

/* AUDDEC_ANA_CON1 */
#define RG_AUDHPLMUXINPUTSEL_VAUDP15_SFT             0
#define RG_AUDHPLMUXINPUTSEL_VAUDP15_MASK_SFT        (0x3 << 0)
#define RG_AUDHPRMUXINPUTSEL_VAUDP15_SFT             2
#define RG_AUDHPRMUXINPUTSEL_VAUDP15_MASK_SFT        (0x3 << 2)
#define RG_AUDHPLSCDISABLE_VAUDP15_SFT               4
#define RG_AUDHPLSCDISABLE_VAUDP15_MASK_SFT          (0x1 << 4)
#define RG_AUDHPRSCDISABLE_VAUDP15_SFT               5
#define RG_AUDHPRSCDISABLE_VAUDP15_MASK_SFT          (0x1 << 5)

/* AUDDEC_ANA_CON3 */
#define RG_HPLOUTSTGCTRL_VAUDP15_SFT                 0
#define RG_HPLOUTSTGCTRL_VAUDP15_MASK_SFT            (0x7 << 0)
#define RG_HPROUTSTGCTRL_VAUDP15_SFT                 4
#define RG_HPROUTSTGCTRL_VAUDP15_MASK_SFT            (0x7 << 4)

/* AUDDEC_ANA_CON5 */
#define RG_AUDREFN_DERES_EN_VAUDP15_SFT              0
#define RG_AUDREFN_DERES_EN_VAUDP15_MASK_SFT         (0x1 << 0)

/* AUDDEC_ANA_CON10 */
#define RG_AUDHSPWRUP_VAUDP15_MASK_SFT               (0x1 << 0)
#define RG_AUDHSPWRUP_IBIAS_VAUDP15_MASK_SFT         (0x1 << 1)
#define RG_AUDHSMUXINPUTSEL_VAUDP15_SFT              2
#define RG_AUDHSMUXINPUTSEL_VAUDP15_MASK_SFT         (0x3 << 2)
#define RG_AUDHSSCDISABLE_VAUDP15_SFT                4
#define RG_AUDHSSCDISABLE_VAUDP15_MASK_SFT           (0x1 << 4)

/* AUDDEC_ANA_CON12 */
#define RG_AUDLOLSCDISABLE_VAUDP15_SFT               4
#define RG_AUDLOLSCDISABLE_VAUDP15_MASK_SFT          (0x1 << 4)

/* AUDDEC_ANA_CON20 */
#define RG_AUDZCDMUXSEL_VAUDP15_SFT                  0
#define RG_AUDZCDMUXSEL_VAUDP15_MASK_SFT             (0x7 << 0)

/* AUDDEC_ANA_CON21 */
#define RG_AUDBIASADJ_0_HP_VAUDP15_SFT               0
#define RG_AUDBIASADJ_0_HS_VAUDP15_SFT               4

/* AUDDEC_ANA_CON22 */
#define RG_AUDIBIASPWRDN_VAUDP15_SFT                 4
#define RG_AUDIBIASPWRDN_VAUDP15_MASK_SFT            (0x1 << 4)

/* AUDDEC_ANA_CON23 */
#define RG_AUDBIASADJ_1_VAUDP15_SFT                  0

/* AUDDEC_ANA_CON24 */
#define RG_RSTB_DECODER_VA28_SFT                     0
#define RG_RSTB_DECODER_VA28_MASK_SFT                (0x1 << 0)
#define RG_AUDGLB_PWRDN_VA28_SFT                     4
#define RG_RSTB_ENCODER_VA28_SFT                     5
#define RG_RSTB_ENCODER_VA28_MASK_SFT                (0x1 << 5)

/* AUDDEC_ANA_CON25 */
#define RG_HCLDO_EN_VA18_SFT                         0
#define RG_HCLDO_REMOTE_SENSE_VA18_SFT               2
#define RG_LCLDO_EN_VA18_SFT                         4
#define RG_LCLDO_REMOTE_SENSE_VA18_SFT               6

/* AUDDEC_ANA_CON26 */
#define RG_LCLDO_ENC_EN_VA28_SFT                     0
#define RG_LCLDO_ENC_EN_VA28_MASK_SFT                (0x1 << 0)
#define RG_LCLDO_ENC_REMOTE_SENSE_VA28_SFT           2
#define RG_LCLDO_ENC_REMOTE_SENSE_VA28_MASK_SFT      (0x1 << 2)
#define RG_VA33REFGEN_EN_VA18_SFT                    4
#define RG_VA33REFGEN_EN_VA18_MASK_SFT               (0x1 << 4)
#define RG_VA28REFGEN_EN_VA28_SFT                    5
#define RG_VA28REFGEN_EN_VA28_MASK_SFT               (0x1 << 5)

/* AUDDEC_ANA_CON27 */
#define RG_NVREG_EN_VAUDP15_SFT                      0
#define RG_NVREG_EN_VAUDP15_MASK_SFT                 (0x1 << 0)

/* ZCD_CON0 */
#define RG_AUDZCDENABLE_SFT                          0
#define RG_AUDZCDENABLE_MASK_SFT                     (0x1 << 0)
#define RG_AUDZCDGAINSTEPTIME_SFT                    1
#define RG_AUDZCDGAINSTEPTIME_MASK_SFT               (0x7 << 1)
#define RG_AUDZCDGAINSTEPSIZE_SFT                    4
#define RG_AUDZCDGAINSTEPSIZE_MASK_SFT               (0x3 << 4)
#define RG_AUDZCDTIMEOUTMODESEL_SFT                  6
#define RG_AUDZCDTIMEOUTMODESEL_MASK_SFT             (0x1 << 6)

enum {
	MT6369_MTKAIF_PROTOCOL_1 = 0,
	MT6369_MTKAIF_PROTOCOL_2,
	MT6369_MTKAIF_PROTOCOL_2_CLK_P2,
};

int mt6369_set_mtkaif_protocol(struct snd_soc_component *cmpnt,
			       int mtkaif_protocol);
void mt6369_set_mtkaif_calibration_phase(struct snd_soc_component *cmpnt,
					 int phase_1, int phase_2, int phase_3);

#endif /* _MT6369_H_ */
