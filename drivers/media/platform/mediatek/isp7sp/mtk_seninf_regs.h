/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek ISP 7sp (MT6878) SENINF / CSI RX registers used by mtk_seninf.c.
 *
 * Taken from the register headers of the MediaTek GPL isp7sp driver
 * (github.com/NothingOSS/android_kernel_modules_nothing_mt6878,
 * mtkcam/camsys/isp7sp/cam: mtk_cam-seninf-*.h); names kept, only the used subset.
 */
#ifndef __MTK_SENINF_REGS_H__
#define __MTK_SENINF_REGS_H__

#include <linux/bits.h>

#define AFIFO_DUMMY_VALID_DESKEW_EN                      BIT(30)
#define AFIFO_DUMMY_VALID_GAP_NUM                        GENMASK(29, 24)
#define CAM_MUX_PCSR_NEXT_SRC_SEL                        GENMASK(22, 16)
#define CDPHY_RX_ANA_0                                   0x0000
#define CDPHY_RX_ANA_1                                   0x0004
#define CDPHY_RX_ANA_14                                  0x0038
#define CDPHY_RX_ANA_2                                   0x0008
#define CDPHY_RX_ANA_3                                   0x000c
#define CDPHY_RX_ANA_4                                   0x0010
#define CDPHY_RX_ANA_5                                   0x0014
#define CDPHY_RX_ANA_6                                   0x0018
#define CDPHY_RX_ANA_7                                   0x001c
#define CDPHY_RX_ANA_8                                   0x0020
#define CDPHY_RX_ANA_SETTING_0                           0x00f0
#define CDPHY_RX_ANA_SETTING_1                           0x00f4
#define CDPHY_RX_ASYM_AFIFO_CTRL_0                       0x0100
#define CPHY_FSM_FLUSH_CTRL                              0x0204
#define CPHY_RX_CAL_ALP_CTRL                             0x0130
#define CPHY_RX_CTRL                                     0x0000
#define CPHY_RX_DETECT_CTRL_POST                         0x0018
#define CPHY_RX_IRQ_CLR                                  0x00f4
#define CPHY_RX_IRQ_EN                                   0x00f0
#define CPHY_RX_TR0_LPRX_EN                              BIT(0)
#define CPHY_RX_TR1_LPRX_EN                              BIT(1)
#define CPHY_RX_TR2_LPRX_EN                              BIT(2)
#define CPHY_RX_TR3_LPRX_EN                              BIT(3)
#define CPHY_TRIO0_VALID_PIPE_EN                         BIT(0)
#define CPHY_TRIO1_VALID_PIPE_EN                         BIT(1)
#define CPHY_TRIO2_VALID_PIPE_EN                         BIT(2)
#define CPHY_VALID_PIPE_EN                               0x0168
#define CSI2_LANE0_EN                                    BIT(0)
#define CSI2_LANE1_EN                                    BIT(1)
#define CSI2_LANE2_EN                                    BIT(2)
#define CSI2_LANE3_EN                                    BIT(3)
#define CSIRX_MAC_CSI2_DBG_CTRL                          0x00e0
#define CSIRX_MAC_CSI2_DT0                               0x0104
#define CSIRX_MAC_CSI2_EN                                0x0000
#define CSIRX_MAC_CSI2_FORCEDT0                          0x0110
#define CSIRX_MAC_CSI2_HDR_MODE_0                        0x0008
#define CSIRX_MAC_CSI2_IRQ_EN                            0x00c0
#define CSIRX_MAC_CSI2_IRQ_G1_EN                         0x00b8
#define CSIRX_MAC_CSI2_OPT                               0x0004
#define CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL                 0x0010
#define CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL2                0x0014
#define CSIRX_MAC_CSI2_SIZE_CHK_CTRL0                    0x0300
#define CSIRX_MAC_CSI2_SIZE_CHK_CTRL1                    0x0310
#define CSIRX_MAC_CSI2_SIZE_CHK_CTRL2                    0x0320
#define CSIRX_MAC_CSI2_SIZE_CHK_CTRL3                    0x0330
#define CSIRX_MAC_CSI2_SIZE_CHK_CTRL4                    0x0340
#define CSIRX_MAC_CSI2_SPARE                             0x00f8
#define CSIRX_MAC_TOP_CTRL                               0x0000
#define CSIRX_MAC_TOP_PHY_CTRL_CSI0                      0x0040
#define CSI_DPHY_LN0_FLUSH_EN                            BIT(0)
#define CSI_DPHY_LN1_FLUSH_EN                            BIT(1)
#define CSI_DPHY_LN2_FLUSH_EN                            BIT(2)
#define CSI_DPHY_LN3_FLUSH_EN                            BIT(3)
#define CSR_ASYNC_FIFO_GATING_SEL                        GENMASK(7, 4)
#define DPHY_DPHYV21_CTRL                                0x0180
#define DPHY_RX_CK_DATA_MUX_EN                           BIT(31)
#define DPHY_RX_CLOCK_LANE0_HS_PARAMETER                 0x0010
#define DPHY_RX_CLOCK_LANE1_HS_PARAMETER                 0x0014
#define DPHY_RX_DATA_LANE0_HS_PARAMETER                  0x0020
#define DPHY_RX_DATA_LANE1_HS_PARAMETER                  0x0024
#define DPHY_RX_DATA_LANE2_HS_PARAMETER                  0x0028
#define DPHY_RX_DATA_LANE3_HS_PARAMETER                  0x002c
#define DPHY_RX_DESKEW_CTRL                              0x0050
#define DPHY_RX_DESKEW_L0_DELAY_EN                       BIT(0)
#define DPHY_RX_DESKEW_LANE0_CTRL                        0x0060
#define DPHY_RX_DESKEW_LANE1_CTRL                        0x0064
#define DPHY_RX_DESKEW_LANE2_CTRL                        0x0068
#define DPHY_RX_DESKEW_LANE3_CTRL                        0x006c
#define DPHY_RX_HS_RX_EN_SW                              0x0008
#define DPHY_RX_IRQ_EN                                   0x0094
#define DPHY_RX_LANE_EN                                  0x0000
#define DPHY_RX_LANE_SELECT                              0x0004
#define DPHY_RX_LC0_EN                                   BIT(0)
#define DPHY_RX_LC1_EN                                   BIT(1)
#define DPHY_RX_LD0_EN                                   BIT(8)
#define DPHY_RX_LD1_EN                                   BIT(9)
#define DPHY_RX_LD2_EN                                   BIT(10)
#define DPHY_RX_LD3_EN                                   BIT(11)
#define DPHY_RX_SPARE0                                   0x00f0
#define L0_AFIFO_FLUSH_EN                                BIT(0)
#define L1_AFIFO_FLUSH_EN                                BIT(8)
#define L2_AFIFO_FLUSH_EN                                BIT(16)
#define PHY_SENINF_MUX0_CPHY_EN                          BIT(1)
#define PHY_SENINF_MUX0_DPHY_EN                          BIT(0)
#define RG_8PIX_SHARE_16PIX_DATA                         BIT(16)
#define RG_AFIFO_DUMMY_VALID_EN                          BIT(2)
#define RG_AFIFO_DUMMY_VALID_NUM                         GENMASK(23, 20)
#define RG_AFIFO_DUMMY_VALID_PREPARE_NUM                 GENMASK(19, 16)
#define RG_CDPHY_RX_LD0_TRIO0_HS_PREPARE_EN              BIT(28)
#define RG_CDPHY_RX_LD0_TRIO0_HS_PREPARE_PARAMETER       GENMASK(7, 0)
#define RG_CDPHY_RX_LD0_TRIO0_HS_SETTLE_PARAMETER        GENMASK(25, 18)
#define RG_CDPHY_RX_LD0_TRIO0_HS_TRAIL_EN                BIT(29)
#define RG_CDPHY_RX_LD0_TRIO0_HS_TRAIL_PARAMETER         GENMASK(17, 8)
#define RG_CPHY_ALP_EN                                   BIT(1)
#define RG_CPHY_RX_DATA_VALID_POST_EN                    BIT(4)
#define RG_CSI0_ASYNC_OPTION                             GENMASK(7, 4)
#define RG_CSI0_BG_ALP_RX_VTH_SEL                        GENMASK(30, 28)
#define RG_CSI0_BG_ALP_RX_VTL_SEL                        GENMASK(26, 24)
#define RG_CSI0_BG_CORE_EN                               BIT(0)
#define RG_CSI0_BG_LPF_EN                                BIT(1)
#define RG_CSI0_BG_LPRX_VTH_SEL                          GENMASK(6, 4)
#define RG_CSI0_BG_LPRX_VTL_SEL                          GENMASK(2, 0)
#define RG_CSI0_BG_VREF_SEL                              GENMASK(11, 8)
#define RG_CSI0_CDPHY_EQ_BW                              GENMASK(1, 0)
#define RG_CSI0_CDPHY_EQ_DES_VREF_SEL                    GENMASK(18, 16)
#define RG_CSI0_CDPHY_EQ_DG0_EN                          BIT(4)
#define RG_CSI0_CDPHY_EQ_IS                              GENMASK(3, 2)
#define RG_CSI0_CDPHY_EQ_OS_IS                           BIT(8)
#define RG_CSI0_CDPHY_EQ_SR0                             GENMASK(11, 8)
#define RG_CSI0_CPHY_EN                                  BIT(20)
#define RG_CSI0_CPHY_T0_CDR_AB_WIDTH                     GENMASK(4, 0)
#define RG_CSI0_CPHY_T0_CDR_BC_WIDTH                     GENMASK(12, 8)
#define RG_CSI0_CPHY_T0_CDR_CA_WIDTH                     GENMASK(20, 16)
#define RG_CSI0_CPHY_T0_CDR_CK_DELAY                     GENMASK(28, 24)
#define RG_CSI0_CPHY_T0_CDR_FIRST_EDGE_EN                BIT(21)
#define RG_CSI0_CPHY_T0_CDR_SELF_CAL_EN                  BIT(16)
#define RG_CSI0_CPHY_T0_HSMODE_EN                        BIT(6)
#define RG_CSI0_CPHY_T1_CDR_AB_WIDTH                     GENMASK(4, 0)
#define RG_CSI0_CPHY_T1_CDR_BC_WIDTH                     GENMASK(12, 8)
#define RG_CSI0_CPHY_T1_CDR_CA_WIDTH                     GENMASK(20, 16)
#define RG_CSI0_CPHY_T1_CDR_CK_DELAY                     GENMASK(28, 24)
#define RG_CSI0_CPHY_T1_CDR_FIRST_EDGE_EN                BIT(22)
#define RG_CSI0_CPHY_T1_CDR_SELF_CAL_EN                  BIT(17)
#define RG_CSI0_CPHY_T1_HSMODE_EN                        BIT(7)
#define RG_CSI0_DPHY_L0_CKMODE_EN                        BIT(12)
#define RG_CSI0_DPHY_L0_CKSEL                            BIT(8)
#define RG_CSI0_DPHY_L1_CKMODE_EN                        BIT(13)
#define RG_CSI0_DPHY_L1_CKSEL                            BIT(9)
#define RG_CSI0_DPHY_L2_CKMODE_EN                        BIT(14)
#define RG_CSI0_DPHY_L2_CKSEL                            BIT(10)
#define RG_CSI0_EQ_DES_VREF_SEL                          GENMASK(25, 20)
#define RG_CSI0_L0N_T0B_HSRT_CODE                        GENMASK(12, 8)
#define RG_CSI0_L0P_T0A_HSRT_CODE                        GENMASK(4, 0)
#define RG_CSI0_L0_T0AB_EQ_OS_CAL_EN                     BIT(16)
#define RG_CSI0_L1N_T1A_HSRT_CODE                        GENMASK(12, 8)
#define RG_CSI0_L1P_T0C_HSRT_CODE                        GENMASK(4, 0)
#define RG_CSI0_L1_T1AB_EQ_OS_CAL_EN                     BIT(17)
#define RG_CSI0_L2N_T1C_HSRT_CODE                        GENMASK(12, 8)
#define RG_CSI0_L2P_T1B_HSRT_CODE                        GENMASK(4, 0)
#define RG_CSI0_L2_T1BC_EQ_OS_CAL_EN                     BIT(18)
#define RG_CSI0_LDO_LP_EN                                BIT(24)
#define RG_CSI0_RESERVE                                  GENMASK(15, 0)
#define RG_CSI0_ULPS_IGNORE_EN                           BIT(30)
#define RG_CSI0_XX_T0BC_EQ_OS_CAL_EN                     BIT(19)
#define RG_CSI0_XX_T0CA_EQ_OS_CAL_EN                     BIT(20)
#define RG_CSI0_XX_T1CA_EQ_OS_CAL_EN                     BIT(21)
#define RG_CSI2_8_16_PIXEL_SEL                           BIT(16)
#define RG_CSI2_B2P_EN                                   BIT(2)
#define RG_CSI2_CH0_S0_GRP_EN                            BIT(8)
#define RG_CSI2_CH1_S0_GRP_EN                            BIT(8)
#define RG_CSI2_CPHY_SEL                                 BIT(0)
#define RG_CSI2_DBG_PACKET_CNT_EN                        BIT(17)
#define RG_CSI2_DESKEW_BYPASS                            BIT(24)
#define RG_CSI2_DESKEW_FIFO_OVERFLOW_L0_IRQ_EN           BIT(0)
#define RG_CSI2_DESKEW_FIFO_OVERFLOW_L1_IRQ_EN           BIT(1)
#define RG_CSI2_DESKEW_FIFO_OVERFLOW_L2_IRQ_EN           BIT(2)
#define RG_CSI2_DESKEW_FIFO_OVERFLOW_L3_IRQ_EN           BIT(3)
#define RG_CSI2_ECC_EN                                   BIT(1)
#define RG_CSI2_HEADER_LEN                               GENMASK(10, 8)
#define RG_CSI2_HEADER_MODE                              GENMASK(7, 0)
#define RG_CSI2_IMG_PACKET_EN                            BIT(4)
#define RG_CSI2_MULTI_FRAME_VLD_EN                       BIT(7)
#define RG_CSI2_RAW10_DT                                 GENMASK(5, 0)
#define RG_CSI2_RAW12_DT                                 GENMASK(13, 8)
#define RG_CSI2_RAW14_DT                                 GENMASK(21, 16)
#define RG_CSI2_RAW16_DT                                 GENMASK(29, 24)
#define RG_CSI2_RESYNC_CYCLE_CNT                         GENMASK(4, 0)
#define RG_CSI2_RESYNC_CYCLE_CNT_OPT                     BIT(8)
#define RG_CSI2_RESYNC_DMY_CNT                           GENMASK(31, 28)
#define RG_CSI2_RESYNC_DMY_CYCLE                         GENMASK(27, 16)
#define RG_CSI2_RESYNC_DMY_EN                            GENMASK(15, 12)
#define RG_CSI2_RESYNC_LRTE_EN                           BIT(11)
#define RG_CSI2_S0_DT_INTERLEAVE_MODE                    GENMASK(5, 4)
#define RG_CSI2_S0_DT_SEL                                GENMASK(21, 16)
#define RG_CSI2_S0_VC_INTERLEAVE_EN                      BIT(0)
#define RG_CSI2_S0_VC_SEL                                GENMASK(12, 8)
#define RG_CSI2_SPARE_0                                  GENMASK(7, 0)
#define RG_CSI2_SPEC_V2P0_SEL                            BIT(5)
#define RG_CSI2_SYNC_INIT_DESKEW_EN                      BIT(25)
#define RG_CSI2_VS_OUTPUT_LEN_SEL                        BIT(9)
#define RG_CSI2_VS_OUTPUT_MODE                           BIT(8)
#define RG_DPHY_PHY_PN_SWAP_EN                           GENMASK(17, 12)
#define RG_DPHY_RX_DESKEW_EN                             BIT(8)
#define RG_DPHY_RX_LC0_HS_PREPARE_EN                     BIT(28)
#define RG_DPHY_RX_LC0_HS_PREPARE_PARAMETER              GENMASK(7, 0)
#define RG_DPHY_RX_LC0_HS_SETTLE_PARAMETER               GENMASK(23, 16)
#define RG_DPHY_RX_LC0_SEL                               GENMASK(2, 0)
#define RG_DPHY_RX_LC1_HS_PREPARE_EN                     BIT(28)
#define RG_DPHY_RX_LC1_HS_PREPARE_PARAMETER              GENMASK(7, 0)
#define RG_DPHY_RX_LC1_HS_SETTLE_PARAMETER               GENMASK(23, 16)
#define RG_DPHY_RX_LC1_SEL                               GENMASK(6, 4)
#define RG_DPHY_RX_LD0_SEL                               GENMASK(10, 8)
#define RG_DPHY_RX_LD1_SEL                               GENMASK(14, 12)
#define RG_DPHY_RX_LD2_SEL                               GENMASK(18, 16)
#define RG_DPHY_RX_LD3_SEL                               GENMASK(22, 20)
#define RG_DPHY_RX_SYNC_METH_SEL                         BIT(3)
#define RG_PHY_SENINF_MUX0_CPHY_MODE                     GENMASK(9, 8)
#define RG_RAW8_PIXEL_DOUBLE                             BIT(19)
#define RG_SENINF_CAM_MUX_GCSR_DYN_PAGE_SEL              BIT(7)
#define RG_SENINF_CAM_MUX_PCSR_CHK_EN                    BIT(15)
#define RG_SENINF_CAM_MUX_PCSR_CHK_PIX_MODE              GENMASK(10, 8)
#define RG_SENINF_CAM_MUX_PCSR_DT_SEL                    GENMASK(13, 8)
#define RG_SENINF_CAM_MUX_PCSR_DT_SEL_EN                 BIT(15)
#define RG_SENINF_CAM_MUX_PCSR_EN                        BIT(7)
#define RG_SENINF_CAM_MUX_PCSR_EXP_HSIZE                 GENMASK(15, 0)
#define RG_SENINF_CAM_MUX_PCSR_EXP_VSIZE                 GENMASK(31, 16)
#define RG_SENINF_CAM_MUX_PCSR_SRC_SEL                   GENMASK(6, 0)
#define RG_SENINF_CAM_MUX_PCSR_TAG_VC_DT_PAGE_SEL        GENMASK(26, 24)
#define RG_SENINF_CAM_MUX_PCSR_VC_SEL                    GENMASK(4, 0)
#define RG_SENINF_CAM_MUX_PCSR_VC_SEL_EN                 BIT(7)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_0                GENMASK(5, 0)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_0_EN             BIT(7)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_1                GENMASK(13, 8)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_1_EN             BIT(15)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_2                GENMASK(21, 16)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_2_EN             BIT(23)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_3                GENMASK(29, 24)
#define RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_3_EN             BIT(31)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_0                GENMASK(4, 0)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_0_EN             BIT(7)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_1                GENMASK(12, 8)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_1_EN             BIT(15)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_2                GENMASK(20, 16)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_2_EN             BIT(23)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_3                GENMASK(28, 24)
#define RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_3_EN             BIT(31)
#define RG_SENINF_CSI2_EN                                BIT(0)
#define RG_SENINF_MUX5_SRC_SEL                           GENMASK(4, 0)
#define RG_SENINF_MUX_HSYNC_POL                          BIT(16)
#define RG_SENINF_MUX_PIX_MODE_SEL                       GENMASK(10, 8)
#define RG_SENINF_MUX_SRC_SEL                            GENMASK(3, 0)
#define RG_SENINF_MUX_VSYNC_POL                          BIT(17)
#define RG_SENINF_MUX_VS_SPLIT_EN                        BIT(3)
#define RG_SPLIT_EN                                      BIT(3)
#define RO_SENINF_CAM_MUX_PCSR_HSIZE_ERR_IRQ             BIT(0)
#define RO_SENINF_CAM_MUX_PCSR_VSIZE_ERR_IRQ             BIT(1)
#define RO_SENINF_CAM_MUX_PCSR_VSYNC_IRQ                 BIT(8)
#define SENINF_CAM_MUX_GCSR_DYN_CTRL                     0x0004
#define SENINF_CAM_MUX_PCSR_CHK_CTL                      0x0014
#define SENINF_CAM_MUX_PCSR_CTRL                         0x0000
#define SENINF_CAM_MUX_PCSR_IRQ_STATUS                   0x000c
#define SENINF_CAM_MUX_PCSR_OPT                          0x0004
#define SENINF_CAM_MUX_PCSR_TAG_DT_SEL                   0x0024
#define SENINF_CAM_MUX_PCSR_TAG_VC_SEL                   0x0020
#define SENINF_CSI2_CH0_CTRL                             0x0060
#define SENINF_CSI2_CH1_CTRL                             0x0064
#define SENINF_CSI2_CTRL                                 0x0010
#define SENINF_CSI2_EN                                   0x0000
#define SENINF_CSI2_S0_DI_CTRL                           0x0020
#define SENINF_CSI2_SW_RST                               BIT(4)
#define SENINF_CTRL                                      0x0000
#define SENINF_EN                                        BIT(0)
#define SENINF_MUX_CTRL_0                                0x0000
#define SENINF_MUX_CTRL_1                                0x0004
#define SENINF_MUX_EN                                    BIT(0)
#define SENINF_MUX_OPT                                   0x0008
#define SENINF_MUX_SW_RST                                BIT(2)
#define SENINF_TOP_CTRL2                                 0x0004
#define SENINF_TOP_MUX_CTRL_0                            0x0010
#define SENINF_TOP_MUX_CTRL_1                            0x0014
#define SENINF_TOP_SW_RST                                BIT(0)

#endif /* __MTK_SENINF_REGS_H__ */
