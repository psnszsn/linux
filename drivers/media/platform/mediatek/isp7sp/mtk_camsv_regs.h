/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek ISP 7sp (MT6878) CAMSV registers used by mtk_camsv.c.
 *
 * Taken from the register headers of the MediaTek GPL isp7sp driver
 * (github.com/NothingOSS/android_kernel_modules_nothing_mt6878,
 * mtkcam/camsys/isp7sp/cam: mtk_cam-sv-regs.h); names kept, only the used subset.
 */
#ifndef __MTK_CAMSV_REGS_H__
#define __MTK_CAMSV_REGS_H__

#include <linux/bits.h>

#define CAMSVCENTRAL_ERR_CTL_GRAB_ERR_EN                 BIT(5)
#define CAMSVCENTRAL_FBC0_TAG1_FBC_EN_TAG1               BIT(15)
#define CAMSVCENTRAL_FBC0_TAG1_FBC_SUB_EN_TAG1           BIT(14)
#define CAMSVCENTRAL_FBC0_TAG1_RCNT_INC_TAG1             BIT(7)
#define CAMSVCENTRAL_FBC1_TAG1_DROP_CNT_TAG1             GENMASK(31, 25)
#define CAMSVCENTRAL_FBC1_TAG1_FBC_CNT_TAG1              GENMASK(19, 16)
#define CAMSVCENTRAL_FBC1_TAG1_RCNT_TAG1                 GENMASK(7, 0)
#define CAMSVCENTRAL_FBC1_TAG1_WCNT_TAG1                 GENMASK(15, 8)
#define CAMSVCENTRAL_FORMAT_TAG1_FMT_TAG1                GENMASK(3, 0)
#define CAMSVCENTRAL_FORMAT_TAG1_UFE_EN_TAG1             BIT(26)
#define CAMSVCENTRAL_FORMAT_TAG1_UNPACK_MODE_TAG1        BIT(4)
#define CAMSVCENTRAL_MODULE_DB_CAM_DB_EN                 BIT(30)
#define CAMSVCENTRAL_PATH_CFG_SYNC_VF_EN_DB_LOAD_DIS     BIT(8)
#define CAMSVCENTRAL_SEN_MODE_CAM_SUB_EN                 BIT(16)
#define CAMSVCENTRAL_SEN_MODE_CMOS_EN                    BIT(0)
#define CAMSVCENTRAL_SEN_MODE_DOWN_SAMPLE_EN             BIT(19)
#define CAMSVCENTRAL_SEN_MODE_SOF_SUB_EN                 BIT(18)
#define CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF                BIT(11)
#define CAMSVCENTRAL_SEN_MODE_VS_SUB_EN                  BIT(17)
#define CAMSVCENTRAL_SUB_PERIOD_DOWN_SAMPLE_PERIOD       GENMASK(23, 16)
#define CAMSVCENTRAL_SUB_PERIOD_SOF_PERIOD               GENMASK(15, 8)
#define CAMSVCENTRAL_SUB_PERIOD_VS_PERIOD                GENMASK(7, 0)
#define CAMSVCENTRAL_TIME_STAMP_CTL_TIME_STP_EN          BIT(1)
#define CAMSVCENTRAL_VF_CON_SINGLE_MODE                  BIT(1)
#define CAMSVCENTRAL_VF_CON_VFDATA_EN                    BIT(0)
#define CAMSVCQ_CQ_EN_CAMSVCQ_CQ_RESET                   BIT(16)
#define CAMSVCQ_CQ_SUB_EN_CAMSVCQ_CQ_SUB_RESET           BIT(16)
#define CAMSVDMATOP_WDMA_BASIC_IMG1_STRIDE_IMG1          GENMASK(31, 16)
#define REG_CAMSVCENTRAL_DCM_DIS                         0x007c
#define REG_CAMSVCENTRAL_DMA_EN_IMG                      0x0040
#define REG_CAMSVCENTRAL_DONE_STATUS                     0x0348
#define REG_CAMSVCENTRAL_DONE_STATUS_EN                  0x0344
#define REG_CAMSVCENTRAL_ERR_CTL                         0x0170
#define REG_CAMSVCENTRAL_ERR_STATUS                      0x0350
#define REG_CAMSVCENTRAL_ERR_STATUS_EN                   0x034c
#define REG_CAMSVCENTRAL_FBC0_TAG1                       0x0540
#define REG_CAMSVCENTRAL_FBC1_TAG1                       0x0544
#define REG_CAMSVCENTRAL_FH_SPARE_TAG_1                  0x057c
#define REG_CAMSVCENTRAL_FIRST_TAG                       0x01cc
#define REG_CAMSVCENTRAL_FORMAT_TAG1                     0x0554
#define REG_CAMSVCENTRAL_GRAB_LIN_TAG1                   0x054c
#define REG_CAMSVCENTRAL_GRAB_PXL_TAG1                   0x0548
#define REG_CAMSVCENTRAL_GROUP_TAG0                      0x01b8
#define REG_CAMSVCENTRAL_MODULE_DB                       0x01b4
#define REG_CAMSVCENTRAL_PATH_CFG                        0x014c
#define REG_CAMSVCENTRAL_SEN_MODE                        0x0140
#define REG_CAMSVCENTRAL_SOF_STATUS_EN                   0x035c
#define REG_CAMSVCENTRAL_SUB_PERIOD                      0x0144
#define REG_CAMSVCENTRAL_SW_CTL                          0x01d0
#define REG_CAMSVCENTRAL_TIME_STAMP_CTL                  0x018c
#define REG_CAMSVCENTRAL_VF_CON                          0x0148
#define REG_CAMSVCQTOP_SW_RST_CTL                        0x0010
#define REG_CAMSVCQ_CQ_EN                                0x0100
#define REG_CAMSVCQ_CQ_SUB_EN                            0x0130
#define REG_CAMSVDMATOP_CON1_IMG                         0x0000
#define REG_CAMSVDMATOP_CON2_IMG                         0x0004
#define REG_CAMSVDMATOP_CON3_IMG                         0x0008
#define REG_CAMSVDMATOP_CON4_IMG                         0x000c
#define REG_CAMSVDMATOP_SW_RST_CTL                       0x0020
#define REG_CAMSVDMATOP_WDMA_BASE_ADDR_IMG1              0x0200
#define REG_CAMSVDMATOP_WDMA_BASE_ADDR_MSB_IMG1          0x0204
#define REG_CAMSVDMATOP_WDMA_BASIC_IMG1                  0x0210
#define REG_CAMSVSTG1_EN_CTRL                            0x0c00
#define REG_CAMSVSTG1_INIT_MODE_CTRL                     0x0c04
#define REG_CAMSV_M1_CQI_ORIRDMA_CON0                    0x0520
#define REG_CAMSV_M2_CQI_ORIRDMA_CON0                    0x05a0
#define REG_E_CAMSVCENTRAL_DCIF_SEL                      0x01d8
#define REG_E_CAMSVCENTRAL_DCIF_SET                      0x01d4

#endif /* __MTK_CAMSV_REGS_H__ */
