/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 CCCI modem: DPMAIF data path
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#ifndef __MTK_CCCI_DPMAIF_H__
#define __MTK_CCCI_DPMAIF_H__

#include <linux/types.h>

struct mtk_ccci;
struct mtk_dpmaif;

struct mtk_dpmaif *ccci_dpmaif_init(struct mtk_ccci *ccci);
void ccci_dpmaif_exit(struct mtk_dpmaif *dp);
int ccci_dpmaif_start(struct mtk_dpmaif *dp);
void ccci_dpmaif_ready(struct mtk_dpmaif *dp, bool ready);
int ccci_dpmaif_remap(struct mtk_dpmaif *dp, u32 net_if, u32 lhif_q);
int ccci_dpmaif_quiesce(struct mtk_dpmaif *dp);
void ccci_dpmaif_stop(struct mtk_dpmaif *dp);
int ccci_dpmaif_suspend(struct mtk_dpmaif *dp);
void ccci_dpmaif_suspend_noirq(struct mtk_dpmaif *dp);
void ccci_dpmaif_resume_noirq(struct mtk_dpmaif *dp);
void ccci_dpmaif_resume(struct mtk_dpmaif *dp);

#endif /* __MTK_CCCI_DPMAIF_H__ */
