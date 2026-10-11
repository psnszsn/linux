/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 apmixedsys PLL handover interface
 */
#ifndef __SOC_MEDIATEK_MT6878_APMIXEDSYS_H
#define __SOC_MEDIATEK_MT6878_APMIXEDSYS_H

#include <linux/kconfig.h>

#if IS_BUILTIN(CONFIG_COMMON_CLK_MT6878)
/* UFSPLL: idempotent hold (PLL on and locked) and release by the UFS host */
int mt6878_ufspll_hold(void);
void mt6878_ufspll_release(void);
#else
static inline int mt6878_ufspll_hold(void)
{
	return 0;
}

static inline void mt6878_ufspll_release(void)
{
}
#endif

#endif /* __SOC_MEDIATEK_MT6878_APMIXEDSYS_H */
