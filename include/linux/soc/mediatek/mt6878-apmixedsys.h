/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 apmixedsys PLL handover interface
 */
#ifndef __SOC_MEDIATEK_MT6878_APMIXEDSYS_H
#define __SOC_MEDIATEK_MT6878_APMIXEDSYS_H

#include <linux/errno.h>
#include <linux/kconfig.h>

#if IS_BUILTIN(CONFIG_COMMON_CLK_MT6878)
/* UFSPLL: idempotent hold (PLL on and locked) and release by the UFS host */
int mt6878_ufspll_hold(void);
void mt6878_ufspll_release(void);

/*
 * UNIVPLL across s2idle: release drops the AP votes from prepare_late and
 * returns 0, or -EBUSY if another consumer still needs the PLL (the hold is
 * then kept). Restore takes the hold back in restore_early, also after a
 * failed release.
 */
int mt6878_univpll_sleep_release(void);
int mt6878_univpll_sleep_restore(void);
#else
static inline int mt6878_ufspll_hold(void)
{
	return 0;
}

static inline void mt6878_ufspll_release(void)
{
}

static inline int mt6878_univpll_sleep_release(void)
{
	return -EOPNOTSUPP;
}

static inline int mt6878_univpll_sleep_restore(void)
{
	return 0;
}
#endif

#endif /* __SOC_MEDIATEK_MT6878_APMIXEDSYS_H */
