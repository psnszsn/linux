/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 low-power firmware interface
 */
#ifndef __SOC_MEDIATEK_MT6878_LPM_H
#define __SOC_MEDIATEK_MT6878_LPM_H

#include <linux/errno.h>
#include <linux/kconfig.h>

#if IS_ENABLED(CONFIG_MTK_MT6878_LPM)
/*
 * Called by each CPU with interrupts off around the suspend-only PSCI idle
 * state. enter returns 0 if the CPU may enter it, and exit is then called
 * with the result of the PSCI call.
 */
int mt6878_lpm_s2idle_enter(void);
void mt6878_lpm_s2idle_exit(int result);

/*
 * Called once the APU microcontroller has booted, allowing the SPM to put
 * INFRA to sleep.
 */
void mt6878_lpm_apu_ready(void);
#else
static inline int mt6878_lpm_s2idle_enter(void)
{
	return -EOPNOTSUPP;
}

static inline void mt6878_lpm_s2idle_exit(int result)
{
}

static inline void mt6878_lpm_apu_ready(void)
{
}
#endif

#endif /* __SOC_MEDIATEK_MT6878_LPM_H */
