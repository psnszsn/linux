// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 low-power firmware interface
 *
 * The secure firmware puts the SoC into deep sleep when every CPU enters the
 * suspend-only PSCI idle state in s2idle. This driver configures the wake
 * interrupts in the firmware, flags each CPU entering and leaving that state,
 * and releases the AP vote on UNIVPLL for the duration of the sleep.
 *
 * The SPM can only put INFRA to sleep once the APU has acknowledged that its
 * vcore went down, which the APU microcontroller does after its driver booted
 * it. Until then the SPM INFRA request is kept asserted in system sleep.
 *
 * Firmware interface from the MediaTek MT6878 low-power modules.
 */

#define pr_fmt(fmt) "mt6878-lpm: " fmt

#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mt6878-apmixedsys.h>
#include <linux/soc/mediatek/mt6878-lpm.h>
#include <linux/suspend.h>
#include <uapi/linux/psci.h>

#define MTK_SIP_LPM_CONTROL	0xc2000507

/*
 * Firmware commands: a user in bits 23:16 and a command of that user, with
 * the names of the MediaTek lpm_module.h.
 */
#define LPM_CPU			0xda000000
#define LPM_DEBUG		0xda010000
#define LPM_SPM			0xda020000
#define LPM_CPU_LP		0xda030000

#define LPM_CPU_IRQ_REMAIN_LIST_ALLOC		(LPM_CPU | 2)
#define LPM_CPU_IRQ_REMAIN_IRQ_ADD		(LPM_CPU | 3)
#define LPM_CPU_IRQ_REMAIN_IRQ_SUBMIT		(LPM_CPU | 4)
#define LPM_CPU_VALIDATE_PWR_STATE_CTRL		(LPM_CPU | 5)

#define LPM_DEBUG_SUSPEND_PWR_CTRL		(LPM_DEBUG | 2)
#define LPM_DEBUG_DOE_RESOURCE_CTRL		(LPM_DEBUG | 0x11)
#define LPM_DEBUG_DOE_RC			(LPM_DEBUG | 0x12)
#define LPM_DEBUG_COMMON_SODI5_CTRL		(LPM_DEBUG | 0x2d)

#define LPM_SPM_SET_PENDING_IRQ_INIT		(LPM_SPM | 5)

#define LPM_CPU_LP_IRQS_REMAIN_ALLOC		(LPM_CPU_LP | 1)
#define LPM_CPU_LP_IRQS_REMAIN_CTRL		(LPM_CPU_LP | 2)
#define LPM_CPU_LP_IRQS_REMAIN_IRQ		(LPM_CPU_LP | 3)
#define LPM_CPU_LP_IRQS_REMAIN_WAKEUP_CAT	(LPM_CPU_LP | 4)
#define LPM_CPU_LP_IRQS_REMAIN_WAKEUP_SRC	(LPM_CPU_LP | 5)
#define LPM_CPU_LP_SUSPEND_SRC			(LPM_CPU_LP | 6)

/* Actions */
#define LPM_SET			1
#define LPM_CLR			2
#define LPM_GET			4
#define LPM_PUSH		8
#define LPM_SUBMIT		32

/*
 * Low-power resources arbitrated by the firmware (DOE_RESOURCE_CTRL IDs):
 * bus 26 MHz, INFRA, SYSPLL, DRAM S0 and S1, SPM VCORE, EMI and PMIC.
 */
#define LPM_NR_RESOURCES	8

/* SPM system sleep settings (SUSPEND_PWR_CTRL IDs) */
#define PW_REG_SPM_INFRA_REQ	22

/* Resource constraints (DOE_RC IDs) */
#define LPM_RC_VCORE		0
#define LPM_RC_BUS26M		1
#define LPM_RC_SYSPLL		2

#define LPM_MAX_WAKE_IRQS	32

/* SPM wake event of the last deep sleep */
#define SPM_WAKE_EVENT		0x634

/*
 * The SPM's own timer: the firmware bounds one deep sleep at 5370 s. It
 * needs no kernel action, so the sleep starts again without a resume.
 */
#define SPM_WAKE_PCM_TIMER	BIT(0)

/*
 * Latched SPM wake events. Every transmit doorbell of the modem data path
 * latches the AP2AP peer wake-up event, and nothing clears it: left set,
 * it ends each deep sleep right away. It reports AP activity, so it is
 * cleared once the last CPU enters the sleep.
 */
#define SPM_WAKEUP_EVENT_CLEAR	0x814
#define SPM_WAKE_AP2AP_PEER	BIT(26)

/* Hardware voter: AP vote for the MM_INFRA power domain */
#define HWV_MM_INFRA_SET	0x198
#define HWV_MM_INFRA		BIT(0)

struct mt6878_lpm_wake_irq {
	u32 hwirq;
	u32 source;
};

struct mt6878_lpm {
	struct device *dev;
	void __iomem *spm;
	void __iomem *hwv;
	struct notifier_block pm_nb;
	struct mt6878_lpm_wake_irq irqs[LPM_MAX_WAKE_IRQS];
	unsigned int nr_irqs;
	long common_sodi;
	bool prepared;
	bool univ_released;
	unsigned long cycles;
	unsigned long timer_wakes;
	u32 wake_event;
};

static struct mt6878_lpm *mt6878_lpm;

/* Serializes the CPUs entering and leaving the deep sleep state. */
static DEFINE_RAW_SPINLOCK(mt6878_lpm_lock);
static cpumask_t entered_cpus;
static bool all_cpus_entered;
static bool cycle_complete;
static bool entry_failed;

/* Serializes the SPM INFRA request against the APU becoming ready. */
static DEFINE_MUTEX(mt6878_lpm_infra_lock);
static bool infra_held;
static bool apu_ready;

static bool deep_enabled;
module_param(deep_enabled, bool, 0644);
MODULE_PARM_DESC(deep_enabled, "Enter deep sleep in s2idle");

static bool univ_sleep_release;
module_param(univ_sleep_release, bool, 0644);
MODULE_PARM_DESC(univ_sleep_release, "Release UNIVPLL in deep sleep");

static long mt6878_lpm_smc(u32 cmd, u32 action, u32 arg0, u32 arg1)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_LPM_CONTROL, cmd, action, arg0, arg1, 0, 0, 0, &res);

	return res.a0;
}

/* SET, PUSH and SUBMIT return zero on success. */
static int mt6878_lpm_set(struct mt6878_lpm *lpm, u32 cmd, u32 action,
			  u32 arg0, u32 arg1)
{
	long ret = mt6878_lpm_smc(cmd, action, arg0, arg1);

	if (!ret)
		return 0;

	dev_err(lpm->dev, "firmware call %#x/%u (%#x, %#x) failed: %ld\n",
		cmd, action, arg0, arg1, ret);

	return -EIO;
}

/*
 * Without the APU microcontroller running, the APU vcore acknowledge never
 * drops and the SPM hangs in its INFRA sleep step, which resets the SoC.
 * Hold the SPM INFRA request until the APU driver reports that the
 * microcontroller is up; it then manages the APU power on its own.
 */
static int mt6878_lpm_hold_infra(struct mt6878_lpm *lpm)
{
	int ret = 0;

	mutex_lock(&mt6878_lpm_infra_lock);
	if (!apu_ready) {
		ret = mt6878_lpm_set(lpm, LPM_DEBUG_SUSPEND_PWR_CTRL, LPM_SET,
				     PW_REG_SPM_INFRA_REQ, 1);
		infra_held = !ret;
	}
	mutex_unlock(&mt6878_lpm_infra_lock);

	return ret;
}

void mt6878_lpm_apu_ready(void)
{
	long ret;

	mutex_lock(&mt6878_lpm_infra_lock);
	apu_ready = true;
	if (infra_held) {
		ret = mt6878_lpm_smc(LPM_DEBUG_SUSPEND_PWR_CTRL, LPM_SET,
				     PW_REG_SPM_INFRA_REQ, 0);
		if (ret)
			pr_err("cannot release the SPM INFRA request: %ld\n", ret);
		else
			infra_held = false;
	}
	mutex_unlock(&mt6878_lpm_infra_lock);
}

int mt6878_lpm_s2idle_enter(void)
{
	struct mt6878_lpm *lpm = READ_ONCE(mt6878_lpm);
	unsigned int cpu = smp_processor_id();
	long ret;

	if (!lpm || !READ_ONCE(lpm->prepared) || READ_ONCE(entry_failed))
		return -EAGAIN;

	/* The firmware cannot sleep while the AP keeps MM_INFRA on. */
	if (readl(lpm->hwv + HWV_MM_INFRA_SET) & HWV_MM_INFRA) {
		WRITE_ONCE(entry_failed, true);
		pm_system_wakeup();
		return -EBUSY;
	}

	raw_spin_lock(&mt6878_lpm_lock);

	/* A CPU coming back ends the sleep: do not start another one. */
	if (cycle_complete || entry_failed) {
		raw_spin_unlock(&mt6878_lpm_lock);
		return -EAGAIN;
	}

	ret = mt6878_lpm_smc(LPM_CPU_LP_SUSPEND_SRC, LPM_SET, cpu, 0);
	if (ret) {
		entry_failed = true;
		raw_spin_unlock(&mt6878_lpm_lock);
		pm_system_wakeup();
		return -EIO;
	}

	cpumask_set_cpu(cpu, &entered_cpus);
	if (cpumask_equal(&entered_cpus, cpu_online_mask)) {
		all_cpus_entered = true;
		writel(SPM_WAKE_AP2AP_PEER, lpm->spm + SPM_WAKEUP_EVENT_CLEAR);
	}

	raw_spin_unlock(&mt6878_lpm_lock);

	return 0;
}

void mt6878_lpm_s2idle_exit(int result)
{
	struct mt6878_lpm *lpm = READ_ONCE(mt6878_lpm);
	unsigned int cpu = smp_processor_id();
	unsigned int other;
	bool wake;
	long ret;

	raw_spin_lock(&mt6878_lpm_lock);

	wake = all_cpus_entered;
	if (wake) {
		lpm->wake_event = readl(lpm->spm + SPM_WAKE_EVENT);
		if (lpm->wake_event == SPM_WAKE_PCM_TIMER) {
			lpm->timer_wakes++;
			wake = false;
		} else {
			cycle_complete = true;
		}
	}
	all_cpus_entered = false;
	cpumask_clear_cpu(cpu, &entered_cpus);

	raw_spin_unlock(&mt6878_lpm_lock);

	/* The first CPU back from deep sleep ends the system suspend. */
	if (wake) {
		for_each_online_cpu(other)
			if (other != cpu)
				wake_up_if_idle(other);
		pm_system_wakeup();
	}

	ret = mt6878_lpm_smc(LPM_CPU_LP_SUSPEND_SRC, LPM_CLR, cpu, 0);
	if (ret) {
		WRITE_ONCE(deep_enabled, false);
		WRITE_ONCE(entry_failed, true);
		pm_system_wakeup();
	}
}

/* The firmware needs both delays to serialize its common SODI flags. */
static int mt6878_lpm_common_sodi(struct mt6878_lpm *lpm, u32 value)
{
	int ret;

	cpuidle_pause_and_lock();
	udelay(1500);
	ret = mt6878_lpm_set(lpm, LPM_DEBUG_COMMON_SODI5_CTRL, LPM_SET, value, 0);
	udelay(1500);
	cpuidle_resume_and_unlock();

	return ret;
}

static int mt6878_lpm_suspend_prepare(struct mt6878_lpm *lpm)
{
	int ret;

	cpu_hotplug_disable();

	entry_failed = false;
	cycle_complete = false;
	all_cpus_entered = false;
	cpumask_clear(&entered_cpus);

	lpm->common_sodi = mt6878_lpm_smc(LPM_DEBUG_COMMON_SODI5_CTRL, LPM_GET, 0, 0);
	if (lpm->common_sodi < 0) {
		ret = -EIO;
		goto err;
	}

	ret = mt6878_lpm_common_sodi(lpm, 0);
	if (ret) {
		if (mt6878_lpm_common_sodi(lpm, lpm->common_sodi))
			WRITE_ONCE(deep_enabled, false);
		goto err;
	}

	WRITE_ONCE(lpm->prepared, true);

	return 0;
err:
	cpu_hotplug_enable();
	return ret;
}

static void mt6878_lpm_post_suspend(struct mt6878_lpm *lpm)
{
	WRITE_ONCE(lpm->prepared, false);

	if (mt6878_lpm_common_sodi(lpm, lpm->common_sodi))
		WRITE_ONCE(deep_enabled, false);

	lpm->cycles++;
	cpu_hotplug_enable();
}

static int mt6878_lpm_pm_notifier(struct notifier_block *nb,
				  unsigned long event, void *unused)
{
	struct mt6878_lpm *lpm = container_of(nb, struct mt6878_lpm, pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		if (READ_ONCE(deep_enabled))
			return notifier_from_errno(mt6878_lpm_suspend_prepare(lpm));
		break;
	case PM_POST_SUSPEND:
		if (lpm->prepared)
			mt6878_lpm_post_suspend(lpm);
		break;
	}

	return NOTIFY_OK;
}

/*
 * Once all devices have suspended, release UNIVPLL so that it may stop in
 * deep sleep. Any remaining user aborts the sleep.
 */
static int mt6878_lpm_prepare_late(void)
{
	struct mt6878_lpm *lpm = READ_ONCE(mt6878_lpm);
	int ret;

	if (!lpm || !lpm->prepared || !READ_ONCE(univ_sleep_release))
		return 0;

	if (READ_ONCE(entry_failed) || pm_wakeup_pending())
		return -EBUSY;

	ret = mt6878_univpll_sleep_release();
	if (ret) {
		mt6878_univpll_sleep_restore();
		return ret;
	}

	lpm->univ_released = true;

	return 0;
}

/*
 * Nothing can run without UNIVPLL, including the console: reset rather than
 * hang. This runs with interrupts off and must not print, so instead of
 * emergency_restart(), which stops the other CPUs, runs every restart handler
 * and may print on the way, ask the PSCI firmware directly through the SMCCC
 * conduit that PSCI uses.
 */
static __noreturn void mt6878_lpm_reset(void)
{
	struct arm_smccc_res res;

	local_irq_disable();
	arm_smccc_1_1_invoke(PSCI_0_2_FN_SYSTEM_RESET, &res);
	for (;;)
		cpu_relax();
}

static void mt6878_lpm_restore_early(void)
{
	struct mt6878_lpm *lpm = READ_ONCE(mt6878_lpm);

	if (!lpm || !lpm->univ_released)
		return;

	if (mt6878_univpll_sleep_restore())
		mt6878_lpm_reset();

	lpm->univ_released = false;
}

static const struct platform_s2idle_ops mt6878_lpm_s2idle_ops = {
	.prepare_late = mt6878_lpm_prepare_late,
	.restore_early = mt6878_lpm_restore_early,
};

static irqreturn_t mt6878_lpm_spm_irq(int irq, void *data)
{
	/* The firmware acknowledges the SPM before returning from PSCI. */
	pm_system_wakeup();

	return IRQ_HANDLED;
}

static int mt6878_lpm_upload_irqs(struct mt6878_lpm *lpm)
{
	int ret, i;

	ret = mt6878_lpm_set(lpm, LPM_CPU_IRQ_REMAIN_LIST_ALLOC, lpm->nr_irqs, 0, 0);
	if (ret)
		return ret;

	ret = mt6878_lpm_set(lpm, LPM_CPU_LP_IRQS_REMAIN_ALLOC, LPM_SET,
			     lpm->nr_irqs, 0);
	if (ret)
		return ret;

	/* The firmware builds its list head first: push in reverse order. */
	for (i = lpm->nr_irqs - 1; i >= 0; i--) {
		struct mt6878_lpm_wake_irq *w = &lpm->irqs[i];

		ret = mt6878_lpm_set(lpm, LPM_CPU_IRQ_REMAIN_IRQ_ADD, w->hwirq, 0,
				     w->source);
		if (ret)
			return ret;

		ret = mt6878_lpm_set(lpm, LPM_CPU_LP_IRQS_REMAIN_IRQ, LPM_SET,
				     w->hwirq, 0);
		if (ret)
			return ret;

		ret = mt6878_lpm_set(lpm, LPM_CPU_LP_IRQS_REMAIN_WAKEUP_CAT, LPM_SET,
				     0, 0);
		if (ret)
			return ret;

		ret = mt6878_lpm_set(lpm, LPM_CPU_LP_IRQS_REMAIN_WAKEUP_SRC, LPM_SET,
				     w->source, 0);
		if (ret)
			return ret;

		ret = mt6878_lpm_set(lpm, LPM_CPU_LP_IRQS_REMAIN_CTRL, LPM_PUSH, 0, 0);
		if (ret)
			return ret;
	}

	ret = mt6878_lpm_set(lpm, LPM_CPU_IRQ_REMAIN_IRQ_SUBMIT, 0, 0, 0);
	if (ret)
		return ret;

	return mt6878_lpm_set(lpm, LPM_CPU_LP_IRQS_REMAIN_CTRL, LPM_SUBMIT, 0, 0);
}

static int mt6878_lpm_setup_firmware(struct mt6878_lpm *lpm, int spm_irq)
{
	static const u32 constraints[] = {
		LPM_RC_BUS26M, LPM_RC_SYSPLL, LPM_RC_VCORE,
	};
	int ret, i;

	ret = mt6878_lpm_upload_irqs(lpm);
	if (ret)
		return ret;

	/*
	 * Apply the stock resource configuration: value 0 for each of the
	 * LPM_NR_RESOURCES resource IDs, then enable the bus 26 MHz, SYSPLL
	 * and VCORE constraints.
	 */
	for (i = 0; i < LPM_NR_RESOURCES; i++) {
		ret = mt6878_lpm_set(lpm, LPM_DEBUG_DOE_RESOURCE_CTRL, LPM_SET,
				     i, 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(constraints); i++) {
		ret = mt6878_lpm_set(lpm, LPM_DEBUG_DOE_RC, LPM_SET,
				     constraints[i], 0);
		if (ret)
			return ret;
	}

	ret = mt6878_lpm_set(lpm, LPM_SPM_SET_PENDING_IRQ_INIT, LPM_SET,
			     irqd_to_hwirq(irq_get_irq_data(spm_irq)), 0);
	if (ret)
		return ret;

	cpuidle_pause_and_lock();
	ret = mt6878_lpm_set(lpm, LPM_CPU_VALIDATE_PWR_STATE_CTRL, LPM_SET, 0, 0);
	cpuidle_resume_and_unlock();

	return ret;
}

static void __iomem *mt6878_lpm_map(struct device *dev, const char *prop)
{
	struct device_node *np;
	struct resource res;
	void __iomem *base;
	int ret;

	/*
	 * Read from idle with interrupts off: no regmap locking. The blocks
	 * are syscons shared with other drivers, so do not claim the region.
	 */
	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np)
		return IOMEM_ERR_PTR(-EINVAL);

	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return IOMEM_ERR_PTR(ret);

	base = devm_ioremap(dev, res.start, resource_size(&res));

	return base ?: IOMEM_ERR_PTR(-ENOMEM);
}

static ssize_t lpm_stats_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct mt6878_lpm *lpm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "cycles=%lu wake=%#x timer_wakes=%lu\n",
			  READ_ONCE(lpm->cycles), READ_ONCE(lpm->wake_event),
			  READ_ONCE(lpm->timer_wakes));
}
static DEVICE_ATTR_RO(lpm_stats);

static struct attribute *mt6878_lpm_attrs[] = {
	&dev_attr_lpm_stats.attr,
	NULL
};
ATTRIBUTE_GROUPS(mt6878_lpm);

static int mt6878_lpm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6878_lpm *lpm;
	int spm_irq, count, irq, ret, i;

	lpm = devm_kzalloc(dev, sizeof(*lpm), GFP_KERNEL);
	if (!lpm)
		return -ENOMEM;

	lpm->dev = dev;
	platform_set_drvdata(pdev, lpm);

	lpm->spm = mt6878_lpm_map(dev, "mediatek,spm");
	if (IS_ERR(lpm->spm))
		return dev_err_probe(dev, PTR_ERR(lpm->spm), "no SPM\n");

	lpm->hwv = mt6878_lpm_map(dev, "mediatek,hardware-voter");
	if (IS_ERR(lpm->hwv))
		return dev_err_probe(dev, PTR_ERR(lpm->hwv),
				     "no hardware voter\n");

	spm_irq = platform_get_irq(pdev, 0);
	if (spm_irq < 0)
		return spm_irq;

	count = platform_irq_count(pdev);
	if (count < 2 || count > LPM_MAX_WAKE_IRQS + 1)
		return dev_err_probe(dev, -EINVAL, "bad interrupt count %d\n",
				     count);

	lpm->nr_irqs = count - 1;
	ret = of_property_count_u32_elems(dev->of_node, "mediatek,wakeup-sources");
	if (ret != lpm->nr_irqs)
		return dev_err_probe(dev, -EINVAL, "bad wakeup source count\n");

	for (i = 0; i < lpm->nr_irqs; i++) {
		irq = platform_get_irq(pdev, i + 1);
		if (irq < 0)
			return irq;

		lpm->irqs[i].hwirq = irqd_to_hwirq(irq_get_irq_data(irq));
		of_property_read_u32_index(dev->of_node, "mediatek,wakeup-sources",
					   i, &lpm->irqs[i].source);
	}

	ret = devm_request_irq(dev, spm_irq, mt6878_lpm_spm_irq, 0,
			       "mt6878-spm", lpm);
	if (ret)
		return ret;

	ret = enable_irq_wake(spm_irq);
	if (ret)
		return ret;

	ret = mt6878_lpm_setup_firmware(lpm, spm_irq);
	if (ret)
		goto err_wake;

	/*
	 * Without the hold, system sleep could hang the SPM until the APU is
	 * up: rather not enter deep sleep at all.
	 */
	ret = mt6878_lpm_hold_infra(lpm);
	if (ret)
		goto err_wake;

	lpm->pm_nb.notifier_call = mt6878_lpm_pm_notifier;
	ret = register_pm_notifier(&lpm->pm_nb);
	if (ret)
		goto err_wake;

	WRITE_ONCE(mt6878_lpm, lpm);
	s2idle_set_ops(&mt6878_lpm_s2idle_ops);

	return 0;

err_wake:
	disable_irq_wake(spm_irq);
	return ret;
}

static const struct of_device_id mt6878_lpm_of_match[] = {
	{ .compatible = "mediatek,mt6878-lpm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6878_lpm_of_match);

static struct platform_driver mt6878_lpm_driver = {
	.probe = mt6878_lpm_probe,
	.driver = {
		.name = "mt6878-lpm",
		.of_match_table = mt6878_lpm_of_match,
		.dev_groups = mt6878_lpm_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6878_lpm_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 low-power firmware interface");
MODULE_LICENSE("GPL");
