// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem driver
 *
 * The modem of the MT6878 is an on-chip processor in its own power
 * domain, which runs firmware loaded by the boot loader. The AP talks to
 * it through the CCIF mailbox and shared memory (CCCI: cross core
 * communication interface).
 *
 * The modem stays off until user space opens the file system port of the
 * modem, as the modem cannot boot without its NVRAM. The modem then runs
 * until the port is closed, or until it fails; then its file system port
 * is hung up and replaced.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/wwan.h>

#include "mtk_ccci.h"
#include "mtk_ccci_dpmaif.h"
#include "mtk_ccci_regs.h"

#define BROM_CHECK_TRIES	100
#define BROM_CHECK_DELAY_MS	20
#define HS1_TIMEOUT_MS		10000
/* Power off to power on, as the modem power off sequence requires */
#define MD_POWER_OFF_DELAY_US	4000

static struct arm_smccc_res ccci_sip(unsigned long op, unsigned long a2,
				     unsigned long a3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, op, a2, a3, 0, 0, 0, 0, &res);

	return res;
}

/* Wait until the boot ROM of the modem has checked its image */
static int ccci_brom_check(struct mtk_ccci *ccci)
{
	unsigned int i;

	for (i = 0; i < BROM_CHECK_TRIES; i++) {
		if (!ccci_sip(MD_POWER_CONFIG, MD_CHECK_DONE, 0).a0)
			return 0;
		msleep(BROM_CHECK_DELAY_MS);
	}

	dev_err(ccci->dev, "modem boot ROM check failed\n");

	return -EIO;
}

static int ccci_md_restore_voltages(struct mtk_ccci *ccci)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ccci->supplies); i++) {
		/* Let VMODEM settle before restoring VSRAM_MODEM. */
		if (i == 1)
			fsleep(2000);
		ret = regulator_set_voltage(ccci->supplies[i].consumer,
					    ccci->boot_microvolt[i],
					    ccci->boot_microvolt[i]);
		if (ret)
			return ret;
		/* Firmware changes the selector behind the regulator core's back. */
		ret = regulator_sync_voltage(ccci->supplies[i].consumer);
		if (ret)
			return ret;
	}

	return 0;
}

static int ccci_md_power_on(struct mtk_ccci *ccci)
{
	int ret;

	/* A running modem lowers its supplies; warm boot needs boot voltages. */
	ret = ccci_md_restore_voltages(ccci);
	if (ret) {
		dev_err(ccci->dev, "failed to restore modem boot voltages: %d\n", ret);
		return ret;
	}

	ccci_sip(MD_FLIGHT_MODE_SET, 0, 0);

	/* The power domain also switches the modem clocks */
	ret = pm_runtime_resume_and_get(ccci->dev);
	if (ret)
		return ret;

	ccci->md_powered = true;

	return 0;
}

static void ccci_md_power_off(struct mtk_ccci *ccci)
{
	pm_runtime_put_sync(ccci->dev);
	fsleep(MD_POWER_OFF_DELAY_US);
	ccci_sip(MD_FLIGHT_MODE_SET, 1, 0);

	ccci->md_powered = false;
}

static void ccci_ccif_irqs(struct mtk_ccci *ccci, bool on)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ccci->irq_ccif); i++) {
		if (on) {
			enable_irq(ccci->irq_ccif[i]);
			enable_irq_wake(ccci->irq_ccif[i]);
		} else {
			disable_irq_wake(ccci->irq_ccif[i]);
			disable_irq(ccci->irq_ccif[i]);
		}
	}
	ccci->ccif_irqs_on = on;
}

/* End the session: the file system port hangs up */
void ccci_fail(struct mtk_ccci *ccci)
{
	ccci_exception(ccci);
	if (!test_and_set_bit(CCCI_FAILED, &ccci->flags))
		queue_work(ccci->ctrl_wq, &ccci->hangup_work);
}

static int ccci_boot(struct mtk_ccci *ccci)
{
	int ret;

	ret = ccci_rpc_start(ccci);
	if (ret)
		return ret;

	ccci_sip(CCIF_CLK_REQUEST, 0, 0);
	ccci->ccif_started = true;

	ccci_smem_clear(ccci);
	ret = ccci_ccb_init(ccci);
	if (ret)
		return ret;
	ret = ccci_rings_init(ccci);
	if (ret)
		return ret;

	ret = ccci_ccif_clocks_on(ccci);
	if (ret)
		return ret;
	ccci_ccif_hw_reset(ccci);
	ccci_ccif_irqs(ccci, true);

	ret = ccci_brom_check(ccci);
	if (ret)
		return ret;
	ccci_sip(MD_POWER_CONFIG, MD_CHECK_FLAG, 0);

	/* The data path is set up before the modem runs */
	ret = ccci_dpmaif_start(ccci->dpmaif);
	if (ret)
		return ret;

	ret = ccci_md_power_on(ccci);
	if (ret)
		return ret;

	atomic_set(&ccci->wdt_irq_on, 1);
	enable_irq(ccci->irq_wdt);
	enable_irq_wake(ccci->irq_wdt);
	ccci->wdt_wake = true;

	ccci_sip(MD_POWER_CONFIG, MD_KERNEL_BOOT_UP, 0);

	/* Acquire HS1, released once the runtime data result is set */
	if (!wait_event_timeout(ccci->wait, smp_load_acquire(&ccci->hs1) ||
				READ_ONCE(ccci->ee) || READ_ONCE(ccci->stopping),
				msecs_to_jiffies(HS1_TIMEOUT_MS))) {
		struct arm_smccc_res res;

		res = ccci_sip(MD_POWER_CONFIG, MD_BOOT_STATUS, 0);
		dev_err(ccci->dev, "no handshake from the modem, status %#lx %#lx\n",
			res.a1, res.a2);
		return -ETIMEDOUT;
	}

	/* The exception handling ends the session */
	if (READ_ONCE(ccci->ee) || READ_ONCE(ccci->stopping))
		return 0;

	return ccci->rt_error;
}

static void ccci_boot_work(struct work_struct *work)
{
	struct mtk_ccci *ccci = container_of(work, struct mtk_ccci, boot_work);
	int ret;

	ret = ccci_boot(ccci);
	if (ret && !READ_ONCE(ccci->stopping)) {
		dev_err(ccci->dev, "modem boot failed: %d\n", ret);
		ccci_fail(ccci);
	}
}

int ccci_session_start(struct mtk_ccci *ccci)
{
	int ret = 0;

	mutex_lock(&ccci->lock);
	if (ccci->session) {
		ret = -EBUSY;
		goto out;
	}

	ccci->flags = 0;
	ccci->hs1 = false;
	ccci->rt_sent = false;
	ccci->rt_error = 0;
	ccci->hs2 = false;
	ccci->ee = false;
	ccci->rec_ok = false;
	ccci->ex_pass = false;
	ccci->stopping = false;
	ccci->exp_mode = false;
	ccci->pm_suspended = false;
	ccci->pending = 0;
	ccci->seen = 0;
	atomic_set(&ccci->wdt_fired, 0);
	memset(ccci->tx_seq, 0, sizeof(ccci->tx_seq));
	memset(ccci->ring_broken, 0, sizeof(ccci->ring_broken));
	ccci->fs_pending = 0;
	ccci->fs_complete = 0;

	ccci->session = true;
	queue_work(ccci->ctrl_wq, &ccci->boot_work);
out:
	mutex_unlock(&ccci->lock);

	return ret;
}

/*
 * Stop the events of the session and the packet DMA, the modem keeps its
 * power. Called with the session lock held, the session running.
 */
static void ccci_session_quiesce(struct mtk_ccci *ccci)
{
	lockdep_assert_held(&ccci->lock);

	/* Writers check this under the ring lock before any CCIF access */
	mutex_lock(&ccci->ring_lock);
	WRITE_ONCE(ccci->stopping, true);
	mutex_unlock(&ccci->ring_lock);
	wake_up_all(&ccci->wait);

	/* The boot enables the interrupts, then nothing queues events */
	cancel_work_sync(&ccci->boot_work);

	if (atomic_xchg(&ccci->wdt_irq_on, 0))
		disable_irq(ccci->irq_wdt);
	else
		synchronize_irq(ccci->irq_wdt);
	if (ccci->wdt_wake) {
		disable_irq_wake(ccci->irq_wdt);
		ccci->wdt_wake = false;
	}
	if (ccci->ccif_irqs_on)
		ccci_ccif_irqs(ccci, false);

	/* The event work queues the exception work */
	cancel_delayed_work_sync(&ccci->rpc_retry);
	cancel_work_sync(&ccci->rx_work);
	cancel_work_sync(&ccci->ee_work);

	/* Stop the packet DMA before the modem */
	ccci_dpmaif_quiesce(ccci->dpmaif);
}

/* Quiesce the modem, power it off, then stop the CCIF */
void ccci_session_stop(struct mtk_ccci *ccci)
{
	mutex_lock(&ccci->lock);
	if (!ccci->session)
		goto out;

	ccci_session_quiesce(ccci);

	if (ccci->md_powered)
		ccci_md_power_off(ccci);

	if (ccci->ccif_started) {
		if (ccci->ccif_clks_on >= 2)
			ccci_ccif_hw_reset(ccci);
		ccci_ccif_clocks_off(ccci);
		ccci_sip(CCIF_CLK_RELEASE, 0, 0);
		ccci->ccif_started = false;
	}

	/* Reset the packet engine once the modem is off */
	ccci_dpmaif_stop(ccci->dpmaif);

	ccci_at_port_remove(ccci);
	ccci_rpc_stop(ccci);
	ccci->session = false;
out:
	mutex_unlock(&ccci->lock);
}

/* Hang up the file system port, and offer a new one */
static void ccci_hangup_work(struct work_struct *work)
{
	struct mtk_ccci *ccci = container_of(work, struct mtk_ccci, hangup_work);
	struct wwan_port *port;

	mutex_lock(&ccci->port_lock);
	if (ccci->removing)
		goto out;

	/* Removing the port stops the session of its opener */
	if (ccci->fs_port)
		wwan_remove_port(ccci->fs_port);

	port = ccci_fs_port_create(ccci);
	if (IS_ERR(port)) {
		dev_err(ccci->dev, "failed to create the file system port: %pe\n",
			port);
		port = NULL;
	}
	ccci->fs_port = port;
out:
	mutex_unlock(&ccci->port_lock);
}

static int ccci_resume_early(struct device *dev)
{
	struct mtk_ccci *ccci = dev_get_drvdata(dev);
	unsigned long flags, wake_ch;

	if (!ccci->pm_suspended)
		return 0;

	ccci_dpmaif_resume(ccci->dpmaif);

	spin_lock_irqsave(&ccci->irq_lock, flags);
	wake_ch = ccci->wake_ch;
	ccci->wake_ch = 0;
	spin_unlock_irqrestore(&ccci->irq_lock, flags);

	mutex_lock(&ccci->ring_lock);
	WRITE_ONCE(ccci->pm_suspended, false);
	if (wake_ch) {
		dev_info(dev, "wakeup: ccif channels %#lx\n", wake_ch);
		ccci->wake_log = 8;
	}
	mutex_unlock(&ccci->ring_lock);

	/* Drain the rings, whatever the modem wrote while the AP slept */
	ccci_kick_rx(ccci, GENMASK(D2H_SRAM - 1, 0));

	return 0;
}

/*
 * The modem keeps running in system sleep, with its power domain on and
 * all its state retained: only transfers stop, once the rings are empty
 * and no file system request is outstanding. Its interrupts wake the
 * system.
 */
static int ccci_suspend_late(struct device *dev)
{
	struct mtk_ccci *ccci = dev_get_drvdata(dev);
	unsigned long flags;
	int ret = 0;

	if (!ccci->session)
		return 0;
	if (!ccci->hs2 || READ_ONCE(ccci->ee) || ccci->stopping)
		return -EBUSY;

	mutex_lock(&ccci->ring_lock);
	WRITE_ONCE(ccci->pm_suspended, true);
	mutex_unlock(&ccci->ring_lock);

	cancel_delayed_work_sync(&ccci->rpc_retry);
	flush_workqueue(ccci->wq);

	mutex_lock(&ccci->ring_lock);
	spin_lock_irqsave(&ccci->irq_lock, flags);
	if (ccci->pending)
		ret = -EBUSY;
	spin_unlock_irqrestore(&ccci->irq_lock, flags);
	if (!ret && (ccci->fs_pending || ccci->ee || !ccci_rings_idle(ccci)))
		ret = -EBUSY;
	mutex_unlock(&ccci->ring_lock);

	if (!ret)
		ret = ccci_dpmaif_suspend(ccci->dpmaif);
	if (ret) {
		ccci_resume_early(dev);
		return ret;
	}

	/* Keep the modem power domain on */
	device_set_awake_path(dev);

	return 0;
}

static int ccci_suspend_noirq(struct device *dev)
{
	struct mtk_ccci *ccci = dev_get_drvdata(dev);

	if (!ccci->pm_suspended)
		return 0;
	if (READ_ONCE(ccci->ee) || READ_ONCE(ccci->pending) ||
	    atomic_read(&ccci->wdt_fired))
		return -EBUSY;

	ccci_dpmaif_suspend_noirq(ccci->dpmaif);
	ccci_ccif_drop_conn_msgs(ccci);

	return 0;
}

static int ccci_resume_noirq(struct device *dev)
{
	struct mtk_ccci *ccci = dev_get_drvdata(dev);

	if (!ccci->pm_suspended)
		return 0;

	ccci_dpmaif_resume_noirq(ccci->dpmaif);

	/* Let the modem wake the AP again through the CCIF and the DPMAIF */
	ccci_sip(MD_CLOCK_REQUEST, MD_WAKEUP_AP_SRC, MD_WAKEUP_CCIF);
	ccci_sip(MD_CLOCK_REQUEST, MD_WAKEUP_AP_SRC, MD_WAKEUP_DPMAIF);

	return 0;
}

/* The modem state cannot survive hibernation */
static int ccci_freeze(struct device *dev)
{
	struct mtk_ccci *ccci = dev_get_drvdata(dev);

	return READ_ONCE(ccci->session) ? -EBUSY : 0;
}

static const struct dev_pm_ops ccci_pm_ops = {
	.suspend_late = ccci_suspend_late,
	.resume_early = ccci_resume_early,
	.suspend_noirq = ccci_suspend_noirq,
	.resume_noirq = ccci_resume_noirq,
	.freeze = ccci_freeze,
};

static void ccci_destroy_workqueue(void *wq)
{
	destroy_workqueue(wq);
}

static int ccci_alloc_workqueues(struct mtk_ccci *ccci)
{
	struct workqueue_struct **wqs[] = { &ccci->wq, &ccci->ctrl_wq, &ccci->ee_wq };
	static const char * const names[] = { "mtk_ccci", "mtk_ccci_ctrl", "mtk_ccci_ee" };
	static const unsigned int flags[] = { WQ_HIGHPRI, WQ_FREEZABLE, WQ_FREEZABLE };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(wqs); i++) {
		*wqs[i] = alloc_ordered_workqueue("%s", flags[i], names[i]);
		if (!*wqs[i])
			return -ENOMEM;
		ret = devm_add_action_or_reset(ccci->dev, ccci_destroy_workqueue,
					       *wqs[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int ccci_get_resources(struct platform_device *pdev,
			      struct mtk_ccci *ccci)
{
	static const char * const clks[] = {
		"ccif-ap", "ccif-md", "ccif1-ap", "ccif1-md", "ccif4-md", "ccif5-md",
	};
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	unsigned int i;
	int ret;

	ccci->ccif_ap = devm_platform_ioremap_resource_byname(pdev, "ccif-ap");
	if (IS_ERR(ccci->ccif_ap))
		return PTR_ERR(ccci->ccif_ap);
	ccci->ccif_md = devm_platform_ioremap_resource_byname(pdev, "ccif-md");
	if (IS_ERR(ccci->ccif_md))
		return PTR_ERR(ccci->ccif_md);
	ccci->ccif4_ap = devm_platform_ioremap_resource_byname(pdev, "ccif4-ap");
	if (IS_ERR(ccci->ccif4_ap))
		return PTR_ERR(ccci->ccif4_ap);
	ccci->ccif4_md = devm_platform_ioremap_resource_byname(pdev, "ccif4-md");
	if (IS_ERR(ccci->ccif4_md))
		return PTR_ERR(ccci->ccif4_md);
	ccci->ccif5_ap = devm_platform_ioremap_resource_byname(pdev, "ccif5-ap");
	if (IS_ERR(ccci->ccif5_ap))
		return PTR_ERR(ccci->ccif5_ap);
	ccci->ccif5_md = devm_platform_ioremap_resource_byname(pdev, "ccif5-md");
	if (IS_ERR(ccci->ccif5_md))
		return PTR_ERR(ccci->ccif5_md);

	ccci->infracfg_ao = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg-ao");
	if (IS_ERR(ccci->infracfg_ao))
		return dev_err_probe(dev, PTR_ERR(ccci->infracfg_ao),
				     "failed to get INFRACFG_AO\n");
	ccci->infracfg = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(ccci->infracfg))
		return dev_err_probe(dev, PTR_ERR(ccci->infracfg),
				     "failed to get INFRACFG\n");

	for (i = 0; i < ARRAY_SIZE(clks); i++)
		ccci->ccif_clks[i].id = clks[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(clks), ccci->ccif_clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the CCIF clocks\n");

	/* Board boot voltages, in VMODEM, VSRAM_MODEM, VDIGRF order. */
	ret = of_property_read_u32_array(np, "mediatek,boot-voltage-microvolt",
					 ccci->boot_microvolt,
					 ARRAY_SIZE(ccci->boot_microvolt));
	if (ret)
		return dev_err_probe(dev, ret, "missing modem boot voltages\n");
	for (i = 0; i < ARRAY_SIZE(ccci->boot_microvolt); i++)
		if (!ccci->boot_microvolt[i] || ccci->boot_microvolt[i] > INT_MAX)
			return -EINVAL;
	ccci->supplies[0].supply = "vmodem";
	ccci->supplies[1].supply = "vsram";
	ccci->supplies[2].supply = "vdigrf";
	for (i = 0; i < ARRAY_SIZE(ccci->supplies); i++) {
		/* Missing supplies must not silently become dummy regulators. */
		ccci->supplies[i].consumer =
			devm_regulator_get_optional(dev, ccci->supplies[i].supply);
		if (IS_ERR(ccci->supplies[i].consumer))
			return dev_err_probe(dev, PTR_ERR(ccci->supplies[i].consumer),
					     "failed to get %s supply\n",
					     ccci->supplies[i].supply);
	}

	for (i = 0; i < ARRAY_SIZE(ccci->irq_ccif); i++) {
		char name[8];

		snprintf(name, sizeof(name), "ccif%u", i);
		ccci->irq_ccif[i] = platform_get_irq_byname(pdev, name);
		if (ccci->irq_ccif[i] < 0)
			return ccci->irq_ccif[i];
		ret = devm_request_irq(dev, ccci->irq_ccif[i], ccci_ccif_isr,
				       IRQF_NO_AUTOEN, dev_name(dev), ccci);
		if (ret)
			return ret;
	}

	ccci->irq_wdt = platform_get_irq_byname(pdev, "wdt");
	if (ccci->irq_wdt < 0)
		return ccci->irq_wdt;

	return devm_request_irq(dev, ccci->irq_wdt, ccci_wdt_isr, IRQF_NO_AUTOEN,
				dev_name(dev), ccci);
}

static int ccci_smem_init(struct mtk_ccci *ccci)
{
	static const unsigned int ids[] = {
		SMEM_USER_CCISM_MCU, SMEM_USER_CCISM_MCU_EXP,
		SMEM_USER_RAW_RUNTIME_DATA,
	};
	void __iomem **maps[] = { &ccci->ccism, &ccci->ccism_exp, &ccci->rt_data };
	unsigned int i;
	int ret;

	ret = ccci_layout_init(ccci);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		const struct ccci_smem_region *r = &ccci->layout.rgn[ids[i]];

		*maps[i] = devm_ioremap_wc(ccci->dev, r->ap_phys, r->size);
		if (!*maps[i])
			return -ENOMEM;
	}

	return 0;
}

static int ccci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_ccci *ccci;
	int ret;

	ccci = devm_kzalloc(dev, sizeof(*ccci), GFP_KERNEL);
	if (!ccci)
		return -ENOMEM;

	ccci->dev = dev;
	platform_set_drvdata(pdev, ccci);
	mutex_init(&ccci->lock);
	mutex_init(&ccci->port_lock);
	mutex_init(&ccci->ring_lock);
	spin_lock_init(&ccci->irq_lock);
	init_waitqueue_head(&ccci->wait);
	INIT_WORK(&ccci->boot_work, ccci_boot_work);
	INIT_WORK(&ccci->hangup_work, ccci_hangup_work);
	INIT_WORK(&ccci->at_remove_work, ccci_at_remove_work);
	INIT_WORK(&ccci->ee_work, ccci_ee_work);
	INIT_WORK(&ccci->rx_work, ccci_rx_work);
	INIT_DELAYED_WORK(&ccci->rpc_retry, ccci_rpc_retry_work);

	ret = ccci_get_resources(pdev, ccci);
	if (ret)
		return ret;

	ret = ccci_smem_init(ccci);
	if (ret)
		return ret;

	ret = ccci_rpc_init(ccci);
	if (ret)
		return ret;

	ret = ccci_alloc_workqueues(ccci);
	if (ret)
		return ret;

	ccci->dpmaif = ccci_dpmaif_init(ccci);
	if (IS_ERR(ccci->dpmaif))
		return PTR_ERR(ccci->dpmaif);

	ret = devm_device_init_wakeup(dev);
	if (ret)
		goto err_dpmaif;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_dpmaif;

	/* Take the modem over from the boot loader, and switch it off */
	ret = ccci_brom_check(ccci);
	if (ret)
		goto err_dpmaif;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_dpmaif;
	ccci_md_power_off(ccci);

	ccci->fs_port = ccci_fs_port_create(ccci);
	if (IS_ERR(ccci->fs_port)) {
		ret = dev_err_probe(dev, PTR_ERR(ccci->fs_port),
				    "failed to create the file system port\n");
		goto err_dpmaif;
	}

	return 0;

err_dpmaif:
	ccci_dpmaif_exit(ccci->dpmaif);
	return ret;
}

static void ccci_remove(struct platform_device *pdev)
{
	struct mtk_ccci *ccci = platform_get_drvdata(pdev);
	struct wwan_port *port;

	mutex_lock(&ccci->port_lock);
	ccci->removing = true;
	port = ccci->fs_port;
	mutex_unlock(&ccci->port_lock);

	/* Stops the session of its opener */
	if (port)
		wwan_remove_port(port);
	flush_work(&ccci->at_remove_work);
	cancel_work_sync(&ccci->hangup_work);

	ccci_dpmaif_exit(ccci->dpmaif);
}

/* A modem left running must not write into memory after a reboot */
static void ccci_shutdown(struct platform_device *pdev)
{
	struct mtk_ccci *ccci = platform_get_drvdata(pdev);

	mutex_lock(&ccci->lock);
	if (ccci->session)
		ccci_session_quiesce(ccci);
	mutex_unlock(&ccci->lock);
}

static const struct of_device_id ccci_of_match[] = {
	{ .compatible = "mediatek,mt6878-ccci" },
	{ }
};
MODULE_DEVICE_TABLE(of, ccci_of_match);

static struct platform_driver ccci_driver = {
	.probe = ccci_probe,
	.remove = ccci_remove,
	.shutdown = ccci_shutdown,
	.driver = {
		.name = "mtk-ccci",
		.of_match_table = ccci_of_match,
		.pm = pm_sleep_ptr(&ccci_pm_ops),
	},
};
module_platform_driver(ccci_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 CCCI modem driver");
MODULE_LICENSE("GPL");
