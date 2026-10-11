// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6685 RTC (SPMI).
 *
 * The RTC block is the MT6358 one shifted by 8 bytes, but sits behind an 8-bit
 * SPMI register space: every RTC register is a little-endian 16-bit pair.
 * Register layout, the reload/write-trigger handshake and the RTC clock gating
 * in SCK_TOP follow MediaTek's downstream rtc-mt6685.c.  The alarm interrupt
 * comes through the SPMI controller.
 *
 * The driver binds to the PMIC itself and owns its regmap, which other users
 * of the PMIC (the clock buffer) take from this device.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/spmi.h>

#define MT6685_SCK_TOP_CKPDN_SET	0x515
#define MT6685_SCK_TOP_CKPDN_CLR	0x516
#define MT6685_RTC_CLKS			(BIT(4) | BIT(5))	/* MCLK, 32K */

#define MT6685_RTC_BASE			0x580
#define RTC_BBPU			0x08
#define RTC_BBPU_KEY			0x4300
#define RTC_BBPU_CBUSY			BIT(6)
#define RTC_BBPU_RELOAD			BIT(5)
#define RTC_TC_SEC			0x12	/* SEC MIN HOU DOM DOW MTH YEA, 16 bit each */
#define RTC_IRQ_STA			0x0a
#define RTC_IRQ_EN			0x0c
#define RTC_AL_MASK			0x10
#define RTC_AL_SEC			0x20
#define RTC_AL_EN			BIT(0)
#define RTC_BBPU_PWREN			BIT(0)
#define RTC_BBPU_RESET_AL		BIT(3)
#define SCK_TOP_INT_CON0		0x528
#define SCK_TOP_INT_STATUS0		0x534
#define RTC_WRTGR			0x42

#define RTC_MIN_YEAR_OFFSET		68	/* year register counts from 1968 */

enum { TC_SEC, TC_MIN, TC_HOU, TC_DOM, TC_DOW, TC_MTH, TC_YEA, TC_NUM };

struct mt6685_rtc {
	struct regmap *regmap;
	struct rtc_device *rtc;
	struct mutex lock;	/* serialises RTC register sequences */
};

static int mt6685_rtc_read16(struct mt6685_rtc *r, u32 reg, u16 *val)
{
	__le16 v = 0;
	int ret = regmap_bulk_read(r->regmap, MT6685_RTC_BASE + reg, &v, 2);

	*val = le16_to_cpu(v);
	return ret;
}

static int mt6685_rtc_write16(struct mt6685_rtc *r, u32 reg, u16 val)
{
	__le16 v = cpu_to_le16(val);

	return regmap_bulk_write(r->regmap, MT6685_RTC_BASE + reg, &v, 2);
}

static void mt6685_rtc_clocks(struct mt6685_rtc *r, bool on)
{
	regmap_write(r->regmap, on ? MT6685_SCK_TOP_CKPDN_CLR : MT6685_SCK_TOP_CKPDN_SET,
		     MT6685_RTC_CLKS);
	if (on)
		usleep_range(1000, 1500);
}

/* push shadow registers to the RTC core (or reload them) and wait until done */
static int mt6685_rtc_write_trigger(struct mt6685_rtc *r)
{
	unsigned long timeout = jiffies + HZ;
	u16 bbpu;
	int ret;

	ret = mt6685_rtc_write16(r, RTC_WRTGR, 1);
	if (ret)
		return ret;

	do {
		ret = mt6685_rtc_read16(r, RTC_BBPU, &bbpu);
		if (ret)
			return ret;
		if (!(bbpu & RTC_BBPU_CBUSY))
			return 0;
		usleep_range(100, 200);
	} while (time_before(jiffies, timeout));

	return -ETIMEDOUT;
}

/*
 * The MT6878 PMIF moves at most 4 bytes per SPMI transaction and the SPMI
 * regmap bus splits at 8, so the time registers go one 16-bit register at a time.
 */
static int mt6685_rtc_read_tc(struct mt6685_rtc *r, u16 *tc)
{
	int i, ret = 0;

	for (i = 0; i < TC_NUM && !ret; i++)
		ret = mt6685_rtc_read16(r, RTC_TC_SEC + 2 * i, &tc[i]);
	return ret;
}

static int mt6685_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *r = dev_get_drvdata(dev);
	u16 tc[TC_NUM], bbpu, sec;
	int ret, tries = 3;

	mutex_lock(&r->lock);
	mt6685_rtc_clocks(r, true);
	ret = mt6685_rtc_read16(r, RTC_BBPU, &bbpu);
	if (!ret)
		ret = mt6685_rtc_write16(r, RTC_BBPU, bbpu | RTC_BBPU_KEY | RTC_BBPU_RELOAD);
	if (!ret)
		ret = mt6685_rtc_write_trigger(r);
	mt6685_rtc_clocks(r, false);

	/* re-read if the seconds wrapped while reading the other fields */
	while (!ret && tries--) {
		ret = mt6685_rtc_read_tc(r, tc);
		if (!ret)
			ret = mt6685_rtc_read16(r, RTC_TC_SEC, &sec);
		if (ret || (sec & 0x3f) >= (tc[TC_SEC] & 0x3f))
			break;
	}
	mutex_unlock(&r->lock);
	if (ret)
		return ret;

	tm->tm_sec = tc[TC_SEC] & 0x3f;
	tm->tm_min = tc[TC_MIN] & 0x3f;
	tm->tm_hour = tc[TC_HOU] & 0x1f;
	tm->tm_mday = tc[TC_DOM] & 0x1f;
	tm->tm_mon = (tc[TC_MTH] & 0xf) - 1;
	tm->tm_year = (tc[TC_YEA] & 0x7f) + RTC_MIN_YEAR_OFFSET;
	tm->tm_wday = (div_s64(rtc_tm_to_time64(tm), 86400) + 4) % 7;

	return 0;
}

static int mt6685_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *r = dev_get_drvdata(dev);
	u16 tc[TC_NUM];
	int i, ret = 0;

	if (tm->tm_year < RTC_MIN_YEAR_OFFSET || tm->tm_year > RTC_MIN_YEAR_OFFSET + 127)
		return -EINVAL;

	tc[TC_SEC] = tm->tm_sec;
	tc[TC_MIN] = tm->tm_min;
	tc[TC_HOU] = tm->tm_hour;
	tc[TC_DOM] = tm->tm_mday;
	tc[TC_DOW] = tm->tm_wday + 1;
	tc[TC_MTH] = tm->tm_mon + 1;
	tc[TC_YEA] = tm->tm_year - RTC_MIN_YEAR_OFFSET;

	mutex_lock(&r->lock);
	mt6685_rtc_clocks(r, true);
	for (i = 0; i < TC_NUM && !ret; i++)
		ret = mt6685_rtc_write16(r, RTC_TC_SEC + 2 * i, tc[i]);
	if (!ret)
		ret = mt6685_rtc_write_trigger(r);
	mt6685_rtc_clocks(r, false);
	mutex_unlock(&r->lock);

	return ret;
}

/* Alarm registers share their upper bits with PMIC calibration/spare data. */
static const u16 mt6685_time_masks[TC_NUM] = {
	0x3f, 0x3f, 0x1f, 0x1f, 0x7, 0xf, 0x7f,
};

static int mt6685_rtc_alarm_enable(struct mt6685_rtc *r, bool enable)
{
	u16 val;
	int ret = mt6685_rtc_read16(r, RTC_IRQ_EN, &val);

	if (!ret) {
		val &= ~RTC_AL_EN;
		if (enable)
			val |= RTC_AL_EN;
		ret = mt6685_rtc_write16(r, RTC_IRQ_EN, val);
	}
	if (!ret)
		ret = mt6685_rtc_write_trigger(r);
	return ret;
}

static int mt6685_rtc_alarm_irq_enable(struct device *dev, unsigned int enable)
{
	struct mt6685_rtc *r = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&r->lock);
	mt6685_rtc_clocks(r, true);
	ret = mt6685_rtc_alarm_enable(r, enable);
	mt6685_rtc_clocks(r, false);
	mutex_unlock(&r->lock);
	return ret;
}

static int mt6685_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6685_rtc *r = dev_get_drvdata(dev);
	u16 tc[TC_NUM], enabled;
	int i, ret;

	mutex_lock(&r->lock);
	ret = mt6685_rtc_read16(r, RTC_IRQ_EN, &enabled);
	for (i = 0; !ret && i < TC_NUM; i++)
		ret = mt6685_rtc_read16(r, RTC_AL_SEC + 2 * i, &tc[i]);
	mutex_unlock(&r->lock);
	if (ret)
		return ret;

	alm->time.tm_sec = tc[TC_SEC] & 0x3f;
	alm->time.tm_min = tc[TC_MIN] & 0x3f;
	alm->time.tm_hour = tc[TC_HOU] & 0x1f;
	alm->time.tm_mday = tc[TC_DOM] & 0x1f;
	alm->time.tm_mon = (tc[TC_MTH] & 0xf) - 1;
	alm->time.tm_year = (tc[TC_YEA] & 0x7f) + RTC_MIN_YEAR_OFFSET;
	alm->enabled = !!(enabled & RTC_AL_EN);
	/* IRQ_STA is read-to-clear; never consume an interrupt from read_alarm. */
	alm->pending = 0;
	return 0;
}

static int mt6685_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6685_rtc *r = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	u16 tc[TC_NUM] = { tm->tm_sec, tm->tm_min, tm->tm_hour,
			   tm->tm_mday, 0, tm->tm_mon + 1,
			   tm->tm_year - RTC_MIN_YEAR_OFFSET };
	u16 val;
	int i, ret;

	mutex_lock(&r->lock);
	mt6685_rtc_clocks(r, true);
	ret = mt6685_rtc_alarm_enable(r, false);
	/* IRQ_STA is read-to-clear: drop a stale alarm */
	if (!ret)
		ret = mt6685_rtc_read16(r, RTC_IRQ_STA, &val);
	for (i = 0; !ret && i < TC_NUM; i++) {
		ret = mt6685_rtc_read16(r, RTC_AL_SEC + 2 * i, &val);
		if (ret)
			break;
		val = (val & ~mt6685_time_masks[i]) | (tc[i] & mt6685_time_masks[i]);
		ret = mt6685_rtc_write16(r, RTC_AL_SEC + 2 * i, val);
	}
	if (!ret)
		ret = mt6685_rtc_write16(r, RTC_AL_MASK, BIT(4)); /* ignore weekday */
	if (!ret)
		ret = mt6685_rtc_alarm_enable(r, alm->enabled);
	mt6685_rtc_clocks(r, false);
	mutex_unlock(&r->lock);
	return ret;
}

static irqreturn_t mt6685_rtc_irq(int irq, void *data)
{
	struct mt6685_rtc *r = data;
	u16 status;
	unsigned int top;
	int ret;

	mutex_lock(&r->lock);
	mt6685_rtc_clocks(r, true);
	ret = mt6685_rtc_read16(r, RTC_IRQ_STA, &status);
	if (!ret)
		ret = regmap_read(r->regmap, SCK_TOP_INT_STATUS0, &top);
	if (!ret)
		ret = regmap_write(r->regmap, SCK_TOP_INT_STATUS0, top & BIT(0));
	if (!ret)
		ret = regmap_read(r->regmap, SCK_TOP_INT_STATUS0, &top);
	if (!ret && (top & BIT(0))) {
		/* not cleared yet: retry once after the status settles */
		usleep_range(70, 100);
		ret = regmap_write(r->regmap, SCK_TOP_INT_STATUS0, BIT(0));
	}
	if (!ret && (status & RTC_AL_EN)) {
		ret = mt6685_rtc_write16(r, RTC_BBPU, RTC_BBPU_KEY | RTC_BBPU_PWREN);
		if (!ret)
			ret = mt6685_rtc_alarm_enable(r, false);
		if (!ret)
			ret = mt6685_rtc_write16(r, RTC_BBPU, RTC_BBPU_KEY |
						 RTC_BBPU_PWREN | RTC_BBPU_RESET_AL);
		if (!ret)
			ret = mt6685_rtc_write_trigger(r);
	}
	mt6685_rtc_clocks(r, false);
	mutex_unlock(&r->lock);
	if (ret) {
		dev_err_ratelimited(r->rtc->dev.parent, "alarm IRQ: %d\n", ret);
		return IRQ_NONE;
	}
	if (!(status & RTC_AL_EN))
		return IRQ_NONE;
	rtc_update_irq(r->rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static void mt6685_rtc_clear_wake(void *data)
{
	struct mt6685_rtc *r = data;

	dev_pm_clear_wake_irq(r->rtc->dev.parent);
	device_init_wakeup(r->rtc->dev.parent, false);
	regmap_update_bits(r->regmap, SCK_TOP_INT_CON0, BIT(0), 0);
}

static const struct rtc_class_ops mt6685_rtc_ops = {
	.read_time = mt6685_rtc_read_time,
	.set_time = mt6685_rtc_set_time,
	.read_alarm = mt6685_rtc_read_alarm,
	.set_alarm = mt6685_rtc_set_alarm,
	.alarm_irq_enable = mt6685_rtc_alarm_irq_enable,
};

static const struct regmap_config mt6685_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
	.fast_io = true,
};

static int mt6685_rtc_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct mt6685_rtc *r;
	int irq, ret;

	r = devm_kzalloc(dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &r->lock);
	if (ret)
		return ret;
	spmi_device_set_drvdata(sdev, r);

	r->regmap = devm_regmap_init_spmi_ext(sdev, &mt6685_regmap_config);
	if (IS_ERR(r->regmap))
		return dev_err_probe(dev, PTR_ERR(r->regmap), "regmap\n");

	r->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(r->rtc))
		return PTR_ERR(r->rtc);
	r->rtc->ops = &mt6685_rtc_ops;
	r->rtc->range_min = mktime64(1968, 1, 1, 0, 0, 0);
	r->rtc->range_max = mktime64(2095, 12, 31, 23, 59, 59);

	/* without an interrupt the RTC only keeps time */
	irq = of_irq_get(dev->of_node, 0);
	if (irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6685_rtc_irq,
						IRQF_ONESHOT, "mt6685-rtc", r);
		if (ret)
			return dev_err_probe(dev, ret, "alarm IRQ\n");
		ret = device_init_wakeup(dev, true);
		if (ret)
			return ret;
		ret = dev_pm_set_wake_irq(dev, irq);
		if (ret) {
			device_init_wakeup(dev, false);
			return ret;
		}
		ret = devm_add_action_or_reset(dev, mt6685_rtc_clear_wake, r);
		if (ret)
			return ret;
		ret = regmap_update_bits(r->regmap, SCK_TOP_INT_CON0, BIT(0), BIT(0));
		if (ret)
			return ret;
	} else {
		clear_bit(RTC_FEATURE_ALARM, r->rtc->features);
	}

	return devm_rtc_register_device(r->rtc);
}

static const struct of_device_id mt6685_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6685" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6685_rtc_of_match);

static struct spmi_driver mt6685_rtc_driver = {
	.driver = {
		.name = "rtc-mt6685",
		.of_match_table = mt6685_rtc_of_match,
	},
	.probe = mt6685_rtc_probe,
};
module_spmi_driver(mt6685_rtc_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6685 RTC (SPMI)");
MODULE_LICENSE("GPL");
