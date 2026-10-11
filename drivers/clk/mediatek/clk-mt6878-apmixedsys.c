// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 * 		 Chuan-wen Chen <chuan-wen.chen@mediatek.com>
 * Copyright (c) 2025 Igor Belwon <igor.belwon@mentallysanemainliners.org>
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mt6878-apmixedsys.h>
#include <linux/suspend.h>

#include "clk-mtk.h"
#include "clk-pll.h"

/* APMIXEDSYS PLL control register offsets */
#define AP_PLL_CON3		0x00C
#define APLL1_TUNER_CON0	0x040
#define APLL2_TUNER_CON0	0x044
#define ARMPLL_LL_CON0		0x204
#define ARMPLL_LL_CON1		0x208
#define ARMPLL_LL_CON2		0x20C
#define ARMPLL_LL_CON3		0x210
#define ARMPLL_BL_CON0		0x214
#define ARMPLL_BL_CON1		0x218
#define ARMPLL_BL_CON2		0x21C
#define ARMPLL_BL_CON3		0x220
#define CCIPLL_CON0		0x224
#define CCIPLL_CON1		0x228
#define CCIPLL_CON2		0x22C
#define CCIPLL_CON3		0x230
#define MAINPLL_CON0		0x304
#define MAINPLL_CON1		0x308
#define MAINPLL_CON2		0x30C
#define MAINPLL_CON3		0x310
#define UNIVPLL_CON0		0x314
#define UNIVPLL_CON1		0x318
#define UNIVPLL_CON2		0x31C
#define UNIVPLL_CON3		0x320
#define MSDCPLL_CON0		0x35C
#define MSDCPLL_CON1		0x360
#define MSDCPLL_CON2		0x364
#define MSDCPLL_CON3		0x368
#define MMPLL_CON0		0x324
#define MMPLL_CON1		0x328
#define MMPLL_CON2		0x32C
#define MMPLL_CON3		0x330
#define UFSPLL_CON0		0x36C
#define UFSPLL_CON1		0x370
#define UFSPLL_CON2		0x374
#define UFSPLL_CON3		0x378
#define APLL1_CON0		0x334
#define APLL1_CON1		0x338
#define APLL1_CON2		0x33C
#define APLL1_CON3		0x340
#define APLL1_CON4		0x344
#define APLL2_CON0		0x348
#define APLL2_CON1		0x34C
#define APLL2_CON2		0x350
#define APLL2_CON3		0x354
#define APLL2_CON4		0x358

#define PLLEN_ALL	0x070
#define PLLEN_ALL_SET	0x074
#define PLLEN_ALL_CLR	0x078
#define PLLRSTB_ALL	0x080

/* Hardware voter: AP enable votes (+8: reset votes) and their completion */
#define HWV_PLL_SET		0x0038
#define HWV_PLL_CLR		0x003c
#define HWV_PLL_RST_OFS		0x8
#define HWV_PLL_DONE		0x1c1c
#define HWV_PLL_RST_DONE	0x1c20
#define HWV_PLL_LATCH_US	100000
#define HWV_PLL_DONE_US		5000000

#define MT6878_PLL_FMAX		(3800UL * MHZ)
#define MT6878_PLL_FMIN		(1500UL * MHZ)
#define MT6878_INTEGER_BITS	8

/*
 * One enable bit per PLL in PLLEN_ALL, with SET/CLR aliases. The second
 * argument is the PLL's PLLRSTB_ALL bit; it is unused because none of these
 * PLLs has a reset bar. The PCW change bit lives in CON1.
 */
#define PLL_SETCLR(_id, _name, _en_bit,				\
		   _rstb_bit, _flags, _pd_reg,			\
		   _pd_shift, _tuner_reg, _tuner_en_reg,	\
		   _tuner_en_bit, _pcw_reg, _pcw_shift,		\
		   _pcwbits) {					\
	.id = _id,						\
	.name = _name,						\
	.reg = 0,						\
	.en_reg = PLLEN_ALL,					\
	.en_set_reg = PLLEN_ALL_SET,				\
	.en_clr_reg = PLLEN_ALL_CLR,				\
	.pll_en_bit = _en_bit,					\
	.ops = &mtk_pll_setclr_ops,				\
	.flags = _flags,					\
	.fmax = MT6878_PLL_FMAX,				\
	.fmin = MT6878_PLL_FMIN,				\
	.pd_reg = _pd_reg,					\
	.pcw_chg_reg = _pd_reg,					\
	.pd_shift = _pd_shift,					\
	.tuner_reg = _tuner_reg,				\
	.tuner_en_reg = _tuner_en_reg,			\
	.tuner_en_bit = _tuner_en_bit,				\
	.pcw_reg = _pcw_reg,					\
	.pcw_shift = _pcw_shift,				\
	.pcwbits = _pcwbits,					\
	.pcwibits = MT6878_INTEGER_BITS,			\
}

/*
 * PLLs shared with other processors. They are switched by voting through the
 * hardware voter: an enable vote and, once the PLL runs, a reset release
 * vote. PLLEN_ALL and PLLRSTB_ALL show the aggregate state.
 */
#define PLL_HWV(_id, _name, _reg, _en_bit, _flags, _con1) {	\
	.id = _id,						\
	.name = _name,						\
	.reg = _reg,						\
	.flags = _flags,					\
	.fmax = MT6878_PLL_FMAX,				\
	.fmin = MT6878_PLL_FMIN,				\
	.pd_reg = _con1,					\
	.pd_shift = 24,						\
	.pcw_reg = _con1,					\
	.pcw_chg_reg = _con1,					\
	.pcwbits = 22,						\
	.pcwibits = MT6878_INTEGER_BITS,			\
	.en_reg = PLLEN_ALL,					\
	.pll_en_bit = _en_bit,					\
}

struct mtk_pll_desc {
	const struct mtk_pll_data *clks;
	size_t num_clks;
};

static const struct mtk_pll_data apmixed_plls[] = {
	PLL_SETCLR(CLK_APMIXED_ARMPLL_LL, "armpll-ll",
		9, 0, PLL_AO,
		ARMPLL_LL_CON1, 24/*pd*/,
		0, 0, 0/*tuner*/,
		ARMPLL_LL_CON1, 0, 22/*pcw*/),
	PLL_SETCLR(CLK_APMIXED_ARMPLL_BL, "armpll-bl",
		8, 0, PLL_AO,
		ARMPLL_BL_CON1, 24/*pd*/,
		0, 0, 0/*tuner*/,
		ARMPLL_BL_CON1, 0, 22/*pcw*/),
	PLL_SETCLR(CLK_APMIXED_CCIPLL, "ccipll",
		7, 0, PLL_AO,
		CCIPLL_CON1, 24/*pd*/,
		0, 0, 0/*tuner*/,
		CCIPLL_CON1, 0, 22/*pcw*/),
	PLL_HWV(CLK_APMIXED_MAINPLL, "mainpll", MAINPLL_CON0, 6, PLL_AO,
		MAINPLL_CON1),
	PLL_HWV(CLK_APMIXED_UNIVPLL, "univpll", UNIVPLL_CON0, 5, 0, UNIVPLL_CON1),
	PLL_SETCLR(CLK_APMIXED_MSDCPLL, "msdcpll",
		4, 0, 0,
		MSDCPLL_CON1, 24/*pd*/,
		0, 0, 0/*tuner*/,
		MSDCPLL_CON1, 0, 22/*pcw*/),
	PLL_HWV(CLK_APMIXED_MMPLL, "mmpll", MMPLL_CON0, 3, 0, MMPLL_CON1),
	PLL_SETCLR(CLK_APMIXED_UFSPLL, "ufspll",
		2, 0, 0,
		UFSPLL_CON1, 24/*pd*/,
		0, 0, 0/*tuner*/,
		UFSPLL_CON1, 0, 22/*pcw*/),
	PLL_SETCLR(CLK_APMIXED_APLL1, "apll1",
		1, 0, 0,
		APLL1_CON1, 24/*pd*/,
		APLL1_TUNER_CON0, AP_PLL_CON3, 0/*tuner*/,
		APLL1_CON2, 0, 32/*pcw*/),
	PLL_SETCLR(CLK_APMIXED_APLL2, "apll2",
		0, 0, 0,
		APLL2_CON1, 24/*pd*/,
		APLL2_TUNER_CON0, AP_PLL_CON3, 1/*tuner*/,
		APLL2_CON2, 0, 32/*pcw*/),
};

static const struct mtk_pll_desc apmixed_desc = {
	.clks = apmixed_plls,
	.num_clks = ARRAY_SIZE(apmixed_plls),
};

struct mt6878_hwv_pll {
	struct mtk_clk_pll pll;
	void __iomem *base;
	struct regmap *hwv;
	u32 en_mask;
	u32 rst_mask;
	/* Our votes are kept on unprepare unless explicitly released. */
	bool release_ok;
	/* Our votes were released by the last unprepare. */
	bool released;
};

static struct mt6878_hwv_pll *mt6878_mmpll;
static struct mt6878_hwv_pll *mt6878_univpll;

static struct mt6878_hwv_pll *to_hwv_pll(struct clk_hw *hw)
{
	return container_of(to_mtk_clk_pll(hw), struct mt6878_hwv_pll, pll);
}

static bool mt6878_hwv_pll_done(struct mt6878_hwv_pll *p, bool reset, bool on)
{
	u32 mask = reset ? p->rst_mask : p->en_mask;
	u32 val;

	if (regmap_read(p->hwv, reset ? HWV_PLL_RST_DONE : HWV_PLL_DONE, &val) ||
	    !(val & mask))
		return false;

	/* Releasing our vote need not turn the PLL off: others may vote */
	if (!on)
		return true;

	return readl(p->base + (reset ? PLLRSTB_ALL : PLLEN_ALL)) & mask;
}

static int mt6878_hwv_pll_vote(struct mt6878_hwv_pll *p, bool reset, bool on)
{
	u32 ofs = reset ? HWV_PLL_RST_OFS : 0;
	u32 mask = reset ? p->rst_mask : p->en_mask;
	bool done;
	u32 val;
	int ret;

	ret = regmap_write(p->hwv, (on ? HWV_PLL_SET : HWV_PLL_CLR) + ofs, mask);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(p->hwv, HWV_PLL_SET + ofs, val,
				       !!(val & mask) == on, 1, HWV_PLL_LATCH_US);
	if (ret)
		return ret;

	return read_poll_timeout(mt6878_hwv_pll_done, done, done, 1,
				 HWV_PLL_DONE_US, false, p, reset, on);
}

static int mt6878_hwv_pll_prepare(struct clk_hw *hw)
{
	struct mt6878_hwv_pll *p = to_hwv_pll(hw);
	int ret;

	/* A new UNIVPLL user after its s2idle release aborts that sleep. */
	if (READ_ONCE(p->released)) {
		WRITE_ONCE(p->released, false);
		if (p == mt6878_univpll)
			pm_system_wakeup();
	}

	ret = mt6878_hwv_pll_vote(p, false, true);
	if (ret)
		goto err;

	udelay(20);

	ret = mt6878_hwv_pll_vote(p, true, true);
	if (ret)
		goto err;

	return 0;
err:
	pr_err("%s: hardware voter timeout: %d\n", clk_hw_get_name(hw), ret);
	return ret;
}

/*
 * The boot loader leaves these PLLs running for other processors and does
 * not vote for them, so a dropped AP vote may stop a PLL another processor
 * still needs. Keep the votes unless the caller explicitly allows release.
 */
static void mt6878_hwv_pll_unprepare(struct clk_hw *hw)
{
	struct mt6878_hwv_pll *p = to_hwv_pll(hw);
	int ret;

	if (!READ_ONCE(p->release_ok))
		return;

	ret = mt6878_hwv_pll_vote(p, true, false);
	if (!ret)
		ret = mt6878_hwv_pll_vote(p, false, false);
	if (!ret)
		WRITE_ONCE(p->released, true);
	else
		pr_err("%s: hardware voter release timeout: %d\n",
		       clk_hw_get_name(hw), ret);
}

static int mt6878_hwv_pll_is_prepared(struct clk_hw *hw)
{
	struct mt6878_hwv_pll *p = to_hwv_pll(hw);

	return !!(readl(p->pll.en_addr) & p->en_mask);
}

static const struct clk_ops mt6878_hwv_pll_ops = {
	.prepare	= mt6878_hwv_pll_prepare,
	.unprepare	= mt6878_hwv_pll_unprepare,
	.is_prepared	= mt6878_hwv_pll_is_prepared,
	.recalc_rate	= mtk_pll_recalc_rate,
	.determine_rate	= mtk_pll_determine_rate,
	.set_rate	= mtk_pll_set_rate,
};

static struct clk_hw *mt6878_hwv_pll_register(struct device *dev,
					      const struct mtk_pll_data *data,
					      void __iomem *base,
					      struct regmap *hwv)
{
	struct mt6878_hwv_pll *p;
	struct clk_hw *hw;
	/* PLLRSTB_ALL bits: MMPLL 0, UNIVPLL 1, MAINPLL 2 */
	unsigned int rst_bit = data->id == CLK_APMIXED_MAINPLL ? 2 :
			       data->id == CLK_APMIXED_UNIVPLL ? 1 : 0;

	/* Not devm: the clock stays registered if the probe fails later. */
	p = kzalloc_obj(*p);
	if (!p)
		return ERR_PTR(-ENOMEM);

	p->base = base;
	p->hwv = hwv;
	p->en_mask = BIT(data->pll_en_bit);
	p->rst_mask = BIT(rst_bit);
	p->pll.dev = dev;

	hw = mtk_clk_register_pll_ops(&p->pll, data, base, &mt6878_hwv_pll_ops);
	if (IS_ERR(hw)) {
		kfree(p);
		return hw;
	}

	if (data->id == CLK_APMIXED_MMPLL)
		mt6878_mmpll = p;
	else if (data->id == CLK_APMIXED_UNIVPLL)
		mt6878_univpll = p;

	return hw;
}

/*
 * The root file system lives on UFS, whose controller and PHY run from
 * UFSPLL. Hold it from probe until the UFS host driver releases it after
 * shutting its link and reference clock down, and takes it back on resume.
 */
static DEFINE_MUTEX(mt6878_ufspll_lock);
static struct clk *mt6878_ufspll;
static bool mt6878_ufspll_held;

int mt6878_ufspll_hold(void)
{
	int ret = 0;

	mutex_lock(&mt6878_ufspll_lock);
	if (!mt6878_ufspll) {
		ret = -ENODEV;
	} else if (!mt6878_ufspll_held) {
		ret = clk_prepare_enable(mt6878_ufspll);
		mt6878_ufspll_held = !ret;
	}
	mutex_unlock(&mt6878_ufspll_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(mt6878_ufspll_hold);

void mt6878_ufspll_release(void)
{
	mutex_lock(&mt6878_ufspll_lock);
	if (mt6878_ufspll_held) {
		clk_disable_unprepare(mt6878_ufspll);
		mt6878_ufspll_held = false;
	}
	mutex_unlock(&mt6878_ufspll_lock);
}
EXPORT_SYMBOL_GPL(mt6878_ufspll_release);

static int mt6878_ufspll_init(struct clk_hw *hw)
{
	struct clk *clk;
	int ret;

	clk = clk_hw_get_clk(hw, "ufspll-hold");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = clk_prepare_enable(clk);
	if (ret) {
		clk_put(clk);
		return ret;
	}

	mutex_lock(&mt6878_ufspll_lock);
	mt6878_ufspll = clk;
	mt6878_ufspll_held = true;
	mutex_unlock(&mt6878_ufspll_lock);

	return 0;
}

/*
 * UNIVPLL feeds most peripheral clocks. Hold it from probe; in s2idle the
 * low-power driver releases our votes once every other user is gone, so
 * that the PLL can stop in deep sleep.
 */
static DEFINE_MUTEX(mt6878_univpll_lock);
static struct clk *mt6878_univpll_hold;
static bool mt6878_univpll_held;

int mt6878_univpll_sleep_release(void)
{
	struct mt6878_hwv_pll *p = mt6878_univpll;
	int ret = 0;

	mutex_lock(&mt6878_univpll_lock);
	if (!mt6878_univpll_held) {
		ret = -ENODEV;
		goto out;
	}

	WRITE_ONCE(p->released, false);
	WRITE_ONCE(p->release_ok, true);
	clk_unprepare(mt6878_univpll_hold);
	WRITE_ONCE(p->release_ok, false);

	if (READ_ONCE(p->released)) {
		mt6878_univpll_held = false;
	} else {
		/* Still in use, or the release failed: keep the hold. */
		ret = clk_prepare(mt6878_univpll_hold);
		mt6878_univpll_held = !ret;
		if (!ret)
			ret = -EBUSY;
	}
out:
	mutex_unlock(&mt6878_univpll_lock);

	return ret;
}

int mt6878_univpll_sleep_restore(void)
{
	int ret = 0;

	mutex_lock(&mt6878_univpll_lock);
	if (!mt6878_univpll_hold) {
		ret = -ENODEV;
	} else if (!mt6878_univpll_held) {
		WRITE_ONCE(mt6878_univpll->released, false);
		ret = clk_prepare(mt6878_univpll_hold);
		mt6878_univpll_held = !ret;
	}
	mutex_unlock(&mt6878_univpll_lock);

	return ret;
}

static int mt6878_univpll_init(struct clk_hw *hw)
{
	struct clk *clk;
	int ret;

	clk = clk_hw_get_clk(hw, "univpll-hold");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = clk_prepare(clk);
	if (ret) {
		clk_put(clk);
		return ret;
	}

	mutex_lock(&mt6878_univpll_lock);
	mt6878_univpll_hold = clk;
	mt6878_univpll_held = true;
	mutex_unlock(&mt6878_univpll_lock);

	return 0;
}

static int clk_mt6878_apmixed_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct clk_hw_onecell_data *clk_data;
	const struct mtk_pll_desc *mcd;
	void __iomem *base;
	struct regmap *hwv;
	int i, r;

	mcd = device_get_match_data(dev);
	if (!mcd)
		return -EINVAL;

	hwv = syscon_regmap_lookup_by_phandle(node, "mediatek,hardware-voter");
	if (IS_ERR(hwv))
		return dev_err_probe(dev, PTR_ERR(hwv), "no hardware voter\n");

	base = of_iomap(node, 0);
	if (!base)
		return -ENOMEM;

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data) {
		iounmap(base);
		return -ENOMEM;
	}

	/*
	 * Registration prepares the critical PLLs, which may already vote.
	 * Keep everything registered on a later failure.
	 */
	for (i = 0; i < mcd->num_clks; i++) {
		const struct mtk_pll_data *data = &mcd->clks[i];
		struct clk_hw *hw;

		switch (data->id) {
		case CLK_APMIXED_MAINPLL:
		case CLK_APMIXED_UNIVPLL:
		case CLK_APMIXED_MMPLL:
			hw = mt6878_hwv_pll_register(dev, data, base, hwv);
			break;
		default:
			hw = mtk_clk_register_pll(dev, data, base);
			break;
		}
		if (IS_ERR(hw))
			return dev_err_probe(dev, PTR_ERR(hw),
					     "failed to register %s\n", data->name);

		clk_data->hws[data->id] = hw;
	}

	r = mt6878_ufspll_init(clk_data->hws[CLK_APMIXED_UFSPLL]);
	if (r)
		return dev_err_probe(dev, r, "failed to hold UFSPLL\n");

	r = mt6878_univpll_init(clk_data->hws[CLK_APMIXED_UNIVPLL]);
	if (r)
		return dev_err_probe(dev, r, "failed to hold UNIVPLL\n");

	r = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (r)
		return r;

	platform_set_drvdata(pdev, clk_data);

	return 0;
}

/*
 * MMPLL runs at boot without a vote from any processor. Vote for it once and
 * release that vote, so that the hardware voter takes it over and stops it
 * when no processor needs it. If a consumer holds MMPLL at this point, it
 * keeps running and our votes stay.
 */
static int __init clk_mt6878_mmpll_handoff(void)
{
	struct mt6878_hwv_pll *p = mt6878_mmpll;
	struct clk *clk;
	int ret;

	if (!p)
		return 0;

	clk = clk_hw_get_clk(&p->pll.hw, "handoff");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = clk_prepare_enable(clk);
	if (!ret) {
		WRITE_ONCE(p->release_ok, true);
		clk_disable_unprepare(clk);
		WRITE_ONCE(p->release_ok, false);
	}
	clk_put(clk);

	return ret;
}
late_initcall_sync(clk_mt6878_mmpll_handoff);

static const struct of_device_id of_match_clk_mt6878_apmixed[] = {
	{ .compatible = "mediatek,mt6878-apmixedsys", .data = &apmixed_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_apmixed);

static struct platform_driver clk_mt6878_apmixed_drv = {
	.probe = clk_mt6878_apmixed_probe,
	.driver = {
		.name = "clk-mt6878-apmixed",
		.of_match_table = of_match_clk_mt6878_apmixed,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(clk_mt6878_apmixed_drv);

MODULE_DESCRIPTION("MediaTek MT6878 apmixedsys clocks driver");
MODULE_LICENSE("GPL");
