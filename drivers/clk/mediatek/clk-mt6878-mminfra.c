// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 mminfra_config GCE clock gates
 *
 * The GCE gates are shared with the secure world and other processors and
 * are switched through the hardware voter (HWV). Each processor sets or
 * clears its own vote; the gate opens when any vote is set.
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#define HWV_CLR_OFS		0x4
#define HWV_LATCH_US		100000
#define HWV_DONE_US		5000000

struct mt6878_mminfra;

struct mt6878_gce_gate {
	struct clk_hw hw;
	struct mt6878_mminfra *mi;
	u32 hwv_set;
	u32 hwv_done;
	u32 cg_sta;
	u32 mask;
	bool prepared;
	bool voted;
};

struct mt6878_mminfra {
	void __iomem *base;
	struct regmap *hwv;
	/* Serializes the votes of .prepare and .suspend_noirq */
	struct mutex lock;
	struct mt6878_gce_gate gates[CLK_MMINFRA_CONFIG_NR_CLK];
};

static const struct mt6878_gce_gate_desc {
	const char *name;
	u32 hwv_set;
	u32 hwv_done;
	u32 cg_sta;
	u8 shift;
} mt6878_gce_gates[CLK_MMINFRA_CONFIG_NR_CLK] = {
	[CLK_MMINFRA_GCE_D] = { "mminfra_gce_d", 0x0, 0x1c00, 0x100, 0 },
	[CLK_MMINFRA_GCE_M] = { "mminfra_gce_m", 0x0, 0x1c00, 0x100, 1 },
	[CLK_MMINFRA_GCE_26M] = { "mminfra_gce_26m", 0x8, 0x1c04, 0x110, 17 },
};

static struct mt6878_gce_gate *to_gce_gate(struct clk_hw *hw)
{
	return container_of(hw, struct mt6878_gce_gate, hw);
}

/* The voter completes the request first, then the local gate opens. */
static bool mt6878_gce_gate_on(struct mt6878_gce_gate *gate, bool *done)
{
	u32 val;

	if (!*done) {
		if (regmap_read(gate->mi->hwv, gate->hwv_done, &val))
			return false;
		*done = val & gate->mask;
		if (!*done)
			return false;
	}

	return !(readl(gate->mi->base + gate->cg_sta) & gate->mask);
}

static int mt6878_gce_gate_prepare(struct clk_hw *hw)
{
	struct mt6878_gce_gate *gate = to_gce_gate(hw);
	struct mt6878_mminfra *mi = gate->mi;
	bool done = false, on;
	u32 val;
	int ret;

	mutex_lock(&mi->lock);

	ret = regmap_write(mi->hwv, gate->hwv_set, gate->mask);
	if (ret)
		goto out;

	ret = regmap_read_poll_timeout(mi->hwv, gate->hwv_set, val,
				       val & gate->mask, 1, HWV_LATCH_US);
	if (ret)
		goto out;

	ret = read_poll_timeout(mt6878_gce_gate_on, on, on, 1, HWV_DONE_US,
				false, gate, &done);
	if (ret)
		goto out;

	gate->voted = true;
	gate->prepared = true;
out:
	mutex_unlock(&mi->lock);
	if (ret)
		pr_err("%s: hardware voter timeout: %d\n", clk_hw_get_name(hw), ret);

	return ret;
}

/*
 * The secure world uses the GCE as well, and does not vote for it. Keep our
 * vote until system suspend instead of gating the GCE under it.
 */
static void mt6878_gce_gate_unprepare(struct clk_hw *hw)
{
	struct mt6878_gce_gate *gate = to_gce_gate(hw);

	mutex_lock(&gate->mi->lock);
	gate->prepared = false;
	mutex_unlock(&gate->mi->lock);
}

static int mt6878_gce_gate_is_prepared(struct clk_hw *hw)
{
	return to_gce_gate(hw)->prepared;
}

static const struct clk_ops mt6878_gce_gate_ops = {
	.prepare = mt6878_gce_gate_prepare,
	.unprepare = mt6878_gce_gate_unprepare,
	.is_prepared = mt6878_gce_gate_is_prepared,
};

static int mt6878_gce_gate_release(struct mt6878_gce_gate *gate)
{
	struct regmap *hwv = gate->mi->hwv;
	u32 clr = gate->hwv_set + HWV_CLR_OFS;
	u32 val;
	int ret;

	/* A read of the CLR register wakes the voter up first. */
	ret = regmap_read(hwv, clr, &val);
	if (!ret)
		ret = regmap_write(hwv, clr, gate->mask);
	if (!ret)
		ret = regmap_read_poll_timeout(hwv, gate->hwv_set, val,
					       !(val & gate->mask), 1,
					       HWV_LATCH_US);
	if (!ret)
		ret = regmap_read_poll_timeout(hwv, gate->hwv_done, val,
					       val & gate->mask, 1, HWV_DONE_US);

	return ret;
}

/* Drop the votes of the gates nobody uses before MM_INFRA powers off. */
static int mt6878_mminfra_suspend_noirq(struct device *dev)
{
	struct mt6878_mminfra *mi = dev_get_drvdata(dev);
	int i, ret = 0;

	mutex_lock(&mi->lock);
	for (i = 0; i < ARRAY_SIZE(mi->gates); i++) {
		struct mt6878_gce_gate *gate = &mi->gates[i];

		if (!gate->voted || gate->prepared)
			continue;

		ret = mt6878_gce_gate_release(gate);
		if (ret) {
			dev_err(dev, "%s: hardware voter timeout: %d\n",
				clk_hw_get_name(&gate->hw), ret);
			break;
		}
		gate->voted = false;
	}
	mutex_unlock(&mi->lock);

	return ret;
}

static int mt6878_mminfra_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clk_data;
	struct mt6878_mminfra *mi;
	int i, ret;

	mi = devm_kzalloc(dev, sizeof(*mi), GFP_KERNEL);
	if (!mi)
		return -ENOMEM;

	clk_data = devm_kzalloc(dev, struct_size(clk_data, hws,
						 CLK_MMINFRA_CONFIG_NR_CLK),
				GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;

	mi->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mi->base))
		return PTR_ERR(mi->base);

	mi->hwv = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "mediatek,hardware-voter");
	if (IS_ERR(mi->hwv))
		return dev_err_probe(dev, PTR_ERR(mi->hwv),
				     "no hardware voter\n");

	ret = devm_mutex_init(dev, &mi->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, mi);

	/* The gate status registers are only accessible with MM_INFRA on. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	clk_data->num = CLK_MMINFRA_CONFIG_NR_CLK;
	for (i = 0; i < CLK_MMINFRA_CONFIG_NR_CLK; i++) {
		const struct mt6878_gce_gate_desc *desc = &mt6878_gce_gates[i];
		struct mt6878_gce_gate *gate = &mi->gates[i];
		const char *parent = "mminfra_ck";
		struct clk_init_data init = {
			.name = desc->name,
			.ops = &mt6878_gce_gate_ops,
			.parent_names = &parent,
			.num_parents = 1,
		};

		gate->mi = mi;
		gate->hwv_set = desc->hwv_set;
		gate->hwv_done = desc->hwv_done;
		gate->cg_sta = desc->cg_sta;
		gate->mask = BIT(desc->shift);
		gate->hw.init = &init;

		ret = devm_clk_hw_register(dev, &gate->hw);
		if (ret)
			return ret;

		clk_data->hws[i] = &gate->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clk_data);
}

static const struct dev_pm_ops mt6878_mminfra_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(mt6878_mminfra_suspend_noirq, NULL)
};

static const struct of_device_id of_match_clk_mt6878_mminfra[] = {
	{ .compatible = "mediatek,mt6878-mminfra-config" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_mminfra);

static struct platform_driver clk_mt6878_mminfra_drv = {
	.probe = mt6878_mminfra_probe,
	.driver = {
		.name = "clk-mt6878-mminfra",
		.of_match_table = of_match_clk_mt6878_mminfra,
		.pm = pm_sleep_ptr(&mt6878_mminfra_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(clk_mt6878_mminfra_drv);

MODULE_DESCRIPTION("MediaTek MT6878 mminfra_config GCE clocks driver");
MODULE_LICENSE("GPL");
