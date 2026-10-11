// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 infracfg_ao clock gates used by the modem interface
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs infra1_cg_regs = {
	.set_ofs = 0x88,
	.clr_ofs = 0x8c,
	.sta_ofs = 0x94,
};

static const struct mtk_gate_regs infra2_cg_regs = {
	.set_ofs = 0xa4,
	.clr_ofs = 0xa8,
	.sta_ofs = 0xac,
};

static const struct mtk_gate_regs infra3_cg_regs = {
	.set_ofs = 0xc0,
	.clr_ofs = 0xc4,
	.sta_ofs = 0xc8,
};

static const struct mtk_gate_regs infra4_cg_regs = {
	.set_ofs = 0xe0,
	.clr_ofs = 0xe4,
	.sta_ofs = 0xe8,
};

#define GATE_INFRA(_id, _name, _parent, _regs, _shift)			\
	GATE_MTK(_id, _name, _parent, _regs, _shift, &mtk_clk_gate_ops_setclr)

/*
 * The boot loader leaves the CCIF channels running; only the modem driver
 * may stop them, after its shutdown handshake.
 */
#define GATE_INFRA_CCIF(_id, _name, _regs, _shift)			\
	GATE_MTK_FLAGS(_id, _name, "axi_ck", _regs, _shift,		\
		       &mtk_clk_gate_ops_setclr, CLK_IGNORE_UNUSED)

static const struct mtk_gate infra_clks[] = {
	GATE_INFRA_CCIF(CLK_IFRAO_CCIF1_AP, "ifrao_ccif1_ap", &infra1_cg_regs, 12),
	GATE_INFRA_CCIF(CLK_IFRAO_CCIF1_MD, "ifrao_ccif1_md", &infra1_cg_regs, 13),
	GATE_INFRA_CCIF(CLK_IFRAO_CCIF_AP, "ifrao_ccif_ap", &infra1_cg_regs, 23),
	GATE_INFRA_CCIF(CLK_IFRAO_CCIF_MD, "ifrao_ccif_md", &infra1_cg_regs, 26),
	GATE_INFRA(CLK_IFRAO_CLDMA_BCLK, "ifrao_cldmabclk", "axi_ck",
		   &infra2_cg_regs, 3),
	GATE_INFRA_CCIF(CLK_IFRAO_CCIF5_MD, "ifrao_ccif5_md", &infra3_cg_regs, 10),
	GATE_INFRA(CLK_IFRAO_DPMAIF_MAIN, "ifrao_dpmaif_main", "dpmaif_main_ck",
		   &infra3_cg_regs, 26),
	GATE_INFRA_CCIF(CLK_IFRAO_CCIF4_MD, "ifrao_ccif4_md", &infra3_cg_regs, 29),
	GATE_INFRA(CLK_IFRAO_RG_MMW_DPMAIF26M, "ifrao_dpmaif_26m", "f26m_ck",
		   &infra4_cg_regs, 17),
};

static const struct mtk_clk_desc infra_mcd = {
	.clks = infra_clks,
	.num_clks = ARRAY_SIZE(infra_clks),
};

static const struct of_device_id of_match_clk_mt6878_infracfg[] = {
	{ .compatible = "mediatek,mt6878-infracfg-ao", .data = &infra_mcd },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_infracfg);

static struct platform_driver clk_mt6878_infracfg_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-infracfg",
		.of_match_table = of_match_clk_mt6878_infracfg,
	},
};
module_platform_driver(clk_mt6878_infracfg_drv);

MODULE_DESCRIPTION("MediaTek MT6878 infracfg_ao clocks driver");
MODULE_LICENSE("GPL");
