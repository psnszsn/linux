// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 camera subsystem clock gates
 *
 * Gate tables from the MediaTek downstream clk-mt6878-cam.c.
 *
 * The gate registers sit in the CAM_MAIN (camsys main, mraw), CAM_SUBA and
 * CAM_SUBB (raw, yuv) and CAM_VCORE power domains. Accessing them with the
 * domain off stalls the bus, so the gates are never touched as unused: the
 * power domains and the camera drivers switch them while powered.
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

#define GATE_CAM(_regs, _id, _name, _parent, _shift, _ops)		\
	GATE_MTK_FLAGS(_id, _name, _parent, _regs, _shift, _ops,	\
		       CLK_IGNORE_UNUSED)

static const struct mtk_gate_regs cam_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs cam_m1_cg_regs = {
	.set_ofs = 0x50,
	.clr_ofs = 0x54,
	.sta_ofs = 0x4c,
};

#define GATE_CAM_CG(_id, _name, _parent, _shift)			\
	GATE_CAM(&cam_cg_regs, _id, _name, _parent, _shift,		\
		 &mtk_clk_gate_ops_setclr)
#define GATE_CAM_M1(_id, _name, _parent, _shift)			\
	GATE_CAM(&cam_m1_cg_regs, _id, _name, _parent, _shift,		\
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate cam_m_clks[] = {
	/* CAM_M0 */
	GATE_CAM_CG(CLK_CAM_MAIN_LARB13, "cam_m_larb13", "cam_ck", 0),
	GATE_CAM_CG(CLK_CAM_MAIN_LARB14, "cam_m_larb14", "cam_ck", 1),
	GATE_CAM_CG(CLK_CAM_MAIN_LARB29, "cam_m_larb29", "cam_ck", 3),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM, "cam_m_cam", "cam_ck", 4),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM_SUBA, "cam_m_cam_suba", "cam_ck", 5),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM_SUBB, "cam_m_cam_subb", "cam_ck", 6),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM_MRAW, "cam_m_cam_mraw", "cam_ck", 8),
	GATE_CAM_CG(CLK_CAM_MAIN_CAMTG, "cam_m_camtg", "camtm_ck", 9),
	GATE_CAM_CG(CLK_CAM_MAIN_SENINF, "cam_m_seninf", "cam_ck", 10),
	GATE_CAM_CG(CLK_CAM_MAIN_CAMSV_TOP, "cam_m_camsv", "cam_ck", 11),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM2MM0_GALS, "cam_m_cam2mm0_gcon_0", "cam_ck", 16),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM2MM1_GALS, "cam_m_cam2mm1_gcon_0", "cam_ck", 17),
	GATE_CAM_CG(CLK_CAM_MAIN_CCUSYS, "cam_m_ccusys", "ccusys_ck", 20),
	GATE_CAM_CG(CLK_CAM_MAIN_CAM_ASG, "cam_m_cam_asg", "cam_ck", 27),
	/* CAM_M1 */
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_A_CON_1, "cam_m_camsv_a_con_1", "cam_ck", 0),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_B_CON_1, "cam_m_camsv_b_con_1", "cam_ck", 1),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_C_CON_1, "cam_m_camsv_c_con_1", "cam_ck", 2),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_D_CON_1, "cam_m_camsv_d_con_1", "cam_ck", 3),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_E_CON_1, "cam_m_camsv_e_con_1", "cam_ck", 4),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_CON_1, "cam_m_camsv_con_1", "cam_ck", 5),
};

static const struct mtk_clk_desc cam_m_mcd = {
	.clks = cam_m_clks,
	.num_clks = ARRAY_SIZE(cam_m_clks),
};

static const struct mtk_gate cam_mr_clks[] = {
	GATE_CAM_CG(CLK_CAM_MR_LARBX, "cam_mr_larbx", "cam_ck", 0),
	GATE_CAM_CG(CLK_CAM_MR_GALS, "cam_mr_gals", "cam_ck", 1),
	GATE_CAM_CG(CLK_CAM_MR_CAMTG, "cam_mr_camtg", "camtm_ck", 2),
	GATE_CAM_CG(CLK_CAM_MR_MRAW0, "cam_mr_mraw0", "cam_ck", 3),
	GATE_CAM_CG(CLK_CAM_MR_MRAW1, "cam_mr_mraw1", "cam_ck", 4),
	GATE_CAM_CG(CLK_CAM_MR_MRAW2, "cam_mr_mraw2", "cam_ck", 5),
	GATE_CAM_CG(CLK_CAM_MR_MRAW3, "cam_mr_mraw3", "cam_ck", 6),
	GATE_CAM_CG(CLK_CAM_MR_PDA0, "cam_mr_pda0", "cam_ck", 7),
	GATE_CAM_CG(CLK_CAM_MR_PDA1, "cam_mr_pda1", "cam_ck", 8),
};

static const struct mtk_clk_desc cam_mr_mcd = {
	.clks = cam_mr_clks,
	.num_clks = ARRAY_SIZE(cam_mr_clks),
};

static const struct mtk_gate cam_ra_clks[] = {
	GATE_CAM_CG(CLK_CAM_RA_LARBX, "cam_ra_larbx", "cam_ck", 0),
	GATE_CAM_CG(CLK_CAM_RA_CAM, "cam_ra_cam", "cam_ck", 1),
	GATE_CAM_CG(CLK_CAM_RA_CAMTG, "cam_ra_camtg", "cam_ck", 2),
	GATE_CAM_CG(CLK_CAM_RA_RAW2MM_GALS, "cam_ra_raw2mm_gals", "cam_ck", 3),
	GATE_CAM_CG(CLK_CAM_RA_YUV2RAW2MM_GALS, "cam_ra_yuv2raw2mm", "cam_ck", 4),
};

static const struct mtk_clk_desc cam_ra_mcd = {
	.clks = cam_ra_clks,
	.num_clks = ARRAY_SIZE(cam_ra_clks),
};

static const struct mtk_gate cam_rb_clks[] = {
	GATE_CAM_CG(CLK_CAM_RB_LARBX, "cam_rb_larbx", "cam_ck", 0),
	GATE_CAM_CG(CLK_CAM_RB_CAM, "cam_rb_cam", "cam_ck", 1),
	GATE_CAM_CG(CLK_CAM_RB_CAMTG, "cam_rb_camtg", "cam_ck", 2),
	GATE_CAM_CG(CLK_CAM_RB_RAW2MM_GALS, "cam_rb_raw2mm_gals", "cam_ck", 3),
	GATE_CAM_CG(CLK_CAM_RB_YUV2RAW2MM_GALS, "cam_rb_yuv2raw2mm", "cam_ck", 4),
};

static const struct mtk_clk_desc cam_rb_mcd = {
	.clks = cam_rb_clks,
	.num_clks = ARRAY_SIZE(cam_rb_clks),
};

static const struct mtk_gate cam_ya_clks[] = {
	GATE_CAM_CG(CLK_CAM_YA_LARBX, "cam_ya_larbx", "cam_ck", 0),
	GATE_CAM_CG(CLK_CAM_YA_CAM, "cam_ya_cam", "cam_ck", 1),
	GATE_CAM_CG(CLK_CAM_YA_CAMTG, "cam_ya_camtg", "cam_ck", 2),
};

static const struct mtk_clk_desc cam_ya_mcd = {
	.clks = cam_ya_clks,
	.num_clks = ARRAY_SIZE(cam_ya_clks),
};

static const struct mtk_gate cam_yb_clks[] = {
	GATE_CAM_CG(CLK_CAM_YB_LARBX, "cam_yb_larbx", "cam_ck", 0),
	GATE_CAM_CG(CLK_CAM_YB_CAM, "cam_yb_cam", "cam_ck", 1),
	GATE_CAM_CG(CLK_CAM_YB_CAMTG, "cam_yb_camtg", "cam_ck", 2),
};

static const struct mtk_clk_desc cam_yb_mcd = {
	.clks = cam_yb_clks,
	.num_clks = ARRAY_SIZE(cam_yb_clks),
};

/* DCM disable controls: one read-modify-write register, 1 = clock on */
static const struct mtk_gate_regs cam_vcore_regs = {
	.set_ofs = 0x2c,
	.clr_ofs = 0x2c,
	.sta_ofs = 0x2c,
};

static const struct mtk_gate cam_vcore_clks[] = {
	GATE_CAM(&cam_vcore_regs, CLK_CAM_VCORE_C2MM0_DCM_DIS,
		 "cam_vcore_c2mm0_dis", "cam_ck", 0,
		 &mtk_clk_gate_ops_no_setclr_inv),
	GATE_CAM(&cam_vcore_regs, CLK_CAM_VCORE_MM0_DCM_DIS,
		 "cam_vcore_mm0_dis", "cam_ck", 1,
		 &mtk_clk_gate_ops_no_setclr_inv),
};

static const struct mtk_clk_desc cam_vcore_mcd = {
	.clks = cam_vcore_clks,
	.num_clks = ARRAY_SIZE(cam_vcore_clks),
};

static const struct of_device_id of_match_clk_mt6878_cam[] = {
	{ .compatible = "mediatek,mt6878-cam-vcore", .data = &cam_vcore_mcd },
	{ .compatible = "mediatek,mt6878-camsys-main", .data = &cam_m_mcd },
	{ .compatible = "mediatek,mt6878-camsys-mraw", .data = &cam_mr_mcd },
	{ .compatible = "mediatek,mt6878-camsys-rawa", .data = &cam_ra_mcd },
	{ .compatible = "mediatek,mt6878-camsys-rawb", .data = &cam_rb_mcd },
	{ .compatible = "mediatek,mt6878-camsys-yuva", .data = &cam_ya_mcd },
	{ .compatible = "mediatek,mt6878-camsys-yuvb", .data = &cam_yb_mcd },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_cam);

static struct platform_driver clk_mt6878_cam_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-cam",
		.of_match_table = of_match_clk_mt6878_cam,
	},
};
module_platform_driver(clk_mt6878_cam_drv);

MODULE_DESCRIPTION("MediaTek MT6878 camera subsystem clocks driver");
MODULE_LICENSE("GPL");
