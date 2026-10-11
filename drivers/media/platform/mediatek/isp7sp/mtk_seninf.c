// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek ISP 7sp (MT6878) SENINF: CSI-2 receiver (CSI PHY 3.1) + sensor
 * interface + mux / cam-mux routing towards CAMSV.
 *
 * CSI ports 0..2 in non-split (4D1C) mode, each either D-PHY (2 or 4 lanes)
 * or C-PHY (1..3 trios), one sensor per port.  One stream at a time: the
 * sensor whose link to its sink pad is enabled (VC0, RAW8/10/12) is routed
 * to the "camsv normal" path (seninf mux 4 -> cam-mux 0x20 -> CAMSV5 tag 2).
 * No efuse PHY calibration (vendor default HSRT codes), no test pattern
 * generator, no virtual channel split.
 *
 * The register programming follows the MediaTek GPL isp7sp driver
 * (github.com/NothingOSS/android_kernel_modules_nothing_mt6878,
 * mtkcam/camsys/isp7sp/cam):
 *   V  = mtk_csi_phy_3_1/mtk_cam-seninf-hw_phy_3_1.c
 *   VR = mtk_cam-seninf-route.c
 *   VD = mtk_cam-seninf-drv.c
 * C-PHY ports use the C-PHY branches of the same vendor functions.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>

#include "mtk_isp7sp.h"
#include "mtk_seninf_regs.h"

#define SENINF_NUM_SINKS	3	/* CSI ports 0..2 wired on MT6878 boards */
#define SENINF_PAD_SRC		SENINF_NUM_SINKS
#define SENINF_NUM_PADS		(SENINF_NUM_SINKS + 1)

/* seninf-top ("seninf") register space */
#define SENINF_IF(i)		(0x0200 + 0x1000 * (i))	/* ctrl / tg / test model */
#define SENINF_CSI2(i)		(0x0a00 + 0x1000 * (i))
#define SENINF_MUX(j)		(0x0d00 + 0x1000 * (j))
#define SENINF_CAM_MUX(k)	(0x17000 + 0x40 * (k))
#define SENINF_CAM_MUX_GCSR	0x17f00

/* csi-rx ("csi-rx") register space, per CSI port */
#define CSIRX_PORT(n)		(0x8000 * (n))
#define CSIRX_ANA_A		0x0000
#define CSIRX_ANA_B		0x1000
#define CSIRX_DPHY		0x2000
#define CSIRX_CPHY		0x3000
#define CSIRX_MAC_TOP		0x4000
#define CSIRX_MAC_CSI_A		0x5000
#define CSIRX_MAC_CSI_B		0x6000

#define SENINF_NUM_MUX		13	/* seninf-core mux-num */
#define SENINF_MUX_SV_NORMAL	4	/* mux-camsv-normal-range: SENINF_MUX5 */
#define SENINF_MUXVR_SV_NORMAL	0x20	/* muxvr-camsv-normal-range */
#define SENINF_CAMMUX_SV_NORMAL	0x20	/* cammux-camsv-normal-range (CAMSV5) */
#define SENINF_SRC_MIPI_SENSOR	0x8	/* mtk_cam-seninf-def.h, group 0 */
#define SENINF_IDLE_SRC_SEL	0x7f

#define SENINF_DPHY_SETTLE_NS	100	/* V DPHY_SETTLE_DEF */
/*
 * Default C-PHY data/clock settle time of the receiver, converted to csi
 * clock cycles without the "- 6" of settle_formula() (V csirx_dphy_init(),
 * csi_param.cphy_settle).
 */
#define SENINF_CPHY_SETTLE_NS	84
#define SENINF_MAX_DATA_RATE	4500000000ULL
#define SENINF_DPHY_TRAIL_SPEC	224	/* V DPHY_TRAIL_SPEC, UI */

struct mtk_seninf_port {
	bool is_cphy;
	unsigned int lanes;		/* D-PHY data lanes or C-PHY trios */
	u32 dphy_trail_ns;		/* "mediatek,dphy-trail-ns", 0 = HS trail off */
};

struct mtk_seninf_async {
	struct v4l2_async_connection base;
	unsigned int port;
};

struct mtk_seninf {
	struct device *dev;
	void __iomem *base;		/* seninf-top */
	void __iomem *csirx;		/* CSI RX PHY + MAC, all ports */
	struct clk_bulk_data *clks;
	int num_clks;
	struct clk *seninf_clk;		/* rate for the D-PHY settle count */

	struct v4l2_subdev sd;
	struct media_pad pads[SENINF_NUM_PADS];
	struct v4l2_async_notifier notifier;
	struct mtk_seninf_port ports[SENINF_NUM_SINKS];

	/* streaming state, under the subdev state lock */
	struct v4l2_subdev *sensor_sd;
	u32 sensor_pad;
	unsigned int active_port;
	/* sink whose sensor link is created enabled (lowest port in DT) */
	unsigned int default_port;
};

struct mtk_seninf_csi {
	void __iomem *ana_a, *ana_b, *dphy, *cphy, *mac_top, *csi_a, *csi_b;
	void __iomem *sen, *sen_csi2;
	unsigned int port, idx, lanes;
	bool is_cphy;
	u64 data_rate;			/* bps per lane (D-PHY), sps per trio (C-PHY) */
	u32 settle;
	u32 hs_trail;			/* D-PHY HS trail count, 0 = off */
	u32 dt;
};

static inline struct mtk_seninf *sd_to_seninf(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_seninf, sd);
}

#define SET(addr, field, val)	mtk_isp7sp_rmw(addr, field, val)
#define GET(addr, field)	mtk_isp7sp_field(addr, field)

static const struct {
	u32 code;
	u32 dt;
} mtk_seninf_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR8_1X8, 0x2a },
	{ MEDIA_BUS_FMT_SGBRG8_1X8, 0x2a },
	{ MEDIA_BUS_FMT_SGRBG8_1X8, 0x2a },
	{ MEDIA_BUS_FMT_SRGGB8_1X8, 0x2a },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, 0x2b },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, 0x2b },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, 0x2b },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, 0x2b },
	{ MEDIA_BUS_FMT_SBGGR12_1X12, 0x2c },
	{ MEDIA_BUS_FMT_SGBRG12_1X12, 0x2c },
	{ MEDIA_BUS_FMT_SGRBG12_1X12, 0x2c },
	{ MEDIA_BUS_FMT_SRGGB12_1X12, 0x2c },
};

static int mtk_seninf_code_to_dt(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_seninf_formats); i++)
		if (mtk_seninf_formats[i].code == code)
			return mtk_seninf_formats[i].dt;
	return -EINVAL;
}

static unsigned int mtk_seninf_dt_bpp(u32 dt)
{
	return dt == 0x2a ? 8 : dt == 0x2b ? 10 : 12;
}

/* ------------------------------------------------------------------------ */
/* CSI RX PHY / MAC (V mtk_cam_seninf_set_csi_mipi() and its helpers)      */
/* ------------------------------------------------------------------------ */

/* V settle_formula() */
static u32 mtk_seninf_settle(u64 settle_ns, u64 clk)
{
	u64 v = settle_ns * clk;
	u64 q = div_u64(v, NSEC_PER_SEC);

	if (v != q * NSEC_PER_SEC)
		q++;
	return q > 6 ? q - 6 : 0;
}

/* V csirx_dphy_init(), csi_param.cphy_settle != 0: ns -> csi clock cycles */
static u32 mtk_seninf_settle_cycles(u64 settle_ns, u64 clk)
{
	return DIV_ROUND_UP_ULL(settle_ns * clk, NSEC_PER_SEC);
}

/*
 * V csirx_dphy_init(), csi_param.dphy_trail != 0 (not_fixed_trail_settle 0):
 * trail = (224 UI - dphy_trail ns) in csi clock cycles, 0 if dphy_trail is
 * longer than 224 UI; the HS trail is enabled when the count is non-zero.
 */
static u32 mtk_seninf_hs_trail(u32 trail_ns, u64 data_rate, u64 clk)
{
	u64 ui_224;

	if (!trail_ns || data_rate < 1000000)
		return 0;
	ui_224 = div_u64(SENINF_DPHY_TRAIL_SPEC * 1000ULL, div_u64(data_rate, 1000000));
	if (trail_ns > ui_224)
		return 0;
	return mtk_seninf_settle_cycles(ui_224 - trail_ns, clk);
}

/* V csirx_phyA_power_on() */
static void mtk_seninf_phya_power(void __iomem *b, bool on)
{
	void __iomem *ana0 = b + CDPHY_RX_ANA_0, *ana8 = b + CDPHY_RX_ANA_8;

	SET(ana8, RG_CSI0_L0_T0AB_EQ_OS_CAL_EN, 0);
	SET(ana8, RG_CSI0_L1_T1AB_EQ_OS_CAL_EN, 0);
	SET(ana8, RG_CSI0_L2_T1BC_EQ_OS_CAL_EN, 0);
	SET(ana8, RG_CSI0_XX_T0BC_EQ_OS_CAL_EN, 0);
	SET(ana8, RG_CSI0_XX_T0CA_EQ_OS_CAL_EN, 0);
	SET(ana8, RG_CSI0_XX_T1CA_EQ_OS_CAL_EN, 0);
	SET(ana0, RG_CSI0_BG_LPF_EN, 0);
	SET(ana0, RG_CSI0_BG_CORE_EN, 0);
	usleep_range(200, 300);
	if (!on)
		return;

	SET(ana0, RG_CSI0_BG_CORE_EN, 1);
	usleep_range(30, 40);
	SET(ana0, RG_CSI0_BG_LPF_EN, 1);
	udelay(1);
	SET(ana8, RG_CSI0_L0_T0AB_EQ_OS_CAL_EN, 1);
	SET(ana8, RG_CSI0_L1_T1AB_EQ_OS_CAL_EN, 1);
	SET(ana8, RG_CSI0_L2_T1BC_EQ_OS_CAL_EN, 1);
	SET(ana8, RG_CSI0_XX_T0BC_EQ_OS_CAL_EN, 1);
	SET(ana8, RG_CSI0_XX_T0CA_EQ_OS_CAL_EN, 1);
	SET(ana8, RG_CSI0_XX_T1CA_EQ_OS_CAL_EN, 1);
	udelay(1);
}

/* V csirx_phyA_init(), one analog half; no efuse: vendor default HSRT 0x10 */
static void mtk_seninf_phya_init(void __iomem *b)
{
	SET(b + CDPHY_RX_ANA_1, RG_CSI0_BG_LPRX_VTL_SEL, 0x4);
	SET(b + CDPHY_RX_ANA_1, RG_CSI0_BG_LPRX_VTH_SEL, 0x4);
	SET(b + CDPHY_RX_ANA_2, RG_CSI0_BG_ALP_RX_VTL_SEL, 0x4);
	SET(b + CDPHY_RX_ANA_2, RG_CSI0_BG_ALP_RX_VTH_SEL, 0x4);
	SET(b + CDPHY_RX_ANA_1, RG_CSI0_BG_VREF_SEL, 0x8);
	SET(b + CDPHY_RX_ANA_1, RG_CSI0_CDPHY_EQ_DES_VREF_SEL, 0x2);
	SET(b + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_BW, 0x1);
	SET(b + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_IS, 0x1);
	SET(b + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_DG0_EN, 0x0);
	SET(b + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_SR0, 0x0);
	SET(b + CDPHY_RX_ANA_2, RG_CSI0_L0P_T0A_HSRT_CODE, 0x10);
	SET(b + CDPHY_RX_ANA_2, RG_CSI0_L0N_T0B_HSRT_CODE, 0x10);
	SET(b + CDPHY_RX_ANA_3, RG_CSI0_L1P_T0C_HSRT_CODE, 0x10);
	SET(b + CDPHY_RX_ANA_3, RG_CSI0_L1N_T1A_HSRT_CODE, 0x10);
	SET(b + CDPHY_RX_ANA_4, RG_CSI0_L2P_T1B_HSRT_CODE, 0x10);
	SET(b + CDPHY_RX_ANA_4, RG_CSI0_L2N_T1C_HSRT_CODE, 0x10);
	SET(b + CDPHY_RX_ANA_0, RG_CSI0_CPHY_T0_CDR_FIRST_EDGE_EN, 0x0);
	SET(b + CDPHY_RX_ANA_0, RG_CSI0_CPHY_T1_CDR_FIRST_EDGE_EN, 0x0);
	SET(b + CDPHY_RX_ANA_2, RG_CSI0_CPHY_T0_CDR_SELF_CAL_EN, 0x0);
	SET(b + CDPHY_RX_ANA_2, RG_CSI0_CPHY_T1_CDR_SELF_CAL_EN, 0x0);
	SET(b + CDPHY_RX_ANA_6, RG_CSI0_CPHY_T0_CDR_CK_DELAY, 0x4);
	SET(b + CDPHY_RX_ANA_7, RG_CSI0_CPHY_T1_CDR_CK_DELAY, 0x4);
	SET(b + CDPHY_RX_ANA_6, RG_CSI0_CPHY_T0_CDR_AB_WIDTH, 0xa);
	SET(b + CDPHY_RX_ANA_6, RG_CSI0_CPHY_T0_CDR_BC_WIDTH, 0xa);
	SET(b + CDPHY_RX_ANA_6, RG_CSI0_CPHY_T0_CDR_CA_WIDTH, 0xa);
	SET(b + CDPHY_RX_ANA_7, RG_CSI0_CPHY_T1_CDR_AB_WIDTH, 0xa);
	SET(b + CDPHY_RX_ANA_7, RG_CSI0_CPHY_T1_CDR_BC_WIDTH, 0xa);
	SET(b + CDPHY_RX_ANA_7, RG_CSI0_CPHY_T1_CDR_CA_WIDTH, 0xa);
	SET(b + CDPHY_RX_ANA_5, RG_CSI0_ULPS_IGNORE_EN, 0x1);
	SET(b + CDPHY_RX_ANA_14, RG_CSI0_LDO_LP_EN, 0x1);
	SET(b + CDPHY_RX_ANA_8, RG_CSI0_RESERVE, 0x1 << 8);	/* EQ latch */
}

/*
 * V csirx_dphy_init(): the D-PHY / C-PHY lane timing (the C-PHY trios use
 * the same LDn_TRIOn registers).  D-PHY: no per-sensor csi_param, fixed
 * data settle, clock settle 0, HS trail from the port's dphy-trail time
 * (off without one), deskew delay off, prepare on.
 * C-PHY: clock settle = data settle, trail off, clock-lane prepare off.
 */
static void mtk_seninf_dphy_init(struct mtk_seninf_csi *c)
{
	static const u32 ld_param[4] = {
		DPHY_RX_DATA_LANE0_HS_PARAMETER, DPHY_RX_DATA_LANE1_HS_PARAMETER,
		DPHY_RX_DATA_LANE2_HS_PARAMETER, DPHY_RX_DATA_LANE3_HS_PARAMETER,
	};
	static const u32 deskew[4] = {
		DPHY_RX_DESKEW_LANE0_CTRL, DPHY_RX_DESKEW_LANE1_CTRL,
		DPHY_RX_DESKEW_LANE2_CTRL, DPHY_RX_DESKEW_LANE3_CTRL,
	};
	void __iomem *d = c->dphy;
	unsigned int i;

	/*
	 * The per-lane fields share one layout (LD0_TRIO0 names); the
	 * vendor writes the same values to every data lane.
	 */
	for (i = 0; i < 4; i++)
		SET(d + ld_param[i], RG_CDPHY_RX_LD0_TRIO0_HS_SETTLE_PARAMETER,
		    c->settle);
	SET(d + DPHY_RX_CLOCK_LANE0_HS_PARAMETER, RG_DPHY_RX_LC0_HS_SETTLE_PARAMETER,
	    c->is_cphy ? c->settle : 0);
	SET(d + DPHY_RX_CLOCK_LANE1_HS_PARAMETER, RG_DPHY_RX_LC1_HS_SETTLE_PARAMETER,
	    c->is_cphy ? c->settle : 0);
	for (i = 0; i < 4; i++)
		SET(d + ld_param[i], RG_CDPHY_RX_LD0_TRIO0_HS_PREPARE_PARAMETER, 0);
	for (i = 0; i < 4; i++)
		SET(d + ld_param[i], RG_CDPHY_RX_LD0_TRIO0_HS_TRAIL_PARAMETER, c->hs_trail);
	for (i = 0; i < 4; i++)
		SET(d + ld_param[i], RG_CDPHY_RX_LD0_TRIO0_HS_TRAIL_EN, !!c->hs_trail);
	if (c->is_cphy) {
		SET(d + DPHY_RX_CLOCK_LANE0_HS_PARAMETER, RG_DPHY_RX_LC0_HS_PREPARE_EN, 0);
		SET(d + DPHY_RX_CLOCK_LANE1_HS_PARAMETER, RG_DPHY_RX_LC1_HS_PREPARE_EN, 0);
		return;
	}
	SET(d + DPHY_RX_DESKEW_CTRL, RG_DPHY_RX_DESKEW_EN, 1);
	for (i = 0; i < 4; i++)
		SET(d + deskew[i], DPHY_RX_DESKEW_L0_DELAY_EN, 0);
	for (i = 0; i < 4; i++)
		SET(d + ld_param[i], RG_CDPHY_RX_LD0_TRIO0_HS_PREPARE_EN, 1);
	SET(d + DPHY_RX_CLOCK_LANE0_HS_PARAMETER, RG_DPHY_RX_LC0_HS_PREPARE_PARAMETER, 0);
	SET(d + DPHY_RX_CLOCK_LANE0_HS_PARAMETER, RG_DPHY_RX_LC0_HS_PREPARE_EN, 1);
	SET(d + DPHY_RX_CLOCK_LANE1_HS_PARAMETER, RG_DPHY_RX_LC1_HS_PREPARE_PARAMETER, 0);
	SET(d + DPHY_RX_CLOCK_LANE1_HS_PARAMETER, RG_DPHY_RX_LC1_HS_PREPARE_EN, 1);
}

/* V csirx_mac_csi_fixed_setting(), one MAC half */
static void mtk_seninf_mac_csi_fixed(void __iomem *c)
{
	void __iomem *opt = c + CSIRX_MAC_CSI2_OPT;
	void __iomem *rs = c + CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL;
	void __iomem *g1 = c + CSIRX_MAC_CSI2_IRQ_G1_EN;

	SET(opt, RG_CSI2_ECC_EN, 1);
	SET(opt, RG_CSI2_B2P_EN, 1);
	SET(opt, RG_CSI2_IMG_PACKET_EN, 1);
	SET(opt, RG_CSI2_SPEC_V2P0_SEL, 1);
	SET(opt, RG_CSI2_MULTI_FRAME_VLD_EN, 1);
	SET(opt, RG_CSI2_VS_OUTPUT_MODE, 0);
	SET(opt, RG_CSI2_VS_OUTPUT_LEN_SEL, 0);
	SET(rs, RG_CSI2_RESYNC_DMY_EN, 0);
	SET(rs, RG_CSI2_RESYNC_CYCLE_CNT_OPT, 1);
	SET(rs, RG_CSI2_RESYNC_CYCLE_CNT, 0x1f);
	SET(g1, RG_CSI2_DESKEW_FIFO_OVERFLOW_L0_IRQ_EN, 1);
	SET(g1, RG_CSI2_DESKEW_FIFO_OVERFLOW_L1_IRQ_EN, 1);
	SET(g1, RG_CSI2_DESKEW_FIFO_OVERFLOW_L2_IRQ_EN, 1);
	SET(g1, RG_CSI2_DESKEW_FIFO_OVERFLOW_L3_IRQ_EN, 1);
	SET(opt, RG_RAW8_PIXEL_DOUBLE, 0);
	SET(c + CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL2, RG_CSI2_DESKEW_BYPASS, 0);
	SET(c + CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL2, RG_CSI2_SYNC_INIT_DESKEW_EN, 0);
	SET(c + CSIRX_MAC_CSI2_SPARE, RG_CSI2_SPARE_0, 0);
}

/* V csirx_mac_csi_setting(), D-PHY or C-PHY on a 4D1C port */
static void mtk_seninf_mac_csi(struct mtk_seninf_csi *c)
{
	/* C-PHY packet header length per trio count (V map_hdr_len[]) */
	static const u8 cphy_hdr_len[] = { 0, 1, 2, 4 };
	void __iomem *m = c->csi_a;
	void __iomem *opt = m + CSIRX_MAC_CSI2_OPT;
	void __iomem *en = m + CSIRX_MAC_CSI2_EN;
	void __iomem *rs = m + CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL;

	SET(opt, RG_CSI2_CPHY_SEL, c->is_cphy);
	SET(en, CSI2_LANE3_EN, c->lanes >= 4);
	SET(en, CSI2_LANE2_EN, c->lanes >= 3);
	SET(en, CSI2_LANE1_EN, c->lanes >= 2);
	SET(en, CSI2_LANE0_EN, 1);
	SET(opt, RG_CSI2_8_16_PIXEL_SEL, 0);
	SET(opt, RG_CSI2_ECC_EN, 1);
	SET(opt, RG_CSI2_B2P_EN, 1);
	SET(opt, RG_CSI2_IMG_PACKET_EN, 1);
	SET(opt, RG_CSI2_SPEC_V2P0_SEL, 1);
	SET(opt, RG_CSI2_MULTI_FRAME_VLD_EN, 1);
	SET(opt, RG_CSI2_VS_OUTPUT_MODE, 0);
	SET(opt, RG_CSI2_VS_OUTPUT_LEN_SEL, 0);
	SET(rs, RG_CSI2_RESYNC_CYCLE_CNT, 0x1f);
	/* size checkers: VC0..2 DT 0x2b, DT 0x2c, DT 0x2d (vendor values) */
	writel(0x002b0011, m + CSIRX_MAC_CSI2_SIZE_CHK_CTRL0);
	writel(0x002b0111, m + CSIRX_MAC_CSI2_SIZE_CHK_CTRL1);
	writel(0x002b0211, m + CSIRX_MAC_CSI2_SIZE_CHK_CTRL2);
	writel(0x002c0011, m + CSIRX_MAC_CSI2_SIZE_CHK_CTRL3);
	writel(0x002d0011, m + CSIRX_MAC_CSI2_SIZE_CHK_CTRL4);
	SET(rs, RG_CSI2_RESYNC_CYCLE_CNT_OPT, 1);
	writel(0x80000000, m + CSIRX_MAC_CSI2_IRQ_EN);	/* W1C mode only */
	SET(m + CSIRX_MAC_CSI2_DBG_CTRL, RG_CSI2_DBG_PACKET_CNT_EN, 1);
	SET(m + CSIRX_MAC_CSI2_HDR_MODE_0, RG_CSI2_HEADER_MODE, c->is_cphy ? 2 : 0);
	SET(m + CSIRX_MAC_CSI2_HDR_MODE_0, RG_CSI2_HEADER_LEN,
	    c->is_cphy ? cphy_hdr_len[c->lanes] : 0);
	SET(rs, RG_CSI2_RESYNC_DMY_CYCLE, 0);
	SET(rs, RG_CSI2_RESYNC_DMY_CNT, 0);
	SET(rs, RG_CSI2_RESYNC_DMY_EN, 0);
	SET(rs, RG_CSI2_RESYNC_LRTE_EN, 0);
}

/* V csirx_phyA_setting(), C-PHY branch, non-split (is_4d1c) mode */
static void mtk_seninf_phya_setting_cphy(struct mtk_seninf_csi *c)
{
	void __iomem *half[2] = { c->ana_a, c->ana_b };
	void __iomem *s1a = c->ana_a + CDPHY_RX_ANA_SETTING_1;
	u32 eq_bw, eq_dg0, ck_delay, eq_is, eq_os_is;
	u64 r = c->data_rate;	/* symbols per second per trio */
	unsigned int i;

	for (i = 0; i < 2; i++)
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_CPHY_EN, 1);
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_CPHY_T0_HSMODE_EN, 1);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_CPHY_T1_HSMODE_EN, 1);
	}
	for (i = 0; i < 2; i++)
		writel(r < 2500000000ULL ? 0x55 : 0x157, half[i] + CDPHY_RX_ANA_5);
	for (i = 0; i < 2; i++)
		writel(0x322, half[i] + CDPHY_RX_ANA_SETTING_0);

	SET(s1a, RG_AFIFO_DUMMY_VALID_EN, 0x1);
	SET(s1a, RG_CSI0_ASYNC_OPTION, 0xc);
	SET(s1a, RG_AFIFO_DUMMY_VALID_PREPARE_NUM, c->lanes > 1 ? 0x5 : 0x6);
	for (i = 0; i < 2; i++)
		SET(half[i] + CDPHY_RX_ANA_SETTING_1, RG_AFIFO_DUMMY_VALID_NUM,
		    c->lanes > 1 ? 0x4 : 0x6);
	SET(s1a, AFIFO_DUMMY_VALID_GAP_NUM, 0x4);
	SET(c->ana_a + CDPHY_RX_ANA_SETTING_0, CSR_ASYNC_FIFO_GATING_SEL, 0x2);
	for (i = 0; i < 2; i++)
		SET(half[i] + CDPHY_RX_ANA_3, RG_CSI0_EQ_DES_VREF_SEL, 0x20);

	if (r < 1500000000ULL) {
		eq_bw = 1; eq_dg0 = 0; ck_delay = 0x14; eq_is = 2; eq_os_is = 1;
	} else if (r < 2500000000ULL) {
		eq_bw = 1; eq_dg0 = 1; ck_delay = 0xc; eq_is = 2; eq_os_is = 1;
	} else {
		eq_bw = 3; eq_dg0 = 1; ck_delay = 0x5; eq_is = 1; eq_os_is = 0;
	}
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_BW, eq_bw);
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_DG0_EN, eq_dg0);
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_SR0, 0x0);
		SET(half[i] + CDPHY_RX_ANA_6, RG_CSI0_CPHY_T0_CDR_CK_DELAY, ck_delay);
		SET(half[i] + CDPHY_RX_ANA_7, RG_CSI0_CPHY_T1_CDR_CK_DELAY, ck_delay);
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_IS, eq_is);
		SET(half[i] + CDPHY_RX_ANA_14, RG_CSI0_CDPHY_EQ_OS_IS, eq_os_is);
	}

	mtk_seninf_phya_power(c->ana_a, true);
	mtk_seninf_phya_power(c->ana_b, true);
}

/* V csirx_phyA_setting(), D-PHY non-split (4D1C) */
static void mtk_seninf_phya_setting(struct mtk_seninf_csi *c)
{
	void __iomem *half[2] = { c->ana_a, c->ana_b };
	void __iomem *s1a = c->ana_a + CDPHY_RX_ANA_SETTING_1;
	u32 pn = GET(c->dphy + DPHY_RX_HS_RX_EN_SW, RG_DPHY_PHY_PN_SWAP_EN);
	u32 eq_bw, eq_dg0, eq_is, eq_os_is;
	u64 r = c->data_rate;
	unsigned int i;

	SET(s1a, RG_CSI0_ASYNC_OPTION, (!pn && r < 4000000000ULL) ? 0x4 : 0x0);
	SET(s1a, RG_AFIFO_DUMMY_VALID_NUM, c->lanes > 1 ? 0x3 : 0x5);
	SET(c->ana_b + CDPHY_RX_ANA_SETTING_1, RG_AFIFO_DUMMY_VALID_NUM,
	    c->lanes > 1 ? 0x3 : 0x5);
	SET(s1a, RG_AFIFO_DUMMY_VALID_EN, 0x1);
	SET(s1a, RG_AFIFO_DUMMY_VALID_PREPARE_NUM, 0x4);
	SET(s1a, AFIFO_DUMMY_VALID_GAP_NUM, 0x4);
	SET(c->ana_a + CDPHY_RX_ANA_SETTING_0, CSR_ASYNC_FIFO_GATING_SEL, 0x2);

	for (i = 0; i < 2; i++)
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_CPHY_EN, 0);
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L0_CKMODE_EN, 0);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L1_CKMODE_EN, 0);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L2_CKMODE_EN, 0);
	}
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L0_CKSEL, 1);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L1_CKSEL, 1);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L2_CKSEL, 1);
	}
	/* clock lane = lane 2 of the A half */
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L0_CKMODE_EN, 0);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L1_CKMODE_EN, 0);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_DPHY_L2_CKMODE_EN, i ? 0 : 1);
	}
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_CPHY_T0_HSMODE_EN, 1);
		SET(half[i] + CDPHY_RX_ANA_0, RG_CSI0_CPHY_T1_HSMODE_EN, 1);
	}

	if (r < 1500000000ULL) {
		eq_bw = 1; eq_dg0 = 0; eq_is = 2; eq_os_is = 1;
	} else if (r < 2500000000ULL) {
		eq_bw = 1; eq_dg0 = 1; eq_is = 2; eq_os_is = 1;
	} else {
		eq_bw = 3; eq_dg0 = 1; eq_is = 1; eq_os_is = 0;
	}
	for (i = 0; i < 2; i++) {
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_BW, eq_bw);
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_DG0_EN, eq_dg0);
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_SR0, 0x0);
		SET(half[i] + CDPHY_RX_ANA_5, RG_CSI0_CDPHY_EQ_IS, eq_is);
		SET(half[i] + CDPHY_RX_ANA_14, RG_CSI0_CDPHY_EQ_OS_IS, eq_os_is);
	}

	mtk_seninf_phya_power(c->ana_a, true);
	mtk_seninf_phya_power(c->ana_b, true);
}

/* V csirx_cphy_setting(), non-split port (CSI_PORT_0..5), 1..3 trios */
static void mtk_seninf_cphy_setting(struct mtk_seninf_csi *c)
{
	void __iomem *a = c->ana_a, *b = c->ana_b, *cp = c->cphy;
	void __iomem *afifo_a = a + CDPHY_RX_ASYM_AFIFO_CTRL_0;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		void __iomem *s1 = (i ? b : a) + CDPHY_RX_ANA_SETTING_1;

		SET(s1, RG_CSI0_ASYNC_OPTION, 0xc);
		SET(s1, RG_AFIFO_DUMMY_VALID_EN, 0x1);
		SET(s1, RG_AFIFO_DUMMY_VALID_NUM, c->lanes > 1 ? 0x4 : 0x6);
		SET(s1, AFIFO_DUMMY_VALID_GAP_NUM, 0x1);
		SET(s1, RG_AFIFO_DUMMY_VALID_PREPARE_NUM, 0x0);
		SET(s1, AFIFO_DUMMY_VALID_DESKEW_EN, i ? 0x0 : 0x1);
		if (!i)
			SET(s1, RG_SPLIT_EN, 0x0);
	}

	switch (c->lanes) {
	case 3:
		SET(afifo_a, L0_AFIFO_FLUSH_EN, 1);
		SET(afifo_a, L2_AFIFO_FLUSH_EN, 1);
		SET(b + CDPHY_RX_ASYM_AFIFO_CTRL_0, L0_AFIFO_FLUSH_EN, 1);
		SET(cp + CPHY_VALID_PIPE_EN, CPHY_TRIO0_VALID_PIPE_EN, 1);
		SET(cp + CPHY_VALID_PIPE_EN, CPHY_TRIO1_VALID_PIPE_EN, 1);
		SET(cp + CPHY_VALID_PIPE_EN, CPHY_TRIO2_VALID_PIPE_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR0_LPRX_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR1_LPRX_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR2_LPRX_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR3_LPRX_EN, 0);
		break;
	case 2:
		SET(afifo_a, L0_AFIFO_FLUSH_EN, 1);
		SET(afifo_a, L2_AFIFO_FLUSH_EN, 1);
		SET(cp + CPHY_VALID_PIPE_EN, CPHY_TRIO0_VALID_PIPE_EN, 1);
		SET(cp + CPHY_VALID_PIPE_EN, CPHY_TRIO1_VALID_PIPE_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR0_LPRX_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR1_LPRX_EN, 1);
		break;
	default:	/* 1 trio */
		SET(a + CDPHY_RX_ANA_SETTING_1, RG_SPLIT_EN, 0x1);
		SET(afifo_a, L0_AFIFO_FLUSH_EN, 1);
		SET(cp + CPHY_VALID_PIPE_EN, CPHY_TRIO0_VALID_PIPE_EN, 1);
		SET(cp + CPHY_RX_CTRL, CPHY_RX_TR0_LPRX_EN, 1);
		break;
	}

	writel(0xf1, c->dphy + DPHY_RX_SPARE0);		/* !csi_param.legacy_phy */
	writel(0xf, cp + CPHY_RX_IRQ_EN);
	writel(0xff0000, cp + CPHY_RX_IRQ_CLR);
}

/* V csirx_dphy_setting(), 4D1C, 2 or 4 lanes */
static void mtk_seninf_dphy_setting(struct mtk_seninf_csi *c)
{
	void __iomem *d = c->dphy, *a = c->ana_a, *b = c->ana_b;
	void __iomem *lane_en = d + DPHY_RX_LANE_EN;
	void __iomem *lane_sel = d + DPHY_RX_LANE_SELECT;
	bool four = c->lanes == 4;
	u32 v;

	SET(a + CDPHY_RX_ANA_SETTING_1, RG_AFIFO_DUMMY_VALID_NUM, c->lanes > 1 ? 3 : 5);
	SET(b + CDPHY_RX_ANA_SETTING_1, RG_AFIFO_DUMMY_VALID_NUM, c->lanes > 1 ? 3 : 5);
	SET(d + CPHY_FSM_FLUSH_CTRL, CSI_DPHY_LN0_FLUSH_EN, 1);
	SET(d + CPHY_FSM_FLUSH_CTRL, CSI_DPHY_LN1_FLUSH_EN, 1);
	SET(d + CPHY_FSM_FLUSH_CTRL, CSI_DPHY_LN2_FLUSH_EN, 1);
	SET(d + CPHY_FSM_FLUSH_CTRL, CSI_DPHY_LN3_FLUSH_EN, 1);
	v = GET(a + CDPHY_RX_ANA_8, RG_CSI0_RESERVE) | 0x1;
	SET(a + CDPHY_RX_ANA_8, RG_CSI0_RESERVE, v);
	SET(a + CDPHY_RX_ANA_SETTING_1, AFIFO_DUMMY_VALID_GAP_NUM, 0x3);
	SET(a + CDPHY_RX_ANA_SETTING_1, RG_AFIFO_DUMMY_VALID_PREPARE_NUM, 0x0);
	SET(a + CDPHY_RX_ANA_SETTING_1, AFIFO_DUMMY_VALID_DESKEW_EN, 0x1);
	SET(a + CDPHY_RX_ANA_SETTING_1, RG_SPLIT_EN, 0x0);
	SET(b + CDPHY_RX_ANA_SETTING_1, AFIFO_DUMMY_VALID_GAP_NUM, 0x3);
	SET(b + CDPHY_RX_ANA_SETTING_1, RG_AFIFO_DUMMY_VALID_PREPARE_NUM, 0x0);
	SET(b + CDPHY_RX_ANA_SETTING_1, AFIFO_DUMMY_VALID_DESKEW_EN, 0x1);
	SET(lane_en, DPHY_RX_LC0_EN, 1);
	SET(lane_en, DPHY_RX_LC1_EN, 0);
	SET(lane_en, DPHY_RX_LD0_EN, 1);
	SET(lane_en, DPHY_RX_LD1_EN, 1);
	SET(lane_en, DPHY_RX_LD2_EN, four);
	SET(lane_en, DPHY_RX_LD3_EN, four);
	SET(lane_sel, RG_DPHY_RX_LC0_SEL, 2);
	SET(lane_sel, RG_DPHY_RX_LC1_SEL, 0);
	SET(lane_sel, RG_DPHY_RX_LD0_SEL, 1);
	SET(lane_sel, RG_DPHY_RX_LD1_SEL, 3);
	SET(lane_sel, RG_DPHY_RX_LD2_SEL, 0);
	SET(lane_sel, RG_DPHY_RX_LD3_SEL, four ? 4 : 0);
	if (four) {
		SET(a + CDPHY_RX_ASYM_AFIFO_CTRL_0, L0_AFIFO_FLUSH_EN, 0x1);
		SET(a + CDPHY_RX_ASYM_AFIFO_CTRL_0, L1_AFIFO_FLUSH_EN, 0x1);
		SET(b + CDPHY_RX_ASYM_AFIFO_CTRL_0, L0_AFIFO_FLUSH_EN, 0x1);
		SET(b + CDPHY_RX_ASYM_AFIFO_CTRL_0, L1_AFIFO_FLUSH_EN, 0x1);
	} else {
		SET(a + CDPHY_RX_ASYM_AFIFO_CTRL_0, L1_AFIFO_FLUSH_EN, 0x1);
		SET(b + CDPHY_RX_ASYM_AFIFO_CTRL_0, L0_AFIFO_FLUSH_EN, 0x1);
	}
	SET(lane_sel, DPHY_RX_CK_DATA_MUX_EN, 1);
	SET(d + DPHY_RX_HS_RX_EN_SW, RG_DPHY_PHY_PN_SWAP_EN, 0);
	SET(d + DPHY_DPHYV21_CTRL, RG_DPHY_RX_SYNC_METH_SEL, 1);
	writel(0xf1, d + DPHY_RX_SPARE0);
	SET(d + DPHY_RX_DESKEW_LANE0_CTRL, DPHY_RX_DESKEW_L0_DELAY_EN, 0);
	SET(d + DPHY_RX_DESKEW_LANE1_CTRL, DPHY_RX_DESKEW_L0_DELAY_EN, 0);
	SET(d + DPHY_RX_DESKEW_LANE2_CTRL, DPHY_RX_DESKEW_L0_DELAY_EN, 0);
	SET(d + DPHY_RX_DESKEW_LANE3_CTRL, DPHY_RX_DESKEW_L0_DELAY_EN, 0);
	writel(0xf, d + DPHY_RX_IRQ_EN);
}

static u32 mtk_seninf_top_mux_src(struct mtk_seninf *priv, unsigned int j)
{
	return (readl(priv->base + SENINF_TOP_MUX_CTRL_0 + 4 * (j / 4)) >>
		(8 * (j % 4))) & 0x1f;
}

/* V mtk_cam_seninf_reset() */
static void mtk_seninf_reset(struct mtk_seninf *priv, struct mtk_seninf_csi *c)
{
	unsigned int j;

	SET(c->sen + SENINF_CSI2_CTRL, SENINF_CSI2_SW_RST, 1);
	udelay(1);
	SET(c->sen + SENINF_CSI2_CTRL, SENINF_CSI2_SW_RST, 0);
	SET(c->mac_top + CSIRX_MAC_TOP_CTRL, SENINF_TOP_SW_RST, 1);
	udelay(1);
	SET(c->mac_top + CSIRX_MAC_TOP_CTRL, SENINF_TOP_SW_RST, 0);

	for (j = 0; j < SENINF_NUM_MUX; j++) {
		void __iomem *m = priv->base + SENINF_MUX(j) + SENINF_MUX_CTRL_0;

		if (mtk_seninf_top_mux_src(priv, j) != c->idx ||
		    !GET(m, SENINF_MUX_EN))
			continue;
		SET(m, SENINF_MUX_SW_RST, 1);
		udelay(1);
		SET(m, SENINF_MUX_SW_RST, 0);
	}
}

/* V mtk_cam_seninf_set_vc() + reset_dt_remap(): VC0/DT -> S0, group RAW1 */
static void mtk_seninf_set_vc(struct mtk_seninf_csi *c)
{
	void __iomem *s2 = c->sen_csi2;
	unsigned int i;

	for (i = 0; i < 8; i++)
		writel(0, s2 + SENINF_CSI2_S0_DI_CTRL + 4 * i);
	for (i = 0; i < 4; i++)
		writel(0, s2 + SENINF_CSI2_CH0_CTRL + 4 * i);

	writel(0, c->csi_a + CSIRX_MAC_CSI2_FORCEDT0);
	SET(c->csi_a + CSIRX_MAC_CSI2_DT0, RG_CSI2_RAW16_DT, 0x2e);
	SET(c->csi_a + CSIRX_MAC_CSI2_DT0, RG_CSI2_RAW14_DT, 0x2d);
	SET(c->csi_a + CSIRX_MAC_CSI2_DT0, RG_CSI2_RAW12_DT, 0x2c);
	SET(c->csi_a + CSIRX_MAC_CSI2_DT0, RG_CSI2_RAW10_DT, 0x2b);

	SET(s2 + SENINF_CSI2_S0_DI_CTRL, RG_CSI2_S0_DT_SEL, c->dt);
	SET(s2 + SENINF_CSI2_S0_DI_CTRL, RG_CSI2_S0_VC_SEL, 0);
	SET(s2 + SENINF_CSI2_S0_DI_CTRL, RG_CSI2_S0_DT_INTERLEAVE_MODE, 1);
	SET(s2 + SENINF_CSI2_S0_DI_CTRL, RG_CSI2_S0_VC_INTERLEAVE_EN, 1);
	SET(s2 + SENINF_CSI2_CH0_CTRL, RG_CSI2_CH0_S0_GRP_EN, 1);
	SET(s2 + SENINF_CSI2_CH1_CTRL, RG_CSI2_CH1_S0_GRP_EN, 1);
}

/* VD config_hw_csi(): reset, VC, PHY + MAC, seninf enable */
static void mtk_seninf_csi_on(struct mtk_seninf *priv, struct mtk_seninf_csi *c)
{
	mtk_seninf_reset(priv, c);
	mtk_seninf_set_vc(c);

	/* V mtk_cam_seninf_set_csi_mipi() */
	mtk_seninf_phya_init(c->ana_a);
	mtk_seninf_phya_init(c->ana_b);
	mtk_seninf_dphy_init(c);
	SET(c->cphy + CPHY_RX_DETECT_CTRL_POST, RG_CPHY_RX_DATA_VALID_POST_EN, 1);
	/* V csirx_mac_top_setting(): non-split port, so no 16-pixel share */
	SET(c->mac_top + CSIRX_MAC_TOP_CTRL, RG_8PIX_SHARE_16PIX_DATA, 0);
	if (c->is_cphy) {
		SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, PHY_SENINF_MUX0_DPHY_EN, 0);
		SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, PHY_SENINF_MUX0_CPHY_EN, 1);
	} else {
		SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, PHY_SENINF_MUX0_CPHY_EN, 0);
		SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, PHY_SENINF_MUX0_DPHY_EN, 1);
	}
	SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, RG_PHY_SENINF_MUX0_CPHY_MODE, 0);
	mtk_seninf_mac_csi_fixed(c->csi_a);
	mtk_seninf_mac_csi_fixed(c->csi_b);
	mtk_seninf_mac_csi(c);
	/* V csirx_mac_csi_lrte_setting(): csi_param.cphy_lrte_support = 0 */
	SET(c->csi_a + CSIRX_MAC_CSI2_RESYNC_MERGE_CTRL, RG_CSI2_RESYNC_LRTE_EN, 0);
	SET(c->cphy + CPHY_RX_CAL_ALP_CTRL, RG_CPHY_ALP_EN, 0);
	/* seninf1_setting() */
	writel(readl(priv->base + SENINF_TOP_CTRL2) | BIT(c->port),
	       priv->base + SENINF_TOP_CTRL2);
	SET(c->sen + SENINF_CSI2_CTRL, RG_SENINF_CSI2_EN, 1);
	SET(c->sen + SENINF_CTRL, SENINF_EN, 1);
	/* V csirx_phy_setting() */
	if (c->is_cphy) {
		mtk_seninf_phya_setting_cphy(c);
		mtk_seninf_cphy_setting(c);
	} else {
		mtk_seninf_phya_setting(c);
		mtk_seninf_dphy_setting(c);
	}
}

/* V mtk_cam_seninf_poweroff() + the reverse of the enables above */
static void mtk_seninf_csi_off(struct mtk_seninf *priv, struct mtk_seninf_csi *c)
{
	writel(0, c->sen_csi2 + SENINF_CSI2_EN);
	mtk_seninf_phya_power(c->ana_a, false);
	mtk_seninf_phya_power(c->ana_b, false);
	writel(0, c->csi_a + CSIRX_MAC_CSI2_EN);
	SET(c->csi_a + CSIRX_MAC_CSI2_DBG_CTRL, RG_CSI2_DBG_PACKET_CNT_EN, 0);
	writel(0, c->csi_a + CSIRX_MAC_CSI2_IRQ_EN);
	if (c->is_cphy) {
		writel(0, c->cphy + CPHY_RX_IRQ_EN);
		writel(0, c->cphy + CPHY_VALID_PIPE_EN);
		SET(c->cphy + CPHY_RX_CTRL, CPHY_RX_TR0_LPRX_EN, 0);
		SET(c->cphy + CPHY_RX_CTRL, CPHY_RX_TR1_LPRX_EN, 0);
		SET(c->cphy + CPHY_RX_CTRL, CPHY_RX_TR2_LPRX_EN, 0);
		SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, PHY_SENINF_MUX0_CPHY_EN, 0);
	} else {
		writel(0, c->dphy + DPHY_RX_IRQ_EN);
		writel(0, c->dphy + DPHY_RX_LANE_EN);
		SET(c->mac_top + CSIRX_MAC_TOP_PHY_CTRL_CSI0, PHY_SENINF_MUX0_DPHY_EN, 0);
	}
	SET(c->sen + SENINF_CTRL, SENINF_EN, 0);
	SET(c->sen + SENINF_CSI2_CTRL, RG_SENINF_CSI2_EN, 0);
	writel(readl(priv->base + SENINF_TOP_CTRL2) & ~BIT(c->port),
	       priv->base + SENINF_TOP_CTRL2);
}

/* ------------------------------------------------------------------------ */
/* mux 4 -> cam-mux 0x20 (VR get_mux() / s_stream_mux(), V set_mux_ctrl()) */
/* ------------------------------------------------------------------------ */

/* cam-mux tag (V SET_TAG via mtk_cam_seninf_set_cammux_tag()) */
static void mtk_seninf_cammux_tag(void __iomem *cm, unsigned int tag, u32 vc,
				  u32 dt, u32 en)
{
	static const u32 vc_sel[4] = {
		RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_0, RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_1,
		RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_2, RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_3,
	};
	static const u32 vc_en[4] = {
		RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_0_EN, RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_1_EN,
		RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_2_EN, RG_SENINF_CAM_MUX_TAG_VC_SEL_4N_3_EN,
	};
	static const u32 dt_sel[4] = {
		RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_0, RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_1,
		RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_2, RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_3,
	};
	static const u32 dt_en[4] = {
		RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_0_EN, RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_1_EN,
		RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_2_EN, RG_SENINF_CAM_MUX_TAG_DT_SEL_4N_3_EN,
	};
	unsigned int n = tag % 4;

	SET(cm + SENINF_CAM_MUX_PCSR_OPT, RG_SENINF_CAM_MUX_PCSR_TAG_VC_DT_PAGE_SEL,
	    tag / 4);
	mtk_isp7sp_rmw(cm + SENINF_CAM_MUX_PCSR_TAG_VC_SEL, vc_sel[n], vc);
	mtk_isp7sp_rmw(cm + SENINF_CAM_MUX_PCSR_TAG_VC_SEL, vc_en[n], en);
	mtk_isp7sp_rmw(cm + SENINF_CAM_MUX_PCSR_TAG_DT_SEL, dt_sel[n], dt);
	mtk_isp7sp_rmw(cm + SENINF_CAM_MUX_PCSR_TAG_DT_SEL, dt_en[n], en);
}

#define CAM_MUX_IRQ_CLR_ALL (RO_SENINF_CAM_MUX_PCSR_HSIZE_ERR_IRQ | \
			     RO_SENINF_CAM_MUX_PCSR_VSIZE_ERR_IRQ | \
			     RO_SENINF_CAM_MUX_PCSR_VSYNC_IRQ)

/* V mtk_cam_seninf_disable_cammux(), on the selected register page */
static void mtk_seninf_cammux_disable(void __iomem *cm)
{
	unsigned int i;

	SET(cm + SENINF_CAM_MUX_PCSR_CTRL, CAM_MUX_PCSR_NEXT_SRC_SEL, SENINF_IDLE_SRC_SEL);
	SET(cm + SENINF_CAM_MUX_PCSR_CTRL, RG_SENINF_CAM_MUX_PCSR_SRC_SEL, SENINF_IDLE_SRC_SEL);
	SET(cm + SENINF_CAM_MUX_PCSR_CTRL, RG_SENINF_CAM_MUX_PCSR_EN, 0);
	for (i = 0; i < 4; i++) {
		SET(cm + SENINF_CAM_MUX_PCSR_OPT, RG_SENINF_CAM_MUX_PCSR_TAG_VC_DT_PAGE_SEL, i);
		writel(0, cm + SENINF_CAM_MUX_PCSR_TAG_VC_SEL);
		writel(0, cm + SENINF_CAM_MUX_PCSR_TAG_DT_SEL);
	}
	writel(CAM_MUX_IRQ_CLR_ALL, cm + SENINF_CAM_MUX_PCSR_IRQ_STATUS);
}

static void mtk_seninf_route_on(struct mtk_seninf *priv, struct mtk_seninf_csi *c,
				u32 width, u32 height)
{
	void __iomem *m = priv->base + SENINF_MUX(SENINF_MUX_SV_NORMAL);
	void __iomem *cm = priv->base + SENINF_CAM_MUX(SENINF_CAMMUX_SV_NORMAL);
	void __iomem *gcsr = priv->base + SENINF_CAM_MUX_GCSR;
	int page;
	u32 v;

	/* V mtk_cam_seninf_mux() / set_mux_ctrl() / set_top_mux_ctrl() */
	SET(m + SENINF_MUX_CTRL_0, SENINF_MUX_EN, 1);
	SET(m + SENINF_MUX_CTRL_1, RG_SENINF_MUX_SRC_SEL, SENINF_SRC_MIPI_SENSOR);
	SET(m + SENINF_MUX_CTRL_1, RG_SENINF_MUX_PIX_MODE_SEL, MTK_ISP7SP_PIXEL_MODE);
	SET(m + SENINF_MUX_OPT, RG_SENINF_MUX_VS_SPLIT_EN, 1);
	SET(m + SENINF_MUX_OPT, RG_SENINF_MUX_HSYNC_POL, 0);
	SET(m + SENINF_MUX_OPT, RG_SENINF_MUX_VSYNC_POL, 0);
	v = readl(m + SENINF_MUX_CTRL_0);
	writel(v | 0x6, m + SENINF_MUX_CTRL_0);		/* reset */
	writel(v & 0xfffffff9, m + SENINF_MUX_CTRL_0);
	SET(priv->base + SENINF_TOP_MUX_CTRL_1, RG_SENINF_MUX5_SRC_SEL, c->idx);

	/* VR s_stream_mux(): outer page, then inner page (left selected) */
	for (page = 1; page >= 0; page--) {
		SET(gcsr + SENINF_CAM_MUX_GCSR_DYN_CTRL, RG_SENINF_CAM_MUX_GCSR_DYN_PAGE_SEL, page);
		SET(cm + SENINF_CAM_MUX_PCSR_OPT, RG_SENINF_CAM_MUX_PCSR_VC_SEL, 0);
		SET(cm + SENINF_CAM_MUX_PCSR_OPT, RG_SENINF_CAM_MUX_PCSR_DT_SEL, c->dt);
		SET(cm + SENINF_CAM_MUX_PCSR_OPT, RG_SENINF_CAM_MUX_PCSR_VC_SEL_EN, 1);
		SET(cm + SENINF_CAM_MUX_PCSR_OPT, RG_SENINF_CAM_MUX_PCSR_DT_SEL_EN, 1);
		mtk_seninf_cammux_tag(cm, MTK_ISP7SP_SV_TAG, 0, c->dt, 1);
		SET(cm + SENINF_CAM_MUX_PCSR_CTRL, RG_SENINF_CAM_MUX_PCSR_SRC_SEL,
		    SENINF_MUXVR_SV_NORMAL);
		SET(cm + SENINF_CAM_MUX_PCSR_CHK_CTL, RG_SENINF_CAM_MUX_PCSR_EXP_HSIZE, width);
		SET(cm + SENINF_CAM_MUX_PCSR_CHK_CTL, RG_SENINF_CAM_MUX_PCSR_EXP_VSIZE, height);
		SET(cm + SENINF_CAM_MUX_PCSR_CTRL, RG_SENINF_CAM_MUX_PCSR_CHK_PIX_MODE,
		    MTK_ISP7SP_PIXEL_MODE);
		SET(cm + SENINF_CAM_MUX_PCSR_CTRL, RG_SENINF_CAM_MUX_PCSR_CHK_EN, 1);
		SET(cm + SENINF_CAM_MUX_PCSR_CTRL, RG_SENINF_CAM_MUX_PCSR_EN, 1);
		writel(CAM_MUX_IRQ_CLR_ALL, cm + SENINF_CAM_MUX_PCSR_IRQ_STATUS);
		SET(cm + SENINF_CAM_MUX_PCSR_CTRL, CAM_MUX_PCSR_NEXT_SRC_SEL,
		    SENINF_MUXVR_SV_NORMAL);
	}
}

/* V mtk_cam_seninf_set_idle(): mux off, cam-mux off on both pages */
static void mtk_seninf_route_off(struct mtk_seninf *priv)
{
	void __iomem *cm = priv->base + SENINF_CAM_MUX(SENINF_CAMMUX_SV_NORMAL);
	void __iomem *gcsr = priv->base + SENINF_CAM_MUX_GCSR;
	int page;

	SET(priv->base + SENINF_MUX(SENINF_MUX_SV_NORMAL) + SENINF_MUX_CTRL_0,
	    SENINF_MUX_EN, 0);
	for (page = 1; page >= 0; page--) {
		SET(gcsr + SENINF_CAM_MUX_GCSR_DYN_CTRL, RG_SENINF_CAM_MUX_GCSR_DYN_PAGE_SEL, page);
		mtk_seninf_cammux_disable(cm);
	}
}

static void mtk_seninf_csi_init(struct mtk_seninf *priv, struct mtk_seninf_csi *c,
				unsigned int port)
{
	void __iomem *p = priv->csirx + CSIRX_PORT(port);

	c->port = port;
	c->idx = 2 * port;	/* V mtk_cam_seninf_init_port(): 4D1C port N -> SENINF_(2N+1) */
	c->lanes = priv->ports[port].lanes;
	c->is_cphy = priv->ports[port].is_cphy;
	c->ana_a = p + CSIRX_ANA_A;
	c->ana_b = p + CSIRX_ANA_B;
	c->dphy = p + CSIRX_DPHY;
	c->cphy = p + CSIRX_CPHY;
	c->mac_top = p + CSIRX_MAC_TOP;
	c->csi_a = p + CSIRX_MAC_CSI_A;
	c->csi_b = p + CSIRX_MAC_CSI_B;
	c->sen = priv->base + SENINF_IF(c->idx);
	c->sen_csi2 = priv->base + SENINF_CSI2(c->idx);
}

/* ------------------------------------------------------------------------ */
/* V4L2 subdev                                                              */
/* ------------------------------------------------------------------------ */

/* the sink pad with an enabled link, or -ENOLINK (at most one, see link_setup) */
static int mtk_seninf_enabled_sink(struct mtk_seninf *priv)
{
	unsigned int i;

	for (i = 0; i < SENINF_NUM_SINKS; i++)
		if (media_pad_remote_pad_first(&priv->pads[i]))
			return i;
	return -ENOLINK;
}

static int mtk_seninf_find_sensor(struct mtk_seninf *priv)
{
	struct media_pad *remote;
	int sink;

	sink = mtk_seninf_enabled_sink(priv);
	if (sink < 0)
		return sink;
	remote = media_pad_remote_pad_first(&priv->pads[sink]);
	if (!remote || !is_media_entity_v4l2_subdev(remote->entity))
		return -ENOLINK;
	priv->active_port = sink;

	priv->sensor_sd = media_entity_to_v4l2_subdev(remote->entity);
	priv->sensor_pad = remote->index;
	return 0;
}

static int mtk_seninf_enable_streams(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state, u32 pad,
				     u64 streams_mask)
{
	struct mtk_seninf *priv = sd_to_seninf(sd);
	const struct v4l2_mbus_framefmt *fmt;
	struct mtk_seninf_csi c = { };
	s64 link_freq;
	u64 clk;
	int dt, ret;

	ret = mtk_seninf_find_sensor(priv);
	if (ret)
		return ret;

	fmt = v4l2_subdev_state_get_format(state, priv->active_port);
	dt = mtk_seninf_code_to_dt(fmt->code);
	if (dt < 0)
		return dt;

	mtk_seninf_csi_init(priv, &c, priv->active_port);
	c.dt = dt;

	/*
	 * V4L2 link frequency: D-PHY bit rate / 2 per lane, C-PHY symbol
	 * rate / 2 per trio (pixel_rate = link_freq * 2 * lanes * 16 / k / bpp,
	 * k = 16 for D-PHY and 7 for C-PHY).  data_rate is what the vendor
	 * GET_DATA_RATE_FOR_PHYD/PHYC compute: bps per lane or sps per trio.
	 */
	link_freq = v4l2_get_link_freq(&priv->sensor_sd->entity.pads[priv->sensor_pad],
				       mtk_seninf_dt_bpp(dt) * (c.is_cphy ? 7 : 16),
				       2 * c.lanes * 16);
	if (link_freq < 0) {
		dev_err(priv->dev, "no link frequency from the sensor: %lld\n", link_freq);
		return link_freq;
	}
	c.data_rate = 2 * (u64)link_freq;
	if (c.data_rate >= SENINF_MAX_DATA_RATE) {
		dev_err(priv->dev, "data rate %llu %s unsupported\n", c.data_rate,
			c.is_cphy ? "sps/trio" : "bps/lane");
		return -EINVAL;
	}

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret)
		return ret;

	clk = clk_get_rate(priv->seninf_clk);
	if (c.is_cphy) {
		c.settle = mtk_seninf_settle_cycles(SENINF_CPHY_SETTLE_NS, clk);
	} else {
		c.settle = mtk_seninf_settle(SENINF_DPHY_SETTLE_NS, clk);
		c.hs_trail = mtk_seninf_hs_trail(priv->ports[c.port].dphy_trail_ns,
						 c.data_rate, clk);
	}
	dev_dbg(priv->dev,
		"port %u: %s, %u %s, %llu %s, DT %#x, %ux%u, csi clk %llu Hz, settle %u, hs trail %u\n",
		c.port, c.is_cphy ? "C-PHY" : "D-PHY", c.lanes, c.is_cphy ? "trios" : "lanes",
		c.data_rate, c.is_cphy ? "sps/trio" : "bps/lane", c.dt, fmt->width,
		fmt->height, clk, c.settle, c.hs_trail);

	mtk_seninf_csi_on(priv, &c);
	mtk_seninf_route_on(priv, &c, fmt->width, fmt->height);

	ret = v4l2_subdev_enable_streams(priv->sensor_sd, priv->sensor_pad, BIT(0));
	if (ret) {
		dev_err(priv->dev, "sensor stream on failed: %d\n", ret);
		mtk_seninf_route_off(priv);
		mtk_seninf_csi_off(priv, &c);
		pm_runtime_put(priv->dev);
		return ret;
	}

	return 0;
}

static int mtk_seninf_disable_streams(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state, u32 pad,
				      u64 streams_mask)
{
	struct mtk_seninf *priv = sd_to_seninf(sd);
	struct mtk_seninf_csi c = { };
	int ret;

	ret = v4l2_subdev_disable_streams(priv->sensor_sd, priv->sensor_pad, BIT(0));
	if (ret)
		dev_warn(priv->dev, "sensor stream off failed: %d\n", ret);

	mtk_seninf_csi_init(priv, &c, priv->active_port);
	mtk_seninf_route_off(priv);
	mtk_seninf_csi_off(priv, &c);
	pm_runtime_put(priv->dev);

	return 0;
}

static void mtk_seninf_default_fmt(struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MTK_ISP7SP_DEF_CODE;
	fmt->width = MTK_ISP7SP_DEF_WIDTH;
	fmt->height = MTK_ISP7SP_DEF_HEIGHT;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

static int mtk_seninf_init_state(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state)
{
	unsigned int i;

	for (i = 0; i < SENINF_NUM_PADS; i++)
		mtk_seninf_default_fmt(v4l2_subdev_state_get_format(state, i));

	return 0;
}

static int mtk_seninf_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == SENINF_PAD_SRC) {
		/* the source carries the sink format unchanged */
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state, SENINF_PAD_SRC)->code;
		return 0;
	}

	if (code->index >= ARRAY_SIZE(mtk_seninf_formats))
		return -EINVAL;
	code->code = mtk_seninf_formats[code->index].code;

	return 0;
}

static int mtk_seninf_set_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct mtk_seninf *priv = sd_to_seninf(sd);
	struct v4l2_mbus_framefmt *f;
	int sink;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	/* source pad: read-only, follows the sink */
	if (fmt->pad == SENINF_PAD_SRC) {
		fmt->format = *v4l2_subdev_state_get_format(state, SENINF_PAD_SRC);
		return 0;
	}

	if (mtk_seninf_code_to_dt(fmt->format.code) < 0)
		fmt->format.code = MTK_ISP7SP_DEF_CODE;
	fmt->format.width = clamp_t(u32, ALIGN(fmt->format.width, MTK_ISP7SP_WIDTH_ALIGN),
				    MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	fmt->format.height = clamp_t(u32, fmt->format.height, MTK_ISP7SP_MIN_HEIGHT,
				     MTK_ISP7SP_MAX_HEIGHT);
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->format.colorspace == V4L2_COLORSPACE_DEFAULT)
		fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	f = v4l2_subdev_state_get_format(state, fmt->pad);
	*f = fmt->format;
	/* the source carries the format of the sink with the enabled link */
	sink = mtk_seninf_enabled_sink(priv);
	if (sink < 0 || sink == fmt->pad)
		*v4l2_subdev_state_get_format(state, SENINF_PAD_SRC) = fmt->format;

	return 0;
}

static const struct v4l2_subdev_video_ops mtk_seninf_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops mtk_seninf_pad_ops = {
	.enum_mbus_code = mtk_seninf_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
	.enable_streams = mtk_seninf_enable_streams,
	.disable_streams = mtk_seninf_disable_streams,
};

static const struct v4l2_subdev_ops mtk_seninf_subdev_ops = {
	.video = &mtk_seninf_video_ops,
	.pad = &mtk_seninf_pad_ops,
};

static const struct v4l2_subdev_internal_ops mtk_seninf_internal_ops = {
	.init_state = mtk_seninf_init_state,
};

/*
 * One stream at a time: at most one sink (sensor) link may be enabled.  To
 * switch sensors, disable the enabled sensor link first, then enable the
 * other one; the source pad then takes that sink's format.
 */
static int mtk_seninf_link_setup(struct media_entity *entity,
				 const struct media_pad *local,
				 const struct media_pad *remote, u32 flags)
{
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(entity);
	struct mtk_seninf *priv = sd_to_seninf(sd);
	struct v4l2_subdev_state *state;
	int sink;

	if (!(local->flags & MEDIA_PAD_FL_SINK) || !(flags & MEDIA_LNK_FL_ENABLED))
		return 0;

	sink = mtk_seninf_enabled_sink(priv);
	if (sink >= 0 && sink != local->index) {
		dev_dbg(priv->dev, "sink %d already enabled, disable it first\n", sink);
		return -EBUSY;
	}

	state = v4l2_subdev_lock_and_get_active_state(sd);
	*v4l2_subdev_state_get_format(state, SENINF_PAD_SRC) =
		*v4l2_subdev_state_get_format(state, local->index);
	v4l2_subdev_unlock_state(state);

	return 0;
}

static const struct media_entity_operations mtk_seninf_entity_ops = {
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
	.link_setup = mtk_seninf_link_setup,
	.link_validate = v4l2_subdev_link_validate,
};

/* ------------------------------------------------------------------------ */
/* async: the sensors on the sink ports                                     */
/* ------------------------------------------------------------------------ */

/* start the sink pad (and the source, for the enabled link) at the sensor's format */
static void mtk_seninf_init_sink_fmt(struct mtk_seninf *priv, struct v4l2_subdev *sensor,
				     unsigned int port, bool enabled)
{
	struct v4l2_subdev_format sfmt = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_subdev_state *state;
	unsigned int i;

	for (i = 0; i < sensor->entity.num_pads; i++)
		if (sensor->entity.pads[i].flags & MEDIA_PAD_FL_SOURCE)
			break;
	if (i == sensor->entity.num_pads)
		return;
	sfmt.pad = i;
	if (v4l2_subdev_call_state_active(sensor, pad, get_fmt, &sfmt) ||
	    mtk_seninf_code_to_dt(sfmt.format.code) < 0)
		return;

	state = v4l2_subdev_lock_and_get_active_state(&priv->sd);
	*v4l2_subdev_state_get_format(state, port) = sfmt.format;
	if (enabled)
		*v4l2_subdev_state_get_format(state, SENINF_PAD_SRC) = sfmt.format;
	v4l2_subdev_unlock_state(state);
}

static int mtk_seninf_notify_bound(struct v4l2_async_notifier *notifier,
				   struct v4l2_subdev *sensor,
				   struct v4l2_async_connection *asc)
{
	struct mtk_seninf *priv = container_of(notifier, struct mtk_seninf, notifier);
	struct mtk_seninf_async *s = container_of(asc, struct mtk_seninf_async, base);
	/* deterministic default route: the lowest port, whatever binds first */
	u32 flags = s->port == priv->default_port ? MEDIA_LNK_FL_ENABLED : 0;
	int ret;

	ret = v4l2_create_fwnode_links_to_pad(sensor, &priv->pads[s->port], flags);
	if (ret) {
		dev_err(priv->dev, "failed to link %s to port %u: %d\n",
			sensor->name, s->port, ret);
		return ret;
	}

	mtk_seninf_init_sink_fmt(priv, sensor, s->port, flags);

	/*
	 * Register the device nodes of what is bound so far (this seninf
	 * and its sensors) right away: with several sensors, one that never
	 * probes would otherwise keep the CAMSV notifier from completing and
	 * hide the nodes of the working ones.  Nodes already registered are
	 * skipped, also by the CAMSV notifier's complete().
	 */
	ret = v4l2_device_register_subdev_nodes(sensor->v4l2_dev);
	if (ret)
		dev_warn(priv->dev, "failed to register subdev nodes: %d\n", ret);

	dev_dbg(priv->dev, "bound %s on CSI port %u (%s)\n", sensor->name, s->port,
		flags ? "enabled" : "disabled");
	return 0;
}

static const struct v4l2_async_notifier_operations mtk_seninf_notify_ops = {
	.bound = mtk_seninf_notify_bound,
};

static int mtk_seninf_parse_dt(struct mtk_seninf *priv)
{
	struct fwnode_handle *fwnode = dev_fwnode(priv->dev);
	unsigned int port, found = 0;
	int ret;

	for (port = 0; port < SENINF_NUM_SINKS; port++) {
		struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_UNKNOWN };
		struct mtk_seninf_async *s;
		struct fwnode_handle *ep;
		unsigned int lanes;
		bool cphy;

		ep = fwnode_graph_get_endpoint_by_id(fwnode, port, 0, 0);
		if (!ep)
			continue;

		ret = v4l2_fwnode_endpoint_parse(ep, &vep);
		if (ret || (vep.bus_type != V4L2_MBUS_CSI2_DPHY &&
			    vep.bus_type != V4L2_MBUS_CSI2_CPHY)) {
			dev_err(priv->dev, "port %u: invalid endpoint (CSI-2 D-PHY or C-PHY)\n",
				port);
			ret = ret ?: -EINVAL;
			goto err_put;
		}
		cphy = vep.bus_type == V4L2_MBUS_CSI2_CPHY;
		lanes = vep.bus.mipi_csi2.num_data_lanes;
		/* V csirx_dphy_setting() 4D1C: 2/4 lanes; V csirx_cphy_setting(): 1..3 trios */
		if (cphy ? (lanes < 1 || lanes > 3) : (lanes != 2 && lanes != 4)) {
			dev_err(priv->dev, "port %u: %u %s unsupported\n", port, lanes,
				cphy ? "C-PHY trios" : "D-PHY data lanes");
			ret = -EINVAL;
			goto err_put;
		}

		/* the sensor mode's vendor csi_param.dphy_trail, if it has one */
		if (!cphy)
			fwnode_property_read_u32(ep, "mediatek,dphy-trail-ns",
						 &priv->ports[port].dphy_trail_ns);

		s = v4l2_async_nf_add_fwnode_remote(&priv->notifier, ep,
						    struct mtk_seninf_async);
		fwnode_handle_put(ep);
		if (IS_ERR(s))
			return PTR_ERR(s);
		s->port = port;
		priv->ports[port].is_cphy = cphy;
		priv->ports[port].lanes = lanes;
		if (!found)
			priv->default_port = port;
		found++;
		continue;
err_put:
		fwnode_handle_put(ep);
		return ret;
	}

	if (!found)
		return dev_err_probe(priv->dev, -ENODEV, "no sensor endpoint\n");
	return 0;
}

/* ------------------------------------------------------------------------ */
/* platform device                                                          */
/* ------------------------------------------------------------------------ */

static int mtk_seninf_runtime_suspend(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);
	return 0;
}

static int mtk_seninf_runtime_resume(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(priv->num_clks, priv->clks);
}

static void mtk_seninf_pm_disable(struct device *dev)
{
	/* a device held active through power/control still has its clocks on */
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		mtk_seninf_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
}

static int mtk_seninf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *pd_list;
	struct mtk_seninf *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;
	platform_set_drvdata(pdev, priv);

	priv->base = devm_platform_ioremap_resource_byname(pdev, "seninf");
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	priv->csirx = devm_platform_ioremap_resource_byname(pdev, "csi-rx");
	if (IS_ERR(priv->csirx))
		return PTR_ERR(priv->csirx);

	/* CAM_MAIN (seninf-top) + CSI_RX (PHY/MAC) */
	ret = devm_pm_domain_attach_list(dev, NULL, &pd_list);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to attach power domains\n");

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks, "failed to get clocks\n");
	for (i = 0; i < priv->num_clks; i++)
		if (!strcmp(priv->clks[i].id, "seninf"))
			priv->seninf_clk = priv->clks[i].clk;
	if (!priv->seninf_clk)
		return dev_err_probe(dev, -EINVAL, "no \"seninf\" clock\n");

	v4l2_subdev_init(&priv->sd, &mtk_seninf_subdev_ops);
	priv->sd.internal_ops = &mtk_seninf_internal_ops;
	priv->sd.dev = dev;
	priv->sd.owner = THIS_MODULE;
	priv->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	priv->sd.fwnode = dev_fwnode(dev);
	priv->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	priv->sd.entity.ops = &mtk_seninf_entity_ops;
	strscpy(priv->sd.name, dev_name(dev), sizeof(priv->sd.name));
	v4l2_set_subdevdata(&priv->sd, priv);

	for (i = 0; i < SENINF_NUM_SINKS; i++)
		priv->pads[i].flags = MEDIA_PAD_FL_SINK;
	priv->pads[SENINF_PAD_SRC].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&priv->sd.entity, SENINF_NUM_PADS, priv->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(&priv->sd);
	if (ret)
		goto err_entity;

	v4l2_async_subdev_nf_init(&priv->notifier, &priv->sd);
	priv->notifier.ops = &mtk_seninf_notify_ops;
	ret = mtk_seninf_parse_dt(priv);
	if (ret)
		goto err_nf;

	ret = v4l2_async_nf_register(&priv->notifier);
	if (ret)
		goto err_nf;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&priv->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	mtk_seninf_pm_disable(dev);
	v4l2_async_nf_unregister(&priv->notifier);
err_nf:
	v4l2_async_nf_cleanup(&priv->notifier);
	v4l2_subdev_cleanup(&priv->sd);
err_entity:
	media_entity_cleanup(&priv->sd.entity);
	return ret;
}

static void mtk_seninf_remove(struct platform_device *pdev)
{
	struct mtk_seninf *priv = platform_get_drvdata(pdev);

	v4l2_async_unregister_subdev(&priv->sd);
	v4l2_async_nf_unregister(&priv->notifier);
	v4l2_async_nf_cleanup(&priv->notifier);
	v4l2_subdev_cleanup(&priv->sd);
	media_entity_cleanup(&priv->sd.entity);
	mtk_seninf_pm_disable(&pdev->dev);
}

/*
 * Runtime PM gates and unprepares the clocks, so that the PLLs behind the
 * topckgen muxes can go off; system sleep forces the runtime suspended
 * state.  A running stream refuses system sleep.
 */
static int mtk_seninf_suspend_late(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);
	struct v4l2_subdev_state *state;
	bool streaming;

	state = v4l2_subdev_lock_and_get_active_state(&priv->sd);
	streaming = v4l2_subdev_is_streaming(&priv->sd);
	v4l2_subdev_unlock_state(state);
	if (streaming)
		return -EBUSY;

	return pm_runtime_force_suspend(dev);
}

static const struct dev_pm_ops mtk_seninf_pm_ops = {
	RUNTIME_PM_OPS(mtk_seninf_runtime_suspend, mtk_seninf_runtime_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(mtk_seninf_suspend_late, pm_runtime_force_resume)
};

static const struct of_device_id mtk_seninf_of_match[] = {
	{ .compatible = "mediatek,mt6878-seninf" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_seninf_of_match);

static struct platform_driver mtk_seninf_driver = {
	.probe = mtk_seninf_probe,
	.remove = mtk_seninf_remove,
	.driver = {
		.name = "mtk-seninf-isp7sp",
		.of_match_table = mtk_seninf_of_match,
		.pm = pm_ptr(&mtk_seninf_pm_ops),
	},
};
module_platform_driver(mtk_seninf_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek ISP 7sp SENINF CSI-2 receiver driver");
MODULE_LICENSE("GPL");
