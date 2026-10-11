// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek ISP 7sp (MT6878) CAMSV raw capture: one CAMSV engine used as a
 * plain raw DMA behind the SENINF cam-mux, exposed as a V4L2 video capture
 * node.  The driver owns the media device; the graph is
 *
 *   sensor -> seninf (mtk-seninf-isp7sp) -> camsv video node
 *
 * CAMSV5 (the engine with its own "normal" cam-mux 0x20) is used with one
 * tag (2) and frame buffer control (FBC) with one hardware buffer at a time:
 * the done interrupt completes it and arms the next queued buffer.  RAW10
 * sensors only, written either in the MediaTek packed layout with all 10
 * bits (V4L2_PIX_FMT_MTISP_S*10, the default) or as 8 bits per pixel
 * (V4L2_PIX_FMT_S*8, the 8 MSBs), the one layout of the two that
 * libcamera's software ISP reads.
 *
 * The media device reports the driver name "mtk-seninf", the name libcamera's
 * "simple" pipeline handler matches for MediaTek SENINF-based capture
 * (supportedDevices in src/libcamera/pipeline/simple/simple.cpp).
 *
 * Register programming: MediaTek GPL isp7sp/isp7s drivers
 * (github.com/NothingOSS/android_kernel_modules_nothing_mt6878, mtkcam/camsys):
 *   VS = isp7sp/cam/mtk_cam-sv.c        reset, enable, disable
 *   VL = isp7s/cam_legacy/mtk_cam-sv.c  direct per-tag programming
 *   VP = isp7sp/cam/mtk_cam-plat-mt6878.c  MT6878 DMA FIFO thresholds
 * The stock driver has the per-frame settings composed by a closed userspace
 * daemon into command queues; here the same registers are written directly.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_isp7sp.h"
#include "mtk_camsv_regs.h"

#define CAMSV_DRV_NAME		"mtk-camsv-isp7sp"

#define CAMSV_TAG		MTK_ISP7SP_SV_TAG
#define CAMSV_TAG_OFS(t)	(0x40 * (t))
#define CAMSV_NUM_TAGS		8
#define CAMSV_TG_FMT_RAW10	1	/* FMT_TAG: SV_TG_FMT_RAW10 */
#define CAMSV_DONE_MASK		(BIT(0) | BIT(16))

/* SMI larb29 port of the CAMSV5 image DMA (M4U port 0x3a6 "l29_imgo_e") */
#define CAMSV_LARB_PORT_IMGO	6
#define SMI_LARB_NONSEC_CON(p)	(0x380 + 4 * (p))
#define SMI_LARB_MMU_EN		BIT(0)
#define SMI_LARB_BANK		GENMASK(15, 8)

/* VP get_sv_dma_th_setting(CAMSV_4) with FIFO_THRESHOLD() */
#define CAMSV4_IMG_P1		352
#define CAMSV4_LB_IMG		70
#define CAMSV_CQ_FIFO		64

struct mtk_camsv_format {
	u32 fourcc;
	u32 code;
	u8 bpp;		/* bits per pixel in memory */
	u8 unpack;	/* FORMAT_TAG.UNPACK_MODE */
};

/*
 * FMT_TAG is RAW10 (VL mtk_cam_sv_format_sel()) for all of these: the input
 * is the sensor's RAW10 stream.
 * - UNPACK_MODE 0: MediaTek packing, 10 bits per pixel (E5/E6, V4L2 capture).
 * - UNPACK_MODE 1: the vendor sets it for V4L2_PIX_FMT_S*10 expecting 16-bit
 *   samples (VL mtk_cam_sv_pak_sel(), mtk_cam_sv_xsize_cal()), but on MT6878
 *   camsv5 it writes one byte per pixel, the 8 MSBs, so a line holds width
 *   bytes of image data.  It is therefore exposed as 8-bit Bayer.
 * The first entry is the default; libcamera ignores the MTISP fourccs and
 * picks the 8-bit ones.
 */
static const struct mtk_camsv_format mtk_camsv_formats[] = {
	{ V4L2_PIX_FMT_MTISP_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, 10, 0 },
	{ V4L2_PIX_FMT_MTISP_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, 10, 0 },
	{ V4L2_PIX_FMT_MTISP_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, 10, 0 },
	{ V4L2_PIX_FMT_MTISP_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, 10, 0 },
	{ V4L2_PIX_FMT_SBGGR8, MEDIA_BUS_FMT_SBGGR10_1X10, 8, 1 },
	{ V4L2_PIX_FMT_SGBRG8, MEDIA_BUS_FMT_SGBRG10_1X10, 8, 1 },
	{ V4L2_PIX_FMT_SGRBG8, MEDIA_BUS_FMT_SGRBG10_1X10, 8, 1 },
	{ V4L2_PIX_FMT_SRGGB8, MEDIA_BUS_FMT_SRGGB10_1X10, 8, 1 },
};

struct mtk_camsv_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
};

struct mtk_camsv {
	struct device *dev;
	void __iomem *base;
	void __iomem *dma;
	void __iomem *scq;
	void __iomem *base_inner;
	void __iomem *larb;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq_done;
	int irq_err;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *seninf;
	u32 seninf_pad;

	struct video_device vdev;
	struct media_pad vdev_pad;
	struct media_pipeline pipe;
	struct vb2_queue queue;
	struct mutex lock;		/* video device and queue */

	struct v4l2_pix_format fmt;
	const struct mtk_camsv_format *fmtinfo;

	spinlock_t irqlock;		/* buffer lists and FBC state */
	struct list_head queued;
	struct mtk_camsv_buffer *active;
	bool streaming;
	bool dma_idle;		/* DMA and CQ reset acknowledged since the last start */
	bool dma_failed;	/* a reset was not acknowledged: keep the power on */
	u8 last_wcnt;
	u8 last_drop;
	u32 sequence;
};

#define SET(addr, field, val)	mtk_isp7sp_rmw(addr, field, val)

static inline struct mtk_camsv_buffer *to_camsv_buf(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct mtk_camsv_buffer, vb);
}

static const struct mtk_camsv_format *mtk_camsv_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_camsv_formats); i++)
		if (mtk_camsv_formats[i].fourcc == fourcc)
			return &mtk_camsv_formats[i];
	return NULL;
}

/* VL mtk_cam_sv_xsize_cal(): bytes per line, 16-byte aligned in 8-pixel mode */
static u32 mtk_camsv_stride(const struct mtk_camsv_format *f, u32 width)
{
	return ALIGN(width * f->bpp / 8, 16);
}

/* ------------------------------------------------------------------------ */
/* hardware                                                                 */
/* ------------------------------------------------------------------------ */

static void __iomem *mtk_camsv_tag(void __iomem *b, u32 reg)
{
	return b + reg + CAMSV_TAG_OFS(CAMSV_TAG);
}

/* VS sv_reset(), without the SMI common clamp (no vendor SMI driver) */
static int mtk_camsv_reset(struct mtk_camsv *sv)
{
	u32 v;
	int ret;

	writel(0, sv->dma + REG_CAMSVDMATOP_SW_RST_CTL);
	writel(1, sv->dma + REG_CAMSVDMATOP_SW_RST_CTL);
	wmb(); /* reset request before polling the ack */
	ret = readl_poll_timeout(sv->dma + REG_CAMSVDMATOP_SW_RST_CTL, v,
				 v & 0x2, 10, 100000);
	if (ret) {
		dev_err(sv->dev, "DMA reset not acknowledged (SW_RST_CTL %#x)\n", v);
		WRITE_ONCE(sv->dma_failed, true);
		return ret;
	}
	writel(0, sv->base + REG_CAMSVCENTRAL_DCM_DIS);
	writel(0, sv->base + REG_CAMSVCENTRAL_SW_CTL);
	writel(1, sv->base + REG_CAMSVCENTRAL_SW_CTL);
	writel(0, sv->dma + REG_CAMSVDMATOP_SW_RST_CTL);
	writel(0, sv->base + REG_CAMSVCENTRAL_SW_CTL);
	wmb(); /* central reset done before the CQ reset */

	writel(0, sv->scq + REG_CAMSVCQTOP_SW_RST_CTL);
	writel(1, sv->scq + REG_CAMSVCQTOP_SW_RST_CTL);
	wmb(); /* reset request before polling the ack */
	ret = readl_poll_timeout(sv->scq + REG_CAMSVCQTOP_SW_RST_CTL, v,
				 v & 0x2, 10, 100000);
	if (ret) {
		dev_err(sv->dev, "CQ reset not acknowledged (SW_RST_CTL %#x)\n", v);
		WRITE_ONCE(sv->dma_failed, true);
		return ret;
	}
	writel(0, sv->scq + REG_CAMSVCQTOP_SW_RST_CTL);
	SET(sv->scq + REG_CAMSVCQ_CQ_EN, CAMSVCQ_CQ_EN_CAMSVCQ_CQ_RESET, 1);
	SET(sv->scq + REG_CAMSVCQ_CQ_SUB_EN, CAMSVCQ_CQ_SUB_EN_CAMSVCQ_CQ_SUB_RESET, 1);
	SET(sv->scq + REG_CAMSVCQ_CQ_SUB_EN, CAMSVCQ_CQ_SUB_EN_CAMSVCQ_CQ_SUB_RESET, 0);
	SET(sv->scq + REG_CAMSVCQ_CQ_EN, CAMSVCQ_CQ_EN_CAMSVCQ_CQ_RESET, 0);

	WRITE_ONCE(sv->dma_idle, true);
	return 0;
}

static void mtk_camsv_toggle_tg_db(struct mtk_camsv *sv)
{
	SET(sv->base + REG_CAMSVCENTRAL_PATH_CFG,
	    CAMSVCENTRAL_PATH_CFG_SYNC_VF_EN_DB_LOAD_DIS, 1);
	SET(sv->base + REG_CAMSVCENTRAL_PATH_CFG,
	    CAMSVCENTRAL_PATH_CFG_SYNC_VF_EN_DB_LOAD_DIS, 0);
}

static void mtk_camsv_toggle_db(struct mtk_camsv *sv)
{
	SET(sv->base + REG_CAMSVCENTRAL_MODULE_DB, CAMSVCENTRAL_MODULE_DB_CAM_DB_EN, 0);
	SET(sv->base + REG_CAMSVCENTRAL_MODULE_DB, CAMSVCENTRAL_MODULE_DB_CAM_DB_EN, 1);
}

/* FIFO_THRESHOLD(): high = sz * hn / hd, low = sz * ln / ld */
static u32 mtk_camsv_fifo_th(u32 sz, u32 hn, u32 hd, u32 ln, u32 ld)
{
	return ((sz * hn / hd) & 0xfff) << 16 | ((sz * ln / ld) & 0xfff);
}

/* CQI read DMA FIFO thresholds, CON0..CON4 at @con0 */
static void mtk_camsv_cqi_fifo(void __iomem *con0)
{
	const u32 fifo = CAMSV_CQ_FIFO;

	writel((0x10 << 24) | fifo, con0);
	writel(BIT(28) | mtk_camsv_fifo_th(fifo, 2, 10, 1, 10), con0 + 0x4);
	writel(BIT(28) | mtk_camsv_fifo_th(fifo, 2, 10, 1, 10), con0 + 0x8);
	writel(BIT(31) | mtk_camsv_fifo_th(fifo, 4, 10, 3, 10), con0 + 0xc);
	writel(BIT(31) | mtk_camsv_fifo_th(fifo, 1, 10, 0, 10), con0 + 0x10);
}

/* VS mtk_cam_sv_dmao_common_config(), CAMSV_4 (camsv5) + CQI */
static void mtk_camsv_dmao_common(struct mtk_camsv *sv)
{
	const u32 img = CAMSV4_IMG_P1, lb = CAMSV4_LB_IMG;
	void __iomem *d = sv->dma;

	writel(BIT(31) | mtk_camsv_fifo_th(max(img, lb), 4, 10, 3, 10),
	       d + REG_CAMSVDMATOP_CON3_IMG);
	writel(BIT(28) | mtk_camsv_fifo_th(img, 2, 10, 1, 10), d + REG_CAMSVDMATOP_CON2_IMG);
	writel(BIT(28) | mtk_camsv_fifo_th(img, 2, 10, 1, 10), d + REG_CAMSVDMATOP_CON1_IMG);
	writel(BIT(31) | mtk_camsv_fifo_th(img, 1, 10, 0, 10), d + REG_CAMSVDMATOP_CON4_IMG);
	writel(0xfff, d + REG_CAMSVSTG1_EN_CTRL);
	writel(0xfff, d + REG_CAMSVSTG1_INIT_MODE_CTRL);
	mtk_camsv_cqi_fifo(sv->scq + REG_CAMSV_M1_CQI_ORIRDMA_CON0);
	mtk_camsv_cqi_fifo(sv->scq + REG_CAMSV_M2_CQI_ORIRDMA_CON0);
}

/* reset + common + per-tag configuration, FBC enabled and empty */
static int mtk_camsv_config(struct mtk_camsv *sv)
{
	void __iomem *b = sv->base;
	const u32 t = CAMSV_TAG;
	u32 v;
	int ret;

	ret = mtk_camsv_reset(sv);
	if (ret)
		return ret;
	mtk_camsv_dmao_common(sv);

	/* VL mtk_cam_sv_central_common_config() */
	SET(b + REG_CAMSVCENTRAL_TIME_STAMP_CTL, CAMSVCENTRAL_TIME_STAMP_CTL_TIME_STP_EN, 1);
	SET(b + REG_CAMSVCENTRAL_VF_CON, CAMSVCENTRAL_VF_CON_SINGLE_MODE, 0);
	SET(b + REG_CAMSVCENTRAL_PATH_CFG, CAMSVCENTRAL_PATH_CFG_SYNC_VF_EN_DB_LOAD_DIS, 0);
	SET(b + REG_CAMSVCENTRAL_MODULE_DB, CAMSVCENTRAL_MODULE_DB_CAM_DB_EN, 0);
	SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_CAM_SUB_EN, 0);
	SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_DOWN_SAMPLE_EN, 0);
	SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_SOF_SUB_EN, 0);
	SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_VS_SUB_EN, 0);
	SET(b + REG_CAMSVCENTRAL_SUB_PERIOD, CAMSVCENTRAL_SUB_PERIOD_DOWN_SAMPLE_PERIOD, 0);
	SET(b + REG_CAMSVCENTRAL_SUB_PERIOD, CAMSVCENTRAL_SUB_PERIOD_SOF_PERIOD, 0);
	SET(b + REG_CAMSVCENTRAL_SUB_PERIOD, CAMSVCENTRAL_SUB_PERIOD_VS_PERIOD, 0);
	writel(BIT(t), b + REG_CAMSVCENTRAL_GROUP_TAG0);
	writel(CAMSV_DONE_MASK, b + REG_CAMSVCENTRAL_DONE_STATUS_EN);
	SET(b + REG_CAMSVCENTRAL_ERR_CTL, CAMSVCENTRAL_ERR_CTL_GRAB_ERR_EN, 1);

	/* VL mtk_cam_sv_central_pertag_config() */
	writel(BIT(t), b + REG_CAMSVCENTRAL_FIRST_TAG);
	writel(sv->fmt.width << 16, mtk_camsv_tag(b, REG_CAMSVCENTRAL_GRAB_PXL_TAG1));
	writel(sv->fmt.height << 16, mtk_camsv_tag(b, REG_CAMSVCENTRAL_GRAB_LIN_TAG1));
	SET(mtk_camsv_tag(b, REG_CAMSVCENTRAL_FORMAT_TAG1),
	    CAMSVCENTRAL_FORMAT_TAG1_FMT_TAG1, CAMSV_TG_FMT_RAW10);
	v = readl(b + REG_CAMSVCENTRAL_ERR_STATUS_EN) | BIT(8 + t * 3) | BIT(9 + t * 3);
	writel(v, b + REG_CAMSVCENTRAL_ERR_STATUS_EN);
	v = readl(b + REG_CAMSVCENTRAL_SOF_STATUS_EN) | BIT(2 + t * 4);
	writel(v, b + REG_CAMSVCENTRAL_SOF_STATUS_EN);
	SET(mtk_camsv_tag(b, REG_CAMSVCENTRAL_FORMAT_TAG1),
	    CAMSVCENTRAL_FORMAT_TAG1_UNPACK_MODE_TAG1, sv->fmtinfo->unpack);
	SET(mtk_camsv_tag(b, REG_CAMSVCENTRAL_FORMAT_TAG1),
	    CAMSVCENTRAL_FORMAT_TAG1_UFE_EN_TAG1, 0);

	/* VL mtk_cam_sv_dmao_pertag_config() */
	SET(mtk_camsv_tag(sv->dma, REG_CAMSVDMATOP_WDMA_BASIC_IMG1),
	    CAMSVDMATOP_WDMA_BASIC_IMG1_STRIDE_IMG1, sv->fmt.bytesperline);

	/* VL mtk_cam_sv_fbc_pertag_config() + fbc_pertag_enable() */
	writel(0, mtk_camsv_tag(b, REG_CAMSVCENTRAL_FBC0_TAG1));
	SET(mtk_camsv_tag(b, REG_CAMSVCENTRAL_FBC0_TAG1),
	    CAMSVCENTRAL_FBC0_TAG1_FBC_SUB_EN_TAG1, 0);
	SET(mtk_camsv_tag(b, REG_CAMSVCENTRAL_FBC0_TAG1),
	    CAMSVCENTRAL_FBC0_TAG1_FBC_EN_TAG1, 1);

	/* DMA enable of our tag (the layout the stock composer uses: BIT(tag)) */
	writel(BIT(t), b + REG_CAMSVCENTRAL_DMA_EN_IMG);

	if (readl(b + REG_CAMSVCENTRAL_SEN_MODE) & CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF)
		SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF, 0);

	return 0;
}

/* isp7sp unit_test ut_mtk_camsv_central_common_enable() */
static void mtk_camsv_hw_enable(struct mtk_camsv *sv)
{
	mtk_camsv_toggle_db(sv);
	mtk_camsv_toggle_tg_db(sv);
	SET(sv->base + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_CMOS_EN, 1);
	SET(sv->base + REG_CAMSVCENTRAL_VF_CON, CAMSVCENTRAL_VF_CON_VFDATA_EN, 1);
}

/* VS mtk_cam_sv_central_common_disable() + mtk_cam_sv_fbc_disable() */
static int mtk_camsv_hw_disable(struct mtk_camsv *sv)
{
	void __iomem *b = sv->base;
	unsigned int i;
	int ret;

	writel(1, b + REG_CAMSVCENTRAL_DCM_DIS);
	writel(0, b + REG_CAMSVCENTRAL_DONE_STATUS_EN);
	writel(0, b + REG_CAMSVCENTRAL_ERR_STATUS_EN);
	writel(0, b + REG_CAMSVCENTRAL_SOF_STATUS_EN);
	for (i = 0; i < CAMSV_NUM_TAGS; i++) {
		writel(0, sv->base_inner + REG_CAMSVCENTRAL_GRAB_PXL_TAG1 + CAMSV_TAG_OFS(i));
		writel(0, sv->base_inner + REG_CAMSVCENTRAL_GRAB_LIN_TAG1 + CAMSV_TAG_OFS(i));
	}
	SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF, 1);
	SET(b + REG_CAMSVCENTRAL_VF_CON, CAMSVCENTRAL_VF_CON_VFDATA_EN, 0);
	mtk_camsv_toggle_tg_db(sv);
	SET(b + REG_CAMSVCENTRAL_SEN_MODE, CAMSVCENTRAL_SEN_MODE_CMOS_EN, 0);
	ret = mtk_camsv_reset(sv);
	writel(0, b + REG_CAMSVCENTRAL_DMA_EN_IMG);
	writel(0, b + REG_E_CAMSVCENTRAL_DCIF_SET);
	writel(0, b + REG_E_CAMSVCENTRAL_DCIF_SEL);
	mtk_camsv_toggle_db(sv);
	writel(0, mtk_camsv_tag(b, REG_CAMSVCENTRAL_FBC0_TAG1));

	return ret;
}

/* VL mtk_cam_sv_enquehwbuf(): address, then one buffer into the FBC */
static void mtk_camsv_arm(struct mtk_camsv *sv, struct mtk_camsv_buffer *buf)
{
	void __iomem *b = sv->base;

	writel(sv->sequence, mtk_camsv_tag(b, REG_CAMSVCENTRAL_FH_SPARE_TAG_1));
	writel(lower_32_bits(buf->addr),
	       mtk_camsv_tag(sv->dma, REG_CAMSVDMATOP_WDMA_BASE_ADDR_IMG1));
	writel(upper_32_bits(buf->addr) & 0xf,
	       mtk_camsv_tag(sv->dma, REG_CAMSVDMATOP_WDMA_BASE_ADDR_MSB_IMG1));
	SET(mtk_camsv_tag(b, REG_CAMSVCENTRAL_FBC0_TAG1), CAMSVCENTRAL_FBC0_TAG1_RCNT_INC_TAG1, 1);
	sv->active = buf;
}

static void mtk_camsv_arm_next(struct mtk_camsv *sv)
{
	struct mtk_camsv_buffer *buf;

	lockdep_assert_held(&sv->irqlock);

	if (sv->active || !sv->streaming || list_empty(&sv->queued))
		return;
	buf = list_first_entry(&sv->queued, struct mtk_camsv_buffer, list);
	list_del(&buf->list);
	mtk_camsv_arm(sv, buf);
}

static irqreturn_t mtk_camsv_irq_done(int irq, void *data)
{
	struct mtk_camsv *sv = data;
	struct mtk_camsv_buffer *buf = NULL;
	u32 status, fbc1, seq = 0;
	u8 wcnt, drop;

	status = readl(sv->base + REG_CAMSVCENTRAL_DONE_STATUS);	/* read-clear */
	if (!(status & CAMSV_DONE_MASK))
		return IRQ_NONE;

	spin_lock(&sv->irqlock);
	fbc1 = readl(mtk_camsv_tag(sv->base, REG_CAMSVCENTRAL_FBC1_TAG1));
	wcnt = FIELD_GET(CAMSVCENTRAL_FBC1_TAG1_WCNT_TAG1, fbc1);
	drop = FIELD_GET(CAMSVCENTRAL_FBC1_TAG1_DROP_CNT_TAG1, fbc1);
	/* frames seen = buffers written + frames dropped (7-bit counter) */
	sv->sequence += (u8)(wcnt - sv->last_wcnt) + ((drop - sv->last_drop) & 0x7f);
	/* the armed buffer is complete once the FBC write count advanced */
	if (sv->active && wcnt != sv->last_wcnt) {
		buf = sv->active;
		sv->active = NULL;
		seq = sv->sequence ? sv->sequence - 1 : 0;
	}
	dev_dbg(sv->dev, "done %#x fbc1 %#x (rcnt %lu wcnt %u cnt %lu drop %u) seq %u%s\n",
		status, fbc1, FIELD_GET(CAMSVCENTRAL_FBC1_TAG1_RCNT_TAG1, fbc1), wcnt,
		FIELD_GET(CAMSVCENTRAL_FBC1_TAG1_FBC_CNT_TAG1, fbc1), drop, sv->sequence,
		buf ? " complete" : "");
	sv->last_wcnt = wcnt;
	sv->last_drop = drop;
	mtk_camsv_arm_next(sv);
	spin_unlock(&sv->irqlock);

	if (buf) {
		buf->vb.vb2_buf.timestamp = ktime_get_ns();
		buf->vb.sequence = seq;
		buf->vb.field = V4L2_FIELD_NONE;
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}

	return IRQ_HANDLED;
}

static irqreturn_t mtk_camsv_irq_err(int irq, void *data)
{
	struct mtk_camsv *sv = data;
	u32 err = readl(sv->base_inner + REG_CAMSVCENTRAL_ERR_STATUS);

	if (!err)
		return IRQ_NONE;
	dev_err_ratelimited(sv->dev, "error status %#x\n", err);
	return IRQ_HANDLED;
}

/*
 * The CAMSV5 image DMA must go through the IOMMU: the secure world owns the
 * larb MMU enables on MT6878.  Refuse to stream on an untranslated port, where
 * an IOVA would be a physical address.
 */
static int mtk_camsv_check_larb(struct mtk_camsv *sv)
{
	u32 v;

	if (!sv->larb)
		return 0;
	v = readl(sv->larb + SMI_LARB_NONSEC_CON(CAMSV_LARB_PORT_IMGO));
	if (!(v & SMI_LARB_MMU_EN) || FIELD_GET(SMI_LARB_BANK, v)) {
		dev_err(sv->dev, "larb port %u not translated (NON_SEC_CON %#x)\n",
			CAMSV_LARB_PORT_IMGO, v);
		return -EIO;
	}
	return 0;
}

/* ------------------------------------------------------------------------ */
/* vb2                                                                      */
/* ------------------------------------------------------------------------ */

static int mtk_camsv_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				 unsigned int *nplanes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct mtk_camsv *sv = vb2_get_drv_priv(q);

	if (*nplanes)
		return sizes[0] < sv->fmt.sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = sv->fmt.sizeimage;
	return 0;
}

static int mtk_camsv_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_camsv *sv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_camsv_buffer *buf = to_camsv_buf(to_vb2_v4l2_buffer(vb));

	if (vb2_plane_size(vb, 0) < sv->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, sv->fmt.sizeimage);
	buf->addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (buf->addr & 0xf)
		return -EINVAL;
	return 0;
}

static void mtk_camsv_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_camsv *sv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_camsv_buffer *buf = to_camsv_buf(to_vb2_v4l2_buffer(vb));
	unsigned long flags;

	spin_lock_irqsave(&sv->irqlock, flags);
	list_add_tail(&buf->list, &sv->queued);
	mtk_camsv_arm_next(sv);
	spin_unlock_irqrestore(&sv->irqlock, flags);
}

static void mtk_camsv_return_buffers(struct mtk_camsv *sv, enum vb2_buffer_state state)
{
	struct mtk_camsv_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&sv->irqlock, flags);
	if (sv->active) {
		list_add(&sv->active->list, &sv->queued);
		sv->active = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &sv->queued, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&sv->irqlock, flags);
}

static int mtk_camsv_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_camsv *sv = vb2_get_drv_priv(q);
	unsigned long flags;
	u32 fbc1;
	int ret;

	if (READ_ONCE(sv->dma_failed)) {
		ret = -EIO;
		goto err_return;
	}

	if (!sv->seninf) {
		ret = -ENOLINK;
		goto err_return;
	}

	ret = video_device_pipeline_start(&sv->vdev, &sv->pipe);
	if (ret)
		goto err_return;

	ret = pm_runtime_resume_and_get(sv->dev);
	if (ret)
		goto err_pipeline;

	ret = mtk_camsv_check_larb(sv);
	if (ret)
		goto err_pm;

	ret = mtk_camsv_config(sv);
	if (ret)
		goto err_pm;

	spin_lock_irqsave(&sv->irqlock, flags);
	fbc1 = readl(mtk_camsv_tag(sv->base, REG_CAMSVCENTRAL_FBC1_TAG1));
	sv->last_wcnt = FIELD_GET(CAMSVCENTRAL_FBC1_TAG1_WCNT_TAG1, fbc1);
	sv->last_drop = FIELD_GET(CAMSVCENTRAL_FBC1_TAG1_DROP_CNT_TAG1, fbc1);
	sv->sequence = 0;
	WRITE_ONCE(sv->dma_idle, false);
	sv->streaming = true;
	mtk_camsv_arm_next(sv);
	spin_unlock_irqrestore(&sv->irqlock, flags);

	/* clear stale status (read-clear), then take interrupts */
	readl(sv->base + REG_CAMSVCENTRAL_DONE_STATUS);
	readl(sv->base_inner + REG_CAMSVCENTRAL_ERR_STATUS);
	enable_irq(sv->irq_done);
	enable_irq(sv->irq_err);

	mtk_camsv_hw_enable(sv);

	ret = v4l2_subdev_enable_streams(sv->seninf, sv->seninf_pad, BIT(0));
	if (ret) {
		dev_err(sv->dev, "seninf stream on failed: %d\n", ret);
		goto err_hw;
	}

	return 0;

err_hw:
	disable_irq(sv->irq_err);
	disable_irq(sv->irq_done);
	spin_lock_irqsave(&sv->irqlock, flags);
	sv->streaming = false;
	spin_unlock_irqrestore(&sv->irqlock, flags);
	mtk_camsv_hw_disable(sv);
err_pm:
	pm_runtime_put(sv->dev);
err_pipeline:
	video_device_pipeline_stop(&sv->vdev);
err_return:
	mtk_camsv_return_buffers(sv, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_camsv_stop_streaming(struct vb2_queue *q)
{
	struct mtk_camsv *sv = vb2_get_drv_priv(q);
	unsigned long flags;

	v4l2_subdev_disable_streams(sv->seninf, sv->seninf_pad, BIT(0));

	spin_lock_irqsave(&sv->irqlock, flags);
	sv->streaming = false;
	spin_unlock_irqrestore(&sv->irqlock, flags);

	disable_irq(sv->irq_err);
	disable_irq(sv->irq_done);

	/*
	 * The DMA reset must be acknowledged before the buffers go back to
	 * userspace.  If it is not, the buffers are unmapped from the IOMMU
	 * when they are freed, so a late write faults instead of corrupting.
	 */
	if (mtk_camsv_hw_disable(sv))
		dev_err(sv->dev, "DMA did not stop cleanly\n");

	pm_runtime_put(sv->dev);
	video_device_pipeline_stop(&sv->vdev);
	mtk_camsv_return_buffers(sv, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mtk_camsv_vb2_ops = {
	.queue_setup = mtk_camsv_queue_setup,
	.buf_prepare = mtk_camsv_buf_prepare,
	.buf_queue = mtk_camsv_buf_queue,
	.start_streaming = mtk_camsv_start_streaming,
	.stop_streaming = mtk_camsv_stop_streaming,
};

/* ------------------------------------------------------------------------ */
/* V4L2 video node                                                          */
/* ------------------------------------------------------------------------ */

static const struct mtk_camsv_format *mtk_camsv_try_fmt(struct v4l2_pix_format *pix)
{
	const struct mtk_camsv_format *f = mtk_camsv_find_fourcc(pix->pixelformat);

	if (!f)
		f = &mtk_camsv_formats[0];
	pix->pixelformat = f->fourcc;
	pix->width = clamp_t(u32, ALIGN(pix->width, MTK_ISP7SP_WIDTH_ALIGN),
			     MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	pix->height = clamp_t(u32, pix->height, MTK_ISP7SP_MIN_HEIGHT, MTK_ISP7SP_MAX_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = mtk_camsv_stride(f, pix->width);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	return f;
}

static int mtk_camsv_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, CAMSV_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MediaTek ISP7sp CAMSV", sizeof(cap->card));
	return 0;
}

static int mtk_camsv_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(mtk_camsv_formats); i++) {
		if (f->mbus_code && mtk_camsv_formats[i].code != f->mbus_code)
			continue;
		if (n++ == f->index) {
			f->pixelformat = mtk_camsv_formats[i].fourcc;
			return 0;
		}
	}
	return -EINVAL;
}

static int mtk_camsv_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_camsv *sv = video_drvdata(file);

	f->fmt.pix = sv->fmt;
	return 0;
}

static int mtk_camsv_try_fmt_vid_cap(struct file *file, void *fh, struct v4l2_format *f)
{
	mtk_camsv_try_fmt(&f->fmt.pix);
	return 0;
}

static int mtk_camsv_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_camsv *sv = video_drvdata(file);

	if (vb2_is_busy(&sv->queue))
		return -EBUSY;
	sv->fmtinfo = mtk_camsv_try_fmt(&f->fmt.pix);
	sv->fmt = f->fmt.pix;
	return 0;
}

static int mtk_camsv_enum_framesizes(struct file *file, void *fh,
				     struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !mtk_camsv_find_fourcc(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_ISP7SP_MIN_WIDTH;
	fsize->stepwise.max_width = MTK_ISP7SP_MAX_WIDTH;
	fsize->stepwise.step_width = MTK_ISP7SP_WIDTH_ALIGN;
	fsize->stepwise.min_height = MTK_ISP7SP_MIN_HEIGHT;
	fsize->stepwise.max_height = MTK_ISP7SP_MAX_HEIGHT;
	fsize->stepwise.step_height = 1;
	return 0;
}

static const struct v4l2_ioctl_ops mtk_camsv_ioctl_ops = {
	.vidioc_querycap = mtk_camsv_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_camsv_enum_fmt,
	.vidioc_g_fmt_vid_cap = mtk_camsv_g_fmt,
	.vidioc_s_fmt_vid_cap = mtk_camsv_s_fmt,
	.vidioc_try_fmt_vid_cap = mtk_camsv_try_fmt_vid_cap,
	.vidioc_enum_framesizes = mtk_camsv_enum_framesizes,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations mtk_camsv_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

/* seninf source pad format == video node format */
static int mtk_camsv_link_validate(struct media_link *link)
{
	struct video_device *vdev = media_entity_to_video_device(link->sink->entity);
	struct mtk_camsv *sv = video_get_drvdata(vdev);
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(link->source->entity);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->source->index,
	};
	int ret;

	ret = v4l2_subdev_call_state_active(sd, pad, get_fmt, &fmt);
	if (ret)
		return ret;

	if (fmt.format.code != sv->fmtinfo->code ||
	    fmt.format.width != sv->fmt.width ||
	    fmt.format.height != sv->fmt.height) {
		dev_dbg(sv->dev, "format mismatch: source %#x %ux%u, video %#x %ux%u\n",
			fmt.format.code, fmt.format.width, fmt.format.height,
			sv->fmtinfo->code, sv->fmt.width, sv->fmt.height);
		return -EPIPE;
	}
	return 0;
}

static const struct media_entity_operations mtk_camsv_entity_ops = {
	.link_validate = mtk_camsv_link_validate,
};

/* ------------------------------------------------------------------------ */
/* async: the seninf                                                        */
/* ------------------------------------------------------------------------ */

static int mtk_camsv_notify_bound(struct v4l2_async_notifier *notifier,
				  struct v4l2_subdev *sd,
				  struct v4l2_async_connection *asc)
{
	struct mtk_camsv *sv = container_of(notifier, struct mtk_camsv, notifier);
	unsigned int i;
	int ret;

	for (i = 0; i < sd->entity.num_pads; i++)
		if (sd->entity.pads[i].flags & MEDIA_PAD_FL_SOURCE)
			break;
	if (i == sd->entity.num_pads) {
		dev_err(sv->dev, "%s has no source pad\n", sd->name);
		return -EINVAL;
	}

	ret = media_create_pad_link(&sd->entity, i, &sv->vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		return ret;

	sv->seninf = sd;
	sv->seninf_pad = i;
	return 0;
}

static void mtk_camsv_notify_unbind(struct v4l2_async_notifier *notifier,
				    struct v4l2_subdev *sd,
				    struct v4l2_async_connection *asc)
{
	struct mtk_camsv *sv = container_of(notifier, struct mtk_camsv, notifier);

	sv->seninf = NULL;
}

/*
 * The media device is registered at probe, so that a sensor that never
 * probes (the async notifier then never completes) does not hide the
 * others; the seninf registers the subdev nodes of every sensor it binds.
 */
static int mtk_camsv_notify_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_camsv *sv = container_of(notifier, struct mtk_camsv, notifier);

	return v4l2_device_register_subdev_nodes(&sv->v4l2_dev);
}

static const struct v4l2_async_notifier_operations mtk_camsv_notify_ops = {
	.bound = mtk_camsv_notify_bound,
	.unbind = mtk_camsv_notify_unbind,
	.complete = mtk_camsv_notify_complete,
};

/* ------------------------------------------------------------------------ */
/* platform device                                                          */
/* ------------------------------------------------------------------------ */

/*
 * The clocks are prepared only while the device is runtime active, so that
 * the PLLs behind the topckgen muxes can go off.  The DMA and CQ are reset
 * before the power goes away; if a reset was not acknowledged, the engine
 * may still be writing and the device stays powered.
 */
static int mtk_camsv_runtime_suspend(struct device *dev)
{
	struct mtk_camsv *sv = dev_get_drvdata(dev);

	if (READ_ONCE(sv->streaming) || READ_ONCE(sv->dma_failed))
		return -EBUSY;
	if (!READ_ONCE(sv->dma_idle) && mtk_camsv_hw_disable(sv))
		return -EBUSY;
	clk_bulk_disable_unprepare(sv->num_clks, sv->clks);
	return 0;
}

static int mtk_camsv_runtime_resume(struct device *dev)
{
	struct mtk_camsv *sv = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(sv->num_clks, sv->clks);
}

static void mtk_camsv_pm_disable(struct device *dev)
{
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		mtk_camsv_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
}

static int mtk_camsv_map_larb(struct mtk_camsv *sv)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_parse_phandle(sv->dev->of_node, "mediatek,larb", 0);
	if (!np) {
		dev_warn(sv->dev, "no mediatek,larb: larb MMU state not checked\n");
		return 0;
	}
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return ret;
	/* read-only status access; the larb node has no driver of its own */
	sv->larb = devm_ioremap(sv->dev, res.start, resource_size(&res));
	return sv->larb ? 0 : -ENOMEM;
}

static int mtk_camsv_init_video(struct mtk_camsv *sv)
{
	struct video_device *vdev = &sv->vdev;
	struct vb2_queue *q = &sv->queue;
	int ret;

	sv->fmt.pixelformat = mtk_camsv_formats[0].fourcc;
	sv->fmt.width = MTK_ISP7SP_DEF_WIDTH;
	sv->fmt.height = MTK_ISP7SP_DEF_HEIGHT;
	sv->fmtinfo = mtk_camsv_try_fmt(&sv->fmt);

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = sv;
	q->ops = &mtk_camsv_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_camsv_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_EOF;
	q->min_queued_buffers = 1;
	q->lock = &sv->lock;
	q->dev = sv->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	sv->vdev_pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	vdev->entity.ops = &mtk_camsv_entity_ops;
	vdev->entity.function = MEDIA_ENT_F_IO_V4L;
	ret = media_entity_pads_init(&vdev->entity, 1, &sv->vdev_pad);
	if (ret)
		return ret;

	strscpy(vdev->name, "mtk-camsv5", sizeof(vdev->name));
	vdev->fops = &mtk_camsv_fops;
	vdev->ioctl_ops = &mtk_camsv_ioctl_ops;
	vdev->v4l2_dev = &sv->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &sv->lock;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, sv);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		media_entity_cleanup(&vdev->entity);
	return ret;
}

static int mtk_camsv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	struct mtk_camsv *sv;
	int ret;

	sv = devm_kzalloc(dev, sizeof(*sv), GFP_KERNEL);
	if (!sv)
		return -ENOMEM;
	sv->dev = dev;
	platform_set_drvdata(pdev, sv);
	spin_lock_init(&sv->irqlock);
	INIT_LIST_HEAD(&sv->queued);

	sv->base = devm_platform_ioremap_resource_byname(pdev, "base");
	if (IS_ERR(sv->base))
		return PTR_ERR(sv->base);
	sv->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(sv->dma))
		return PTR_ERR(sv->dma);
	sv->scq = devm_platform_ioremap_resource_byname(pdev, "scq");
	if (IS_ERR(sv->scq))
		return PTR_ERR(sv->scq);
	sv->base_inner = devm_platform_ioremap_resource_byname(pdev, "inner");
	if (IS_ERR(sv->base_inner))
		return PTR_ERR(sv->base_inner);

	ret = mtk_camsv_map_larb(sv);
	if (ret)
		return ret;

	sv->irq_done = platform_get_irq_byname(pdev, "done");
	if (sv->irq_done < 0)
		return sv->irq_done;
	sv->irq_err = platform_get_irq_byname(pdev, "err");
	if (sv->irq_err < 0)
		return sv->irq_err;
	ret = devm_request_irq(dev, sv->irq_done, mtk_camsv_irq_done, IRQF_NO_AUTOEN,
			       dev_name(dev), sv);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, sv->irq_err, mtk_camsv_irq_err, IRQF_NO_AUTOEN,
			       dev_name(dev), sv);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;

	sv->num_clks = devm_clk_bulk_get_all(dev, &sv->clks);
	if (sv->num_clks < 0)
		return dev_err_probe(dev, sv->num_clks, "failed to get clocks\n");

	ret = devm_mutex_init(dev, &sv->lock);
	if (ret)
		return ret;

	sv->mdev.dev = dev;
	strscpy(sv->mdev.model, "MediaTek ISP7sp camsv", sizeof(sv->mdev.model));
	/* MEDIA_IOC_DEVICE_INFO driver: what libcamera's simple pipeline matches */
	strscpy(sv->mdev.driver_name, "mtk-seninf", sizeof(sv->mdev.driver_name));
	media_device_init(&sv->mdev);
	sv->v4l2_dev.mdev = &sv->mdev;
	ret = v4l2_device_register(dev, &sv->v4l2_dev);
	if (ret)
		goto err_mdev;

	ret = mtk_camsv_init_video(sv);
	if (ret)
		goto err_v4l2;

	ret = media_device_register(&sv->mdev);
	if (ret)
		goto err_video;

	v4l2_async_nf_init(&sv->notifier, &sv->v4l2_dev);
	sv->notifier.ops = &mtk_camsv_notify_ops;
	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0, 0);
	if (!ep) {
		ret = dev_err_probe(dev, -ENODEV, "no endpoint to the seninf\n");
		goto err_nf;
	}
	asc = v4l2_async_nf_add_fwnode_remote(&sv->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	if (IS_ERR(asc)) {
		ret = PTR_ERR(asc);
		goto err_nf;
	}

	pm_runtime_enable(dev);

	ret = v4l2_async_nf_register(&sv->notifier);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	mtk_camsv_pm_disable(dev);
err_nf:
	v4l2_async_nf_cleanup(&sv->notifier);
	media_device_unregister(&sv->mdev);
err_video:
	video_unregister_device(&sv->vdev);
	media_entity_cleanup(&sv->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&sv->v4l2_dev);
err_mdev:
	media_device_cleanup(&sv->mdev);
	return ret;
}

static void mtk_camsv_remove(struct platform_device *pdev)
{
	struct mtk_camsv *sv = platform_get_drvdata(pdev);

	media_device_unregister(&sv->mdev);
	v4l2_async_nf_unregister(&sv->notifier);
	v4l2_async_nf_cleanup(&sv->notifier);
	video_unregister_device(&sv->vdev);
	media_entity_cleanup(&sv->vdev.entity);
	v4l2_device_unregister(&sv->v4l2_dev);
	media_device_cleanup(&sv->mdev);
	mtk_camsv_pm_disable(&pdev->dev);
}

/* system sleep forces the runtime suspended state; a running stream refuses */
static int mtk_camsv_suspend_late(struct device *dev)
{
	struct mtk_camsv *sv = dev_get_drvdata(dev);

	scoped_guard(mutex, &sv->lock) {
		if (READ_ONCE(sv->streaming) || vb2_is_streaming(&sv->queue) ||
		    READ_ONCE(sv->dma_failed))
			return -EBUSY;
	}

	return pm_runtime_force_suspend(dev);
}

static const struct dev_pm_ops mtk_camsv_pm_ops = {
	RUNTIME_PM_OPS(mtk_camsv_runtime_suspend, mtk_camsv_runtime_resume, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(mtk_camsv_suspend_late, pm_runtime_force_resume)
};

static const struct of_device_id mtk_camsv_of_match[] = {
	{ .compatible = "mediatek,mt6878-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_camsv_of_match);

static struct platform_driver mtk_camsv_driver = {
	.probe = mtk_camsv_probe,
	.remove = mtk_camsv_remove,
	.driver = {
		.name = CAMSV_DRV_NAME,
		.of_match_table = mtk_camsv_of_match,
		.pm = pm_ptr(&mtk_camsv_pm_ops),
	},
};
module_platform_driver(mtk_camsv_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek ISP 7sp CAMSV raw capture driver");
MODULE_LICENSE("GPL");
