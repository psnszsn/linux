/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek ISP 7sp (MT6878) raw capture path: shared definitions of the
 * SENINF (CSI-2 receiver) and CAMSV (raw DMA) drivers.
 *
 * Path: CSI RX port -> SENINF_(2N+1) -> seninf mux 4 (SENINF_MUX5) ->
 * cam-mux 0x20 -> CAMSV5 tag 2 -> SMI larb29 -> IOMMU -> memory.
 * The mux / cam-mux / tag numbers are the "camsv normal" ranges of the stock
 * MT6878 seninf-core device tree node (mux-camsv-normal-range = <4 4>,
 * muxvr-camsv-normal-range and cammux-camsv-normal-range = <0x20 0x20>) and
 * the tag the vendor driver uses for a single normal stream (SVTAG_2).
 */
#ifndef __MTK_ISP7SP_H__
#define __MTK_ISP7SP_H__

#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/media-bus-format.h>

#define MTK_ISP7SP_SV_TAG		2	/* camsv tag of the normal stream */
#define MTK_ISP7SP_PIXEL_MODE		3	/* log2(pixels per clock): 8 */

#define MTK_ISP7SP_MIN_WIDTH		64
#define MTK_ISP7SP_MAX_WIDTH		8192
#define MTK_ISP7SP_MIN_HEIGHT		16
#define MTK_ISP7SP_MAX_HEIGHT		8192
#define MTK_ISP7SP_WIDTH_ALIGN		8	/* one 8-pixel-mode beat */

#define MTK_ISP7SP_DEF_WIDTH		3264
#define MTK_ISP7SP_DEF_HEIGHT		2448
#define MTK_ISP7SP_DEF_CODE		MEDIA_BUS_FMT_SBGGR10_1X10

/* read-modify-write of one register field, @mask a constant GENMASK/BIT */
static inline void mtk_isp7sp_rmw(void __iomem *addr, u32 mask, u32 val)
{
	u32 v = readl(addr);

	v &= ~mask;
	v |= (val << __ffs(mask)) & mask;
	writel(v, addr);
}

static inline u32 mtk_isp7sp_field(void __iomem *addr, u32 mask)
{
	return (readl(addr) & mask) >> __ffs(mask);
}

#endif /* __MTK_ISP7SP_H__ */
