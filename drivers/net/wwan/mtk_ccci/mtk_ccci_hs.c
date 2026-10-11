// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem: boot and exception handshakes
 *
 * Handshake 1 (HS1): once running, the modem lists the features it
 * supports in the CCIF SRAM. The AP answers with the features it supports
 * and the runtime data of each of them (shared memory locations, time,
 * board and network configuration) in shared memory.
 *
 * Handshake 2 (HS2): the modem reports on the control channel that it is
 * ready, after it loaded its configuration through the file system and
 * RPC services.
 *
 * On an exception, the modem stops its queues, moves to the exception
 * rings and reports its exception record; the AP acknowledges each step.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/random.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <clocksource/arm_arch_timer.h>

#include "mtk_ccci.h"
#include "mtk_ccci_dpmaif.h"
#include "mtk_ccci_regs.h"

/* Control channel messages */
#define MD_INIT_START_BOOT	0x0
#define MD_EX			0x4
#define CCCI_DRV_VER_ERROR	0x5
#define MD_EX_REC_OK		0x6
#define MD_EX_PASS		0x8
#define MD_INIT_CHK_ID		0x5555ffff
#define MD_EX_CHK_ID		0x45584350

#define FEATURE_COUNT			64
#define MD_FEATURE_QUERY_PATTERN	0x49434343
#define AP_FEATURE_QUERY_PATTERN	0x43434349

#define EE_SMEM_SIZE		SZ_64K

#define BOOT_ATTR_PHONE		BIT(1)
/* C2K in the RAT mask of the board, and in the C2K feature */
#define RAT_C2K			BIT(2)

#define HIRES_TIME_VER		1
#define MULTI_MD_MPU_SUPPORT	2
#define INTERNAL_MODEM		1

#define EE_STEP_TIMEOUT_MS	5000
#define EE_FLUSH_MS		2000
#define EE_RECORD_TIMEOUT_MS	10000

enum {
	F_NOT_EXIST = 0,
	F_NOT_SUPPORT = 1,
	F_MUST = 2,
	F_OPTIONAL = 3,
	F_BACKWARD = 4,
};

#define F_MASK(f)	((f) & 0xf)
#define F_VER(f)	((f) >> 4)
#define F_MK(m, v)	(((m) & 0xf) | ((v) << 4))

/* Runtime features */
enum {
	BOOT_INFO = 0,
	EXCEPTION_SHARE_MEMORY = 1,
	CCIF_SHARE_MEMORY = 2,
	SMART_LOGGING_SHARE_MEMORY = 3,
	MD1MD3_SHARE_MEMORY = 4,
	MISC_INFO_HIF_DMA_REMAP = 5,
	MISC_INFO_RTC_32K_LESS = 6,
	MISC_INFO_RANDOM_SEED_NUM = 7,
	MISC_INFO_GPS_COCLOCK = 8,
	MISC_INFO_SBP_ID = 9,
	MISC_INFO_CCCI = 10,
	MISC_INFO_CLIB_TIME = 11,
	MISC_INFO_C2K = 12,
	MD_IMAGE_START_MEMORY = 13,
	CCISM_SHARE_MEMORY = 14,
	CCB_SHARE_MEMORY = 15,
	DHL_RAW_SHARE_MEMORY = 16,
	DT_NETD_SHARE_MEMORY = 17,
	DT_USB_SHARE_MEMORY = 18,
	EE_AFTER_EPOF = 19,
	AP_CCMNI_MTU = 20,
	MISC_INFO_CUSTOMER_VAL = 21,
	CCCI_FAST_HEADER = 22,
	MISC_INFO_C2K_MEID = 24,
	LWA_SHARE_MEMORY = 25,
	AUDIO_RAW_SHARE_MEMORY = 26,
	MULTI_MD_MPU = 27,
	CCISM_SHARE_MEMORY_EXP = 28,
	MD_PHY_CAPTURE = 29,
	MD_CONSYS_SHARE_MEMORY = 30,
	MD_USIP_SHARE_MEMORY = 31,
	MD_MTEE_SHARE_MEMORY_ENABLE = 32,
	MD_POS_SHARE_MEMORY = 33,
	UDC_RAW_SHARE_MEMORY = 34,
	MD_WIFI_PROXY_SHARE_MEMORY = 35,
	NVRAM_CACHE_SHARE_MEMORY = 36,
	SECURITY_SHARE_MEMORY = 37,
	MD_MEM_AP_VIEW_INF = 38,
	AMMS_DRDI_COPY = 45,
};

/* HS1 from the modem */
struct md_query_ap_feature {
	__le32 head_pattern;
	u8 feature_set[FEATURE_COUNT];
	__le32 tail_pattern;
	u8 reserved[152];
} __packed;

/* HS1 answer, single MPU region */
struct ap_query_md_feature {
	__le32 head_pattern;
	u8 feature_set[FEATURE_COUNT];
	__le32 share_memory_support;
	__le32 ap_runtime_data_addr;
	__le32 ap_runtime_data_size;
	__le32 md_runtime_data_addr;
	__le32 md_runtime_data_size;
	__le32 md_mpu_start;
	__le32 md_mpu_size;
	__le32 tail_pattern;
	u8 reserved[120];
} __packed;

/* HS1 answer, separate non-cacheable and cacheable MPU regions */
struct ap_query_md_feature_v2_1 {
	__le32 head_pattern;
	u8 feature_set[FEATURE_COUNT];
	__le32 share_memory_support;
	__le32 ap_runtime_data_addr;
	__le32 ap_runtime_data_size;
	__le32 md_runtime_data_addr;
	__le32 md_runtime_data_size;
	__le32 nc_mpu_start;
	__le32 nc_mpu_size;
	__le32 c_mpu_start;
	__le32 c_mpu_size;
	__le32 reserved[12];
	__le32 tail_pattern;
} __packed;

/* Layout of the CCIF SRAM during HS1 */
#define SRAM_DL_HEADER		0
#define SRAM_MD_RT_DATA		(SRAM_DL_HEADER + CCCI_HEADER_LEN)
#define SRAM_UP_HEADER		(SRAM_MD_RT_DATA + sizeof(struct md_query_ap_feature))
#define SRAM_AP_RT_DATA		(SRAM_UP_HEADER + CCCI_HEADER_LEN)

/* One runtime data item */
struct rt_feature {
	u8 feature_id;
	u8 support_info;
	u8 reserved[2];
	__le32 data_len;
} __packed;

struct rt_writer {
	void __iomem *base;
	u32 off;
	bool overflow;
};

static void ccci_rt_append(struct rt_writer *w, u8 id, u8 info,
			   const void *data, u32 len)
{
	struct rt_feature f = {
		.feature_id = id,
		.support_info = info,
		.data_len = cpu_to_le32(len),
	};

	if (w->off + sizeof(f) + len > RUNTIME_AP_SIZE) {
		w->overflow = true;
		return;
	}

	memcpy_toio(w->base + w->off, &f, sizeof(f));
	w->off += sizeof(f);
	if (len) {
		memcpy_toio(w->base + w->off, data, len);
		w->off += len;
	}
}

static void ccci_rt_region(struct mtk_ccci *ccci, unsigned int id, __le32 *v)
{
	const struct ccci_smem_region *r = &ccci->layout.rgn[id];

	v[0] = cpu_to_le32(r->valid ? r->md_addr : 0);
	v[1] = cpu_to_le32(r->valid ? r->size : 0);
}

/* Features of the AP; the ones not listed do not exist */
static const u8 ccci_ap_feature_tbl[FEATURE_COUNT] = {
	[BOOT_INFO] = F_MUST,
	[EXCEPTION_SHARE_MEMORY] = F_MUST,
	[CCIF_SHARE_MEMORY] = F_MUST,
	[SMART_LOGGING_SHARE_MEMORY] = F_NOT_SUPPORT,
	[MD1MD3_SHARE_MEMORY] = F_NOT_SUPPORT,
	[MISC_INFO_HIF_DMA_REMAP] = F_MUST,
	[MISC_INFO_RTC_32K_LESS] = F_MUST,
	[MISC_INFO_RANDOM_SEED_NUM] = F_MUST,
	[MISC_INFO_GPS_COCLOCK] = F_MUST,
	[MISC_INFO_SBP_ID] = F_MUST,
	[MISC_INFO_CCCI] = F_MUST,
	[MISC_INFO_CLIB_TIME] = F_MUST,
	[MISC_INFO_C2K] = F_MUST,
	[MD_IMAGE_START_MEMORY] = F_OPTIONAL,
	/* No SCP CCCI IPI/CCISM initialization protocol is implemented yet. */
	[CCISM_SHARE_MEMORY] = F_NOT_SUPPORT,
	[CCB_SHARE_MEMORY] = F_MUST,
	[DHL_RAW_SHARE_MEMORY] = F_MUST,
	[DT_NETD_SHARE_MEMORY] = F_MUST,
	[DT_USB_SHARE_MEMORY] = F_MUST,
	[EE_AFTER_EPOF] = F_MUST,
	[AP_CCMNI_MTU] = F_MUST,
	[MISC_INFO_CUSTOMER_VAL] = F_NOT_SUPPORT,
	[MISC_INFO_C2K_MEID] = F_NOT_SUPPORT,
	[LWA_SHARE_MEMORY] = F_MUST,
	[AUDIO_RAW_SHARE_MEMORY] = F_MUST,
	[MULTI_MD_MPU] = F_MUST,
	[CCISM_SHARE_MEMORY_EXP] = F_MUST,
	[MD_PHY_CAPTURE] = F_MUST,
	[MD_CONSYS_SHARE_MEMORY] = F_MUST,
	[MD_USIP_SHARE_MEMORY] = F_OPTIONAL,
	[MD_MTEE_SHARE_MEMORY_ENABLE] = F_OPTIONAL,
	[MD_POS_SHARE_MEMORY] = F_MUST,
	[UDC_RAW_SHARE_MEMORY] = F_MUST,
	[MD_WIFI_PROXY_SHARE_MEMORY] = F_OPTIONAL,
	[NVRAM_CACHE_SHARE_MEMORY] = F_MUST,
	[SECURITY_SHARE_MEMORY] = F_NOT_SUPPORT,
	[MD_MEM_AP_VIEW_INF] = F_OPTIONAL,
	[AMMS_DRDI_COPY] = F_MUST,
};

static void ccci_ap_features(struct mtk_ccci *ccci, u8 *ap, const u8 *md)
{
	const struct ccci_layout *l = &ccci->layout;
	const struct ccci_smem_region *udc_data = &l->rgn[SMEM_USER_RAW_UDC_DATA];
	const struct ccci_smem_region *udc_desc = &l->rgn[SMEM_USER_RAW_UDC_DESCTAB];

	memcpy(ap, ccci_ap_feature_tbl, FEATURE_COUNT);

	if (!l->phy_cap_size && !l->sib_size)
		ap[MD_PHY_CAPTURE] = F_NOT_SUPPORT;
	if (!udc_data->valid || !udc_data->size ||
	    !udc_desc->valid || !udc_desc->size)
		ap[UDC_RAW_SHARE_MEMORY] = F_NOT_SUPPORT;
	if (l->amms_pos_size <= 0)
		ap[MD_POS_SHARE_MEMORY] = F_NOT_SUPPORT;
	if (F_VER(md[MISC_INFO_CLIB_TIME]) == HIRES_TIME_VER)
		ap[MISC_INFO_CLIB_TIME] = F_MK(F_MUST, HIRES_TIME_VER);
}

static void ccci_rt_feature(struct mtk_ccci *ccci, struct rt_writer *w,
			    unsigned int id, u8 info)
{
	const struct ccci_layout *l = &ccci->layout;
	const struct ccci_smem_region *rgn = l->rgn;
	__le32 v[12] = {};
	u32 len = 0;

	switch (id) {
	case BOOT_INFO:
		/* boot channel, start ID, attributes, ready ID */
		v[0] = cpu_to_le32(CCCI_CONTROL_RX);
		v[2] = cpu_to_le32(BOOT_ATTR_PHONE);
		len = 16;
		break;
	case EXCEPTION_SHARE_MEMORY:
		v[0] = cpu_to_le32(rgn[SMEM_USER_RAW_MDCCCI_DBG].md_addr);
		v[1] = cpu_to_le32(EE_SMEM_SIZE);
		len = 8;
		break;
	case CCIF_SHARE_MEMORY:
		v[0] = cpu_to_le32(rgn[SMEM_USER_CCISM_MCU].md_addr);
		v[1] = cpu_to_le32(ccci->ccism_used);
		len = 8;
		break;
	case CCISM_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_CCISM_SCP, v);
		len = 8;
		break;
	case CCB_SHARE_MEMORY:
		if (rgn[SMEM_USER_RAW_CCB_CTRL].valid) {
			v[0] = cpu_to_le32(rgn[SMEM_USER_RAW_CCB_CTRL].md_addr);
			v[1] = cpu_to_le32(rgn[SMEM_USER_RAW_CCB_CTRL].size);
		}
		if (rgn[SMEM_USER_CCB_DHL].valid) {
			v[2] = cpu_to_le32(rgn[SMEM_USER_CCB_DHL].md_addr);
			v[3] = cpu_to_le32(rgn[SMEM_USER_CCB_DHL].size +
					   rgn[SMEM_USER_CCB_MD_MONITOR].size +
					   rgn[SMEM_USER_CCB_META].size);
		}
		len = 16;
		break;
	case DHL_RAW_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_DHL, v);
		len = 8;
		break;
	case LWA_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_LWA, v);
		len = 8;
		break;
	case MULTI_MD_MPU:
		ccci->multi_mpu = true;
		break;
	case DT_NETD_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_NETD, v);
		len = 8;
		break;
	case DT_USB_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_USB, v);
		len = 8;
		break;
	case SMART_LOGGING_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_SMART_LOGGING, v);
		len = 8;
		break;
	case MD1MD3_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_MD2MD, v);
		len = 8;
		break;
	case MISC_INFO_HIF_DMA_REMAP:
	case MISC_INFO_RTC_32K_LESS:
	case MISC_INFO_GPS_COCLOCK:
	case EE_AFTER_EPOF:
		len = 16;
		break;
	case MISC_INFO_RANDOM_SEED_NUM:
		v[0] = cpu_to_le32(get_random_u32());
		len = 16;
		break;
	case MISC_INFO_SBP_ID:
		v[0] = cpu_to_le32(ccci->board->sbp_id);
		v[1] = cpu_to_le32(ccci->board->rat_mask);
		len = 16;
		break;
	case MISC_INFO_CCCI:
		/* sequence check, modem status polling */
		v[0] = cpu_to_le32(BIT(0) | BIT(1));
		len = 16;
		break;
	case MISC_INFO_CLIB_TIME: {
		struct timespec64 t;

		ktime_get_real_ts64(&t);
		v[0] = cpu_to_le32(lower_32_bits(t.tv_sec));
		v[1] = cpu_to_le32(upper_32_bits(t.tv_sec));
		v[3] = cpu_to_le32(sys_tz.tz_dsttime);
		len = 16;
		if (F_VER(info) == HIRES_TIME_VER) {
			u64 us = t.tv_nsec / NSEC_PER_USEC;
			u64 cnt = arch_timer_read_counter();

			v[4] = cpu_to_le32(lower_32_bits(us));
			v[5] = cpu_to_le32(upper_32_bits(us));
			v[6] = cpu_to_le32(lower_32_bits(cnt));
			v[7] = cpu_to_le32(upper_32_bits(cnt));
			len = 32;
		}
		break;
	}
	case MISC_INFO_C2K:
		v[0] = cpu_to_le32(ccci->board->rat_mask & RAT_C2K);
		len = 16;
		break;
	case MD_IMAGE_START_MEMORY:
		v[1] = cpu_to_le32(l->md_img_size);
		len = 8;
		break;
	case AP_CCMNI_MTU:
		v[0] = cpu_to_le32(CCCI_MTU);
		len = 4;
		break;
	case CCCI_FAST_HEADER:
		v[0] = cpu_to_le32(1);
		len = 4;
		break;
	case AUDIO_RAW_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_AUDIO, v);
		len = 8;
		break;
	case CCISM_SHARE_MEMORY_EXP:
		ccci_rt_region(ccci, SMEM_USER_CCISM_MCU_EXP, v);
		len = 8;
		break;
	case MD_PHY_CAPTURE:
		v[1] = cpu_to_le32(l->sib_size);
		len = 8;
		break;
	case UDC_RAW_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_UDC_DATA, &v[0]);
		ccci_rt_region(ccci, SMEM_USER_RAW_UDC_DESCTAB, &v[2]);
		len = 16;
		break;
	case MD_CONSYS_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_MD_CONSYS, v);
		len = 8;
		break;
	case MD_USIP_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_USIP, v);
		len = 8;
		break;
	case MD_MTEE_SHARE_MEMORY_ENABLE:
		v[0] = cpu_to_le32(l->mtee);
		len = 4;
		break;
	case MD_POS_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_RAW_AMMS_POS, v);
		len = 8;
		break;
	case MD_WIFI_PROXY_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_MD_WIFI_PROXY, v);
		len = 8;
		break;
	case NVRAM_CACHE_SHARE_MEMORY:
		ccci_rt_region(ccci, SMEM_USER_MD_NVRAM_CACHE, v);
		len = 8;
		break;
	case MD_MEM_AP_VIEW_INF:
		/* modem address, size and AP address of ROM/RAM, nc and c */
		v[1] = cpu_to_le32(l->md_size);
		v[2] = cpu_to_le32(lower_32_bits(l->md_base));
		v[3] = cpu_to_le32(upper_32_bits(l->md_base));
		v[4] = cpu_to_le32(MD_SMEM_BASE);
		v[5] = cpu_to_le32(l->nc_size);
		v[6] = cpu_to_le32(lower_32_bits(l->nc_base));
		v[7] = cpu_to_le32(upper_32_bits(l->nc_base));
		v[8] = cpu_to_le32(MD_SMEM_BASE + l->cache_offset);
		v[9] = cpu_to_le32(l->c_size);
		v[10] = cpu_to_le32(lower_32_bits(l->c_base));
		v[11] = cpu_to_le32(upper_32_bits(l->c_base));
		len = 48;
		break;
	case AMMS_DRDI_COPY:
		ccci_rt_region(ccci, SMEM_USER_MD_DRDI, v);
		len = 8;
		break;
	default:
		/* Supported without runtime data */
		return;
	}

	ccci_rt_append(w, id, info, v, len);
}

static int ccci_rt_prepare(struct mtk_ccci *ccci,
			   const struct md_query_ap_feature *mdf)
{
	struct rt_writer w = { .base = ccci->rt_data };
	u8 ap[FEATURE_COUNT];
	unsigned int i;

	ccci_ap_features(ccci, ap, mdf->feature_set);
	ccci->multi_mpu = false;

	for (i = 0; i < FEATURE_COUNT; i++) {
		u8 m = mdf->feature_set[i], a = ap[i], info = 0;

		if (F_MASK(m) == F_MUST && F_MASK(a) < F_MUST) {
			dev_err(ccci->dev, "modem requires feature %u\n", i);
			return -EPROTO;
		}

		if (F_MASK(m) == F_NOT_EXIST || F_MASK(m) == F_MUST)
			info = m;
		else if (F_MASK(m) == F_OPTIONAL)
			info = F_VER(m) == F_VER(a) && F_MASK(a) >= F_MUST ?
			       F_MK(F_MUST, F_VER(a)) : F_MK(F_NOT_SUPPORT, F_VER(a));
		else if (F_MASK(m) == F_BACKWARD)
			info = F_VER(m) >= F_VER(a) && F_MASK(a) >= F_MUST ?
			       F_MK(F_MUST, F_VER(a)) : F_MK(F_NOT_SUPPORT, F_VER(a));

		if (F_MASK(info) == F_MUST)
			ccci_rt_feature(ccci, &w, i, info);
		else
			ccci_rt_append(&w, i, info, NULL, 0);
	}

	return w.overflow ? -ENOSPC : 0;
}

/* The CCIF SRAM only takes 32-bit stores: verify them before the doorbell */
static int ccci_sram_write(void __iomem *dst, const void *src, u32 len)
{
	u32 off;

	for (off = 0; off < len; off += 4)
		writel(get_unaligned_le32(src + off), dst + off);
	wmb();	/* stores done before the readback */

	for (off = 0; off < len; off += 4)
		if (readl(dst + off) != get_unaligned_le32(src + off))
			return -EIO;

	return 0;
}

static int ccci_rt_send(struct mtk_ccci *ccci)
{
	void __iomem *sram = ccci->ccif_ap + APCCIF_CHDATA;
	const struct ccci_layout *l = &ccci->layout;
	u32 rt = l->rgn[SMEM_USER_RAW_RUNTIME_DATA].md_addr;
	struct ccci_header h = {
		.channel = cpu_to_le16(CCCI_CONTROL_TX),
		.reserved = cpu_to_le32(MD_INIT_CHK_ID),
	};
	int ret;

	if (ccci->multi_mpu) {
		struct ap_query_md_feature_v2_1 f = {
			.head_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN),
			.share_memory_support = cpu_to_le32(MULTI_MD_MPU_SUPPORT),
			.ap_runtime_data_addr = cpu_to_le32(rt),
			.ap_runtime_data_size = cpu_to_le32(RUNTIME_AP_SIZE),
			.md_runtime_data_addr = cpu_to_le32(rt + RUNTIME_AP_SIZE),
			.md_runtime_data_size = cpu_to_le32(RUNTIME_MD_SIZE),
			.nc_mpu_start = cpu_to_le32(l->nc_md),
			.nc_mpu_size = cpu_to_le32(l->nc_total),
			.c_mpu_start = cpu_to_le32(l->c_md),
			.c_mpu_size = cpu_to_le32(l->c_total),
			.feature_set[1] = F_MK(0, 1),
			.tail_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN),
		};

		h.data[1] = cpu_to_le32(sizeof(f) + CCCI_HEADER_LEN);
		ret = ccci_sram_write(sram + SRAM_AP_RT_DATA, &f, sizeof(f));
	} else {
		struct ap_query_md_feature f = {
			.head_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN),
			.share_memory_support = cpu_to_le32(INTERNAL_MODEM),
			.ap_runtime_data_addr = cpu_to_le32(rt),
			.ap_runtime_data_size = cpu_to_le32(RUNTIME_AP_SIZE),
			.md_runtime_data_addr = cpu_to_le32(rt + RUNTIME_AP_SIZE),
			.md_runtime_data_size = cpu_to_le32(RUNTIME_MD_SIZE),
			.md_mpu_start = cpu_to_le32(l->nc_md),
			.md_mpu_size = cpu_to_le32(l->nc_total),
			.feature_set[1] = F_MK(0, 1),
			.tail_pattern = cpu_to_le32(AP_FEATURE_QUERY_PATTERN),
		};

		h.data[1] = cpu_to_le32(sizeof(f) + CCCI_HEADER_LEN);
		ret = ccci_sram_write(sram + SRAM_AP_RT_DATA, &f, sizeof(f));
	}
	if (!ret)
		ret = ccci_sram_write(sram + SRAM_UP_HEADER, &h, sizeof(h));
	if (ret)
		return ret;

	if (readl(ccci->ccif_ap + APCCIF_BUSY) & BIT(H2D_SRAM))
		return -EBUSY;

	writel(BIT(H2D_SRAM), ccci->ccif_ap + APCCIF_BUSY);
	writel(H2D_SRAM, ccci->ccif_ap + APCCIF_TCHNUM);

	return 0;
}

void ccci_hs1_rx(struct mtk_ccci *ccci)
{
	void __iomem *sram = ccci->ccif_ap + APCCIF_CHDATA;
	struct md_query_ap_feature mdf;
	struct ccci_header h;
	int ret;

	if (ccci->hs1)
		return;

	memcpy_fromio(&h, sram + SRAM_DL_HEADER, sizeof(h));
	memcpy_fromio(&mdf, sram + SRAM_MD_RT_DATA, sizeof(mdf));
	if (le16_to_cpu(h.channel) != CCCI_CONTROL_RX ||
	    le32_to_cpu(h.data[1]) != MD_INIT_START_BOOT ||
	    le32_to_cpu(h.reserved) != MD_INIT_CHK_ID)
		return;

	if (le32_to_cpu(mdf.head_pattern) != MD_FEATURE_QUERY_PATTERN ||
	    le32_to_cpu(mdf.tail_pattern) != MD_FEATURE_QUERY_PATTERN)
		ret = -EPROTO;
	else
		ret = ccci_rt_prepare(ccci, &mdf);
	if (!ret)
		ret = ccci_rt_send(ccci);

	ccci->rt_error = ret;
	WRITE_ONCE(ccci->rt_sent, !ret);
	/* The boot reads the result once it sees HS1 */
	smp_store_release(&ccci->hs1, true);
	wake_up_all(&ccci->wait);
}

static int ccci_control_send(struct mtk_ccci *ccci, unsigned int q, u32 msg,
			     u32 arg)
{
	struct ccci_header h = {
		.data = { cpu_to_le32(CCCI_MAGIC), cpu_to_le32(msg) },
		.channel = cpu_to_le16(CCCI_CONTROL_TX),
		.reserved = cpu_to_le32(arg),
	};

	return ccci_ring_tx(ccci, q, &h, NULL, 0);
}

/* Control channel message, called with ring_lock held */
void ccci_control_rx(struct mtk_ccci *ccci, unsigned int q,
		     const struct ccci_header *h, const u8 *body, u32 len)
{
	u32 arg = le32_to_cpu(h->reserved);

	switch (le32_to_cpu(h->data[1])) {
	case MD_INIT_START_BOOT:
		if (arg == MD_INIT_CHK_ID || ccci->hs2)
			break;
		ccci->hs2 = true;
		dev_info(ccci->dev, "modem ready\n");
		ccci_dpmaif_ready(ccci->dpmaif, true);
		if (ccci_at_port_create(ccci))
			dev_err(ccci->dev, "failed to create the AT port\n");
		wake_up_all(&ccci->wait);
		break;
	case MD_EX:
		ccci_exception(ccci);
		if (arg == MD_EX_CHK_ID)
			ccci_control_send(ccci, q, MD_EX, MD_EX_CHK_ID);
		break;
	case MD_EX_REC_OK:
		ccci_exception(ccci);
		ccci->rec_ok = true;
		wake_up_all(&ccci->wait);
		break;
	case MD_EX_PASS:
		ccci->ex_pass = true;
		wake_up_all(&ccci->wait);
		break;
	case CCCI_DRV_VER_ERROR:
		dev_err(ccci->dev, "modem rejects the driver version\n");
		ccci_fail(ccci);
		break;
	}
}

/* The modem stopped: no more transfers until the session ends */
void ccci_exception(struct mtk_ccci *ccci)
{
	WRITE_ONCE(ccci->ee, true);
	ccci_dpmaif_ready(ccci->dpmaif, false);
	wake_up_all(&ccci->wait);
}

static bool ccci_wait_channel(struct mtk_ccci *ccci, unsigned int ch,
			      unsigned int ms)
{
	return wait_event_timeout(ccci->wait,
				  (READ_ONCE(ccci->seen) & BIT(ch)) ||
				  READ_ONCE(ccci->stopping),
				  msecs_to_jiffies(ms)) &&
	       !READ_ONCE(ccci->stopping);
}

/* Exception handshake, then end of the session */
void ccci_ee_work(struct work_struct *work)
{
	struct mtk_ccci *ccci = container_of(work, struct mtk_ccci, ee_work);

	ccci_ccif_send(ccci, H2D_EXCEPTION_ACK);
	ccci_wait_channel(ccci, D2H_EXCEPTION_INIT_DONE, EE_STEP_TIMEOUT_MS);

	if (ccci_wait_channel(ccci, D2H_EXCEPTION_CLEARQ_DONE,
			      EE_STEP_TIMEOUT_MS)) {
		/* Leave the modem time to flush its logs */
		wait_event_timeout(ccci->wait, READ_ONCE(ccci->stopping),
				   msecs_to_jiffies(EE_FLUSH_MS));

		mutex_lock(&ccci->ring_lock);
		ccci_rings_exception(ccci);
		mutex_unlock(&ccci->ring_lock);

		ccci_ccif_send(ccci, H2D_EXCEPTION_CLEARQ_ACK);
		ccci_wait_channel(ccci, D2H_EXCEPTION_ALLQ_RESET,
				  EE_STEP_TIMEOUT_MS);
	}

	wait_event_timeout(ccci->wait, ccci->rec_ok || READ_ONCE(ccci->stopping),
			   msecs_to_jiffies(EE_RECORD_TIMEOUT_MS));
	wait_event_timeout(ccci->wait, ccci->ex_pass || READ_ONCE(ccci->stopping),
			   msecs_to_jiffies(EE_RECORD_TIMEOUT_MS));

	ccci_fail(ccci);
}
