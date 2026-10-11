// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem: boot loader handoff and shared memory
 *
 * The boot loader (LK) loads and authenticates the modem image, reserves
 * the memory the AP shares with the modem and describes all of it in a
 * list of tags. It leaves the location of the tags in the
 * "ccci,modem_info_v2" property of the /mddriver node. The reserved-memory
 * node is rewritten by LK at each boot, so its regions are found by their
 * compatible.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/ctype.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mtk_ccci.h"

#define LK_TAGS_MAX_SIZE	SZ_64K
#define LK_TAG_NAME_LEN		64
#define LK_TAG_HEADER_LEN	(LK_TAG_NAME_LEN + 12)
#define LK_TAGS_MAX		128

#define SMEM_ATTR_PADDING	BIT(2)
#define SMEM_ATTR_NO_MAP	BIT(3)

/* The CCB section is split into logging buffers and raw DHL/MDM memory */
#define CCB_SECTION_SIZE	SZ_2M
#define CCB_DHL_SIZE		0x70000
#define CCB_MD_MONITOR_SIZE	0x8000
#define CCB_META_SIZE		0x104000
#define CCB_CTRL_HEADERS	20
#define CCB_CTRL_HEADER_LEN	64
/* Each header describes two buffers, in two 32-byte halves */
#define CCB_CTRL_HALF_LEN	32
#define CCB_CTRL_PAGE_SIZE	0x14
#define CCB_CTRL_BUF_SIZE	0x18
#define CCB_CTRL_MAGIC_OFF	0x1c
#define CCB_CTRL_MAGIC		0xeeff0011

/* Ring buffers: control block with its footer, header and footer magics */
#define RB_CTL_LEN		(RB_BUF + 8)
#define RB_HEADER		0xee0000ee
#define RB_FOOTER		0xff0000ff

/* ccci,modem_info_v2 */
struct lk_info {
	__le64 base;
	__le32 size;
	__le32 err_no;
	__le32 version;
	__le32 tag_num;
	__le32 ld_flag;
	__le32 ld_md_errno;
} __packed;

/* Tag hdr_tbl_inf */
struct lk_modem_info {
	__le64 base;
	__le32 size;
	s8 md_id;
	s8 err_no;
	s8 md_type;
	s8 ver;
	__le32 reserved[2];
} __packed;

/* Tag smem_layout */
struct lk_smem_layout {
	__le64 base;
	__le32 ap_md1_offset;
	__le32 ap_md1_size;
	__le32 ap_md3_offset;
	__le32 ap_md3_size;
	__le32 md1_md3_offset;
	__le32 md1_md3_size;
	__le32 total_size;
	__le32 pad;
} __packed;

/* Tag md1_bank4_cache_info */
struct lk_cache_info {
	__le64 addr;
	__le32 md_offset;
	__le32 size;
	__le32 item_cnt;
	__le32 pad;
} __packed;

/* Tag md1_sib_info */
struct lk_sib_info {
	__le64 addr;
	__le32 size;
	__le32 pad;
} __packed;

/* Entries of the nc_smem_layout and c_smem_layout tags */
struct lk_smem_region {
	__le64 ap_phys;
	__le64 ap_virt;
	__le32 id;
	__le32 ap_offset;
	__le32 size;
	__le32 align;
	__le32 flags;
	__le32 md_offset;
} __packed;

struct lk_tags {
	u8 *data;
	u32 len;
	u32 count;
};

/* Regions cleared on the first boot, others keep their content (vendor tables) */
static const struct {
	u8 id;
	bool keep;
} ccci_smem_clear_tbl[] = {
	{ SMEM_USER_RAW_DFD, false },
	{ SMEM_USER_RAW_UDC_DATA, false },
	{ SMEM_USER_MD_WIFI_PROXY, false },
	{ SMEM_USER_SECURITY_SMEM, true },
	{ SMEM_USER_RAW_MDCCCI_DBG, false },
	{ SMEM_USER_RAW_MDSS_DBG, false },
	{ SMEM_USER_32K_LOW_POWER, false },
	{ SMEM_USER_RAW_RESERVED, false },
	{ SMEM_USER_RAW_RUNTIME_DATA, false },
	{ SMEM_USER_RAW_FORCE_ASSERT, false },
	{ SMEM_USER_LOW_POWER, false },
	{ SMEM_USER_RAW_DBM, false },
	{ SMEM_USER_CCISM_SCP, false },
	{ SMEM_USER_RAW_CCB_CTRL, false },
	{ SMEM_USER_RAW_NETD, false },
	{ SMEM_USER_RAW_USB, false },
	{ SMEM_USER_RAW_AUDIO, false },
	{ SMEM_USER_CCISM_MCU, true },
	{ SMEM_USER_CCISM_MCU_EXP, true },
	{ SMEM_USER_RESERVED, false },
	{ SMEM_USER_MD_DRDI, true },
	{ SMEM_USER_RAW_LWA, false },
	{ SMEM_USER_RAW_PHY_CAP, true },
	{ SMEM_USER_RAW_AMMS_POS, true },
	{ SMEM_USER_RAW_ALIGN_PADDING, false },
	/* cacheable */
	{ SMEM_USER_RAW_MD_CONSYS, true },
	{ SMEM_USER_MD_NVRAM_CACHE, false },
	{ SMEM_USER_CCB_DHL, false },
	{ SMEM_USER_CCB_MD_MONITOR, false },
	{ SMEM_USER_CCB_META, false },
	{ SMEM_USER_RAW_DHL, false },
	{ SMEM_USER_RAW_MDM, false },
	{ SMEM_USER_RAW_UDC_DESCTAB, false },
	{ SMEM_USER_RAW_USIP, true },
};

/* Ring sizes of the 16 queues, normal and exception mode */
static const u32 ccci_rxq_size[CCCI_QUEUES] = {
	80 * 1024, 80 * 1024, 40 * 1024, 80 * 1024, 20 * 1024,
	20 * 1024, 48 * 1024, 0, 8 * 1024, 16 * 1024,
};

static const u32 ccci_txq_size[CCCI_QUEUES] = {
	128 * 1024, 40 * 1024, 8 * 1024, 40 * 1024, 20 * 1024,
	20 * 1024, 48 * 1024, 0, 8 * 1024, 16 * 1024,
};

static const u32 ccci_rxq_exp_size[CCCI_QUEUES] = {
	12 * 1024, 32 * 1024, 8 * 1024, 0, 0, 0, 8 * 1024,
};

static const u32 ccci_txq_exp_size[CCCI_QUEUES] = {
	12 * 1024, 32 * 1024, 8 * 1024, 0, 0, 0, 8 * 1024,
};

static bool ccci_in_resource(const struct resource *r, u64 addr, u64 len)
{
	return len && addr >= r->start && addr + len - 1 <= r->end;
}

static int ccci_tags_validate(struct lk_tags *tags, u32 expected)
{
	u32 off = 0, count = 0;

	while (off + LK_TAG_HEADER_LEN <= tags->len && count < LK_TAGS_MAX) {
		const u8 *tag = tags->data + off;
		u32 data, size, next, n;

		if (!tag[0])
			break;
		for (n = 0; n < LK_TAG_NAME_LEN && tag[n]; n++)
			if (!isprint(tag[n]))
				return -EINVAL;
		if (n == LK_TAG_NAME_LEN)
			return -EINVAL;

		data = get_unaligned_le32(tag + LK_TAG_NAME_LEN);
		size = get_unaligned_le32(tag + LK_TAG_NAME_LEN + 4);
		next = get_unaligned_le32(tag + LK_TAG_NAME_LEN + 8);
		if (data < off + LK_TAG_HEADER_LEN || data > tags->len ||
		    size > tags->len - data)
			return -EINVAL;

		/* The next offset of the last tag points past its data */
		if (++count == expected || !next)
			break;
		if (next < off + LK_TAG_HEADER_LEN || next >= tags->len)
			return -EINVAL;
		off = next;
	}

	if (count != expected)
		return -EINVAL;

	tags->count = count;
	return 0;
}

/* Copy tag @name into @out, returns the size of its data */
static int ccci_tag_find(const struct lk_tags *tags, const char *name,
			 void *out, u32 len, bool exact)
{
	u32 off = 0, i;

	for (i = 0; i < tags->count; i++) {
		const u8 *tag = tags->data + off;
		u32 data = get_unaligned_le32(tag + LK_TAG_NAME_LEN);
		u32 size = get_unaligned_le32(tag + LK_TAG_NAME_LEN + 4);

		if (!strncmp((const char *)tag, name, LK_TAG_NAME_LEN)) {
			if (exact && size != len)
				return -EINVAL;
			memcpy(out, tags->data + data, min(size, len));
			return size;
		}
		off = get_unaligned_le32(tag + LK_TAG_NAME_LEN + 8);
	}

	return -ENOENT;
}

static int ccci_tag_u32(const struct lk_tags *tags, const char *name, u32 *val)
{
	__le32 v;
	int ret;

	ret = ccci_tag_find(tags, name, &v, sizeof(v), true);
	if (ret < 0)
		return ret;

	*val = le32_to_cpu(v);
	return 0;
}

static int ccci_tags_load(struct mtk_ccci *ccci, struct lk_tags *tags,
			  const struct resource *tag_res)
{
	struct device_node *np;
	struct lk_info info;
	void __iomem *base;
	u64 addr;
	u32 size;
	int ret;

	np = of_find_node_by_path("/mddriver");
	if (!np)
		return dev_err_probe(ccci->dev, -ENODEV, "no /mddriver node\n");
	ret = of_property_read_variable_u8_array(np, "ccci,modem_info_v2",
						 (u8 *)&info, sizeof(info), 0);
	of_node_put(np);
	if (ret < (int)sizeof(info))
		return dev_err_probe(ccci->dev, -ENODEV, "no modem load record\n");

	addr = le64_to_cpu(info.base);
	size = le32_to_cpu(info.size);
	if (info.err_no || info.ld_md_errno || !(le32_to_cpu(info.ld_flag) & 1) ||
	    (s32)le32_to_cpu(info.version) < 2 ||
	    (s32)le32_to_cpu(info.tag_num) <= 0 ||
	    le32_to_cpu(info.tag_num) > LK_TAGS_MAX || size > LK_TAGS_MAX_SIZE)
		return dev_err_probe(ccci->dev, -EINVAL,
				     "boot loader failed to load the modem\n");

	if (!ccci_in_resource(tag_res, addr, size))
		return dev_err_probe(ccci->dev, -EINVAL,
				     "modem tags outside of their reservation\n");

	tags->data = kmalloc(size, GFP_KERNEL);
	if (!tags->data)
		return -ENOMEM;

	base = ioremap_wc(addr, size);
	if (!base)
		return -ENOMEM;
	memcpy_fromio(tags->data, base, size);
	iounmap(base);
	tags->len = size;

	ret = ccci_tags_validate(tags, le32_to_cpu(info.tag_num));
	if (ret)
		return dev_err_probe(ccci->dev, ret, "invalid modem tags\n");

	return 0;
}

static struct lk_smem_region *ccci_smem_table(struct mtk_ccci *ccci,
					      const struct lk_tags *tags,
					      const char *num_tag,
					      const char *tbl_tag, u32 *num)
{
	struct lk_smem_region *tbl;
	int ret;

	if (ccci_tag_u32(tags, num_tag, num) || !*num || *num > 64)
		return NULL;

	tbl = kcalloc(*num, sizeof(*tbl), GFP_KERNEL);
	if (!tbl)
		return NULL;

	ret = ccci_tag_find(tags, tbl_tag, tbl, *num * sizeof(*tbl), true);
	if (ret != *num * sizeof(*tbl)) {
		kfree(tbl);
		return NULL;
	}

	return tbl;
}

/* Record the regions of a table, the last entry of an ID wins */
static void ccci_smem_table_add(struct ccci_layout *l,
				const struct lk_smem_region *tbl, u32 num,
				u64 *ap_base, u32 *md_base, u32 *total)
{
	u32 i;

	*ap_base = le64_to_cpu(tbl[0].ap_phys);
	*md_base = le32_to_cpu(tbl[0].md_offset) + MD_SMEM_BASE;
	*total = 0;

	for (i = 0; i < num; i++) {
		u32 flags = le32_to_cpu(tbl[i].flags);
		s32 id = le32_to_cpu(tbl[i].id);

		*total += le32_to_cpu(tbl[i].size);
		if (flags & SMEM_ATTR_PADDING || id < 0 || id >= SMEM_USER_MAX)
			continue;

		l->rgn[id] = (struct ccci_smem_region) {
			.valid = true,
			.nomap = !!(flags & SMEM_ATTR_NO_MAP),
			.ap_phys = le64_to_cpu(tbl[i].ap_phys),
			.md_addr = le32_to_cpu(tbl[i].md_offset) + MD_SMEM_BASE,
			.size = le32_to_cpu(tbl[i].size),
		};
	}
}

/* Lay out the CCB section like the vendor driver */
static void ccci_smem_split_ccb(struct ccci_layout *l)
{
	struct ccci_smem_region a = l->rgn[SMEM_USER_CCB_DHL];
	struct ccci_smem_region b = a;

	if (!a.valid)
		return;

	if (a.size <= CCB_SECTION_SIZE) {
		a.size = 0;
		l->rgn[SMEM_USER_CCB_DHL] = a;
		l->rgn[SMEM_USER_CCB_MD_MONITOR] = a;
		l->rgn[SMEM_USER_CCB_META] = a;
		l->rgn[SMEM_USER_RAW_DHL] = a;
		l->rgn[SMEM_USER_RAW_MDM] = a;
		return;
	}

	b.size -= CCB_SECTION_SIZE;
	b.ap_phys += CCB_SECTION_SIZE;
	b.md_addr += CCB_SECTION_SIZE;
	l->rgn[SMEM_USER_RAW_DHL] = b;
	l->rgn[SMEM_USER_RAW_MDM] = b;

	a.size = CCB_DHL_SIZE;
	l->rgn[SMEM_USER_CCB_DHL] = a;
	a.ap_phys += a.size;
	a.md_addr += a.size;
	a.size = CCB_MD_MONITOR_SIZE;
	l->rgn[SMEM_USER_CCB_MD_MONITOR] = a;
	a.ap_phys += a.size;
	a.md_addr += a.size;
	a.size = CCB_META_SIZE;
	l->rgn[SMEM_USER_CCB_META] = a;
}

static int ccci_smem_layout(struct mtk_ccci *ccci, const struct lk_tags *tags,
			    const struct resource *nc_res,
			    const struct resource *c_res)
{
	static const u8 required[] = {
		SMEM_USER_CCISM_MCU, SMEM_USER_CCISM_MCU_EXP,
		SMEM_USER_RAW_RUNTIME_DATA, SMEM_USER_RAW_MDCCCI_DBG,
		SMEM_USER_RAW_MDSS_DBG,
	};
	struct ccci_layout *l = &ccci->layout;
	struct lk_smem_region *nc, *c;
	struct lk_modem_info md;
	struct lk_smem_layout sl;
	struct lk_cache_info cache;
	struct lk_sib_info sib = {};
	u32 nc_num, c_num, i;
	u64 nc_ap, c_ap;

	if (ccci_tag_find(tags, "hdr_tbl_inf", &md, sizeof(md), true) < 0 ||
	    ccci_tag_find(tags, "smem_layout", &sl, sizeof(sl), true) < 0 ||
	    ccci_tag_find(tags, "md1_bank4_cache_info", &cache, sizeof(cache),
			  true) < 0 ||
	    md.md_id || md.err_no || !md.size)
		return dev_err_probe(ccci->dev, -ENOENT,
				     "incomplete modem memory layout\n");

	l->md_base = le64_to_cpu(md.base);
	l->md_size = le32_to_cpu(md.size);
	l->nc_base = le64_to_cpu(sl.base) + le32_to_cpu(sl.ap_md1_offset);
	l->nc_size = le32_to_cpu(sl.ap_md1_size);
	l->c_base = le64_to_cpu(cache.addr);
	l->c_size = le32_to_cpu(cache.size);

	if (ccci_tag_u32(tags, "md1_smem_cahce_offset", &l->cache_offset))
		l->cache_offset = 0x8000000;
	ccci_tag_u32(tags, "md1img", &l->md_img_size);
	ccci_tag_u32(tags, "md1_phy_cap", &l->phy_cap_size);
	ccci_tag_u32(tags, "mtee_support", &l->mtee);
	if (ccci_tag_u32(tags, "smem_amms_pos_size", (u32 *)&l->amms_pos_size))
		l->amms_pos_size = -1;
	if (ccci_tag_find(tags, "md1_sib_info", &sib, sizeof(sib), false) > 0)
		l->sib_size = le32_to_cpu(sib.size);

	nc = ccci_smem_table(ccci, tags, "nc_smem_layout_num", "nc_smem_layout",
			     &nc_num);
	c = ccci_smem_table(ccci, tags, "c_smem_layout_num", "c_smem_layout",
			    &c_num);
	if (!nc || !c) {
		kfree(nc);
		kfree(c);
		return dev_err_probe(ccci->dev, -ENOENT,
				     "no shared memory tables\n");
	}

	ccci_smem_table_add(l, nc, nc_num, &nc_ap, &l->nc_md, &l->nc_total);
	ccci_smem_table_add(l, c, c_num, &c_ap, &l->c_md, &l->c_total);
	kfree(nc);
	kfree(c);

	ccci_smem_split_ccb(l);
	if (l->rgn[SMEM_USER_RAW_AMMS_POS].valid)
		l->amms_pos_size = l->rgn[SMEM_USER_RAW_AMMS_POS].size;

	/* Everything the AP maps must be in the no-map reservations */
	if (!ccci_in_resource(nc_res, nc_ap, l->nc_total) ||
	    !ccci_in_resource(c_res, c_ap, l->c_total) ||
	    !ccci_in_resource(nc_res, l->nc_base, l->nc_size) ||
	    !ccci_in_resource(c_res, l->c_base, l->c_size))
		return dev_err_probe(ccci->dev, -EINVAL,
				     "shared memory outside of its reservation\n");

	for (i = 0; i < SMEM_USER_MAX; i++) {
		const struct ccci_smem_region *r = &l->rgn[i];

		if (!r->valid || !r->size || r->nomap)
			continue;
		if (!ccci_in_resource(nc_res, r->ap_phys, r->size) &&
		    !ccci_in_resource(c_res, r->ap_phys, r->size))
			return dev_err_probe(ccci->dev, -EINVAL,
					     "shared memory %u outside of its reservation\n",
					     i);
	}

	for (i = 0; i < ARRAY_SIZE(required); i++) {
		const struct ccci_smem_region *r = &l->rgn[required[i]];

		if (!r->valid || !r->size || r->nomap)
			return dev_err_probe(ccci->dev, -ENOENT,
					     "no shared memory %u\n", required[i]);
	}

	if (l->rgn[SMEM_USER_RAW_RUNTIME_DATA].size <
	    RUNTIME_AP_SIZE + RUNTIME_MD_SIZE)
		return dev_err_probe(ccci->dev, -EINVAL,
				     "runtime data shared memory too small\n");

	return 0;
}

static int ccci_reserved_get(struct device *dev, const char *compatible,
			     struct resource *res)
{
	struct device_node *np, *rmem;
	int ret = -ENODEV;

	rmem = of_find_node_by_path("/reserved-memory");
	for_each_child_of_node(rmem, np) {
		if (!of_device_is_compatible(np, compatible) ||
		    !of_property_read_bool(np, "no-map"))
			continue;
		ret = of_address_to_resource(np, 0, res);
		of_node_put(np);
		break;
	}
	of_node_put(rmem);

	if (ret)
		return dev_err_probe(dev, ret, "no %s reservation\n", compatible);

	return 0;
}

int ccci_layout_init(struct mtk_ccci *ccci)
{
	struct resource tag_res, nc_res, c_res;
	struct lk_tags tags = {};
	int ret;

	ret = ccci_reserved_get(ccci->dev, "mediatek,ccci_tag_mem", &tag_res);
	if (ret)
		return ret;
	ret = ccci_reserved_get(ccci->dev, "mediatek,ap_md_nc_smem", &nc_res);
	if (ret)
		return ret;
	ret = ccci_reserved_get(ccci->dev, "mediatek,ap_md_c_smem", &c_res);
	if (ret)
		return ret;

	ret = ccci_tags_load(ccci, &tags, &tag_res);
	if (!ret)
		ret = ccci_smem_layout(ccci, &tags, &nc_res, &c_res);
	kfree(tags.data);

	return ret;
}

void __iomem *ccci_smem_map(struct mtk_ccci *ccci, unsigned int id)
{
	const struct ccci_smem_region *r = &ccci->layout.rgn[id];

	if (!r->valid || !r->size || r->nomap)
		return NULL;

	return ioremap_wc(r->ap_phys, r->size);
}

static void ccci_smem_clear_region(struct mtk_ccci *ccci, unsigned int id,
				   u32 limit)
{
	void __iomem *va = ccci_smem_map(ccci, id);

	if (!va)
		return;
	memset_io(va, 0, min(ccci->layout.rgn[id].size, limit));
	iounmap(va);
}

void ccci_smem_clear(struct mtk_ccci *ccci)
{
	unsigned int i;

	/* The modem owns shared-memory initialization after its first boot. */
	if (ccci->smem_initialized) {
		ccci_smem_clear_region(ccci, SMEM_USER_CCB_DHL, U32_MAX);
		ccci_smem_clear_region(ccci, SMEM_USER_RAW_DHL, 1024);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(ccci_smem_clear_tbl); i++) {
		unsigned int id = ccci_smem_clear_tbl[i].id;

		if (ccci_smem_clear_tbl[i].keep)
			continue;

		ccci_smem_clear_region(ccci, id, U32_MAX);
	}
	ccci->smem_initialized = true;
}

/* Page geometry of the CCB logging buffers, set up before boot */
int ccci_ccb_init(struct mtk_ccci *ccci)
{
	static const u32 cfg[CCB_CTRL_HEADERS][4] = {
		{ 1024, 32768, 1024, 32768 },
		{ 20480, 122880, 128, 128 },
		{ 512, 36864, 1024, 32768 },
		{ 512, 32768, 128, 128 },
		{ 512, 32768, 128, 128 },
		{ 512, 131072, 128, 128 },
		[6 ... 16] = { 128, 128, 128, 128 },
		{ 128, 640, 128, 128 },
		{ 512, 16384, 1024, 16384 },
		{ 66560, 532480, 66560, 532480 },
	};
	const struct ccci_smem_region *r = &ccci->layout.rgn[SMEM_USER_RAW_CCB_CTRL];
	void __iomem *base;
	unsigned int i, j;

	if (!r->valid || r->size < CCB_CTRL_HEADERS * CCB_CTRL_HEADER_LEN)
		return -EINVAL;

	base = ccci_smem_map(ccci, SMEM_USER_RAW_CCB_CTRL);
	if (!base)
		return -ENOMEM;

	for (i = 0; i < CCB_CTRL_HEADERS; i++) {
		void __iomem *h = base + i * CCB_CTRL_HEADER_LEN;

		memset_io(h, 0, CCB_CTRL_HEADER_LEN);
		for (j = 0; j < 2; j++, h += CCB_CTRL_HALF_LEN) {
			writel(cfg[i][2 * j], h + CCB_CTRL_PAGE_SIZE);
			writel(cfg[i][2 * j + 1], h + CCB_CTRL_BUF_SIZE);
			writel(CCB_CTRL_MAGIC, h + CCB_CTRL_MAGIC_OFF);
		}
	}
	wmb();	/* headers complete before the modem boots */
	iounmap(base);

	return 0;
}

static int ccci_rings_layout(void __iomem *base, u32 size, const u32 *rx,
			     const u32 *tx, struct ccci_ring *rings)
{
	u32 off = 0;
	int i;

	memset_io(base, 0, size);
	for (i = 0; i < CCCI_QUEUES; i++) {
		u32 len = RB_CTL_LEN + rx[i] + tx[i];

		if (off + len > size)
			return -ENOSPC;

		writel(RB_HEADER, base + off);
		writel(RB_HEADER, base + off + 4);
		writel(RB_FOOTER, base + off + len - 4);
		writel(RB_FOOTER, base + off + len - 8);
		writel(rx[i], base + off + RB_RX_LEN);
		writel(tx[i], base + off + RB_TX_LEN);
		rings[i] = (struct ccci_ring) {
			.off = off,
			.rx_size = rx[i],
			.tx_size = tx[i],
		};
		off += len;
	}

	return off;
}

int ccci_rings_init(struct mtk_ccci *ccci)
{
	const struct ccci_smem_region *rgn = ccci->layout.rgn;
	int ret;

	ret = ccci_rings_layout(ccci->ccism, rgn[SMEM_USER_CCISM_MCU].size,
				ccci_rxq_size, ccci_txq_size, ccci->ring[0]);
	if (ret < 0)
		return ret;
	/* The modem is told the size actually used by the rings */
	ccci->ccism_used = ret;

	ret = ccci_rings_layout(ccci->ccism_exp, rgn[SMEM_USER_CCISM_MCU_EXP].size,
				ccci_rxq_exp_size, ccci_txq_exp_size,
				ccci->ring[1]);

	return ret < 0 ? ret : 0;
}
