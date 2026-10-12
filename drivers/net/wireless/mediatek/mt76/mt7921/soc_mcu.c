// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Firmware start and calibration of the MT6878 connectivity subsystem Wi-Fi
 *
 * The boot loader loads the firmware. Before it is started, the boot ROM
 * calibrates the radio; the result is kept and given back on later starts.
 * The running firmware then gets the board calibration data (NVRAM).
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/soc/mediatek/mtk-consys.h>

#include "soc.h"
#include "mcu.h"

/* commands of the boot ROM */
enum {
	MCU_CMD_PHY_ACTION = 0x08,
	MCU_CMD_FW_IMAGE_START = 0x42,
};

/* the radio calibration takes about two seconds */
#define MT7921A_CAL_TIMEOUT		(5 * HZ)

/*
 * NVRAM: a 256 byte header, then tag-length-value groups, each sent in a
 * command of its own; the first one together with the header.
 */
#define MT7921A_NVRAM_MAC		4
#define MT7921A_NVRAM_HDR_LEN		256
#define MT7921A_NVRAM_TLV_HDR_LEN	3
#define MT7921A_NVRAM_CMD_LEN		1500

/* NVRAM groups the calibration needs: front end and system settings */
#define MT7921A_NVRAM_2G_COMMON		7
#define MT7921A_NVRAM_5G_COMMON		8
#define MT7921A_NVRAM_SYSTEM		9
#define MT7921A_NVRAM_6G_COMMON		21
#define MT7921A_NVRAM_PHY_ACTION	BIT(7)
#define MT7921A_NVRAM_PHY_MAX		512

#define MT7921A_PHY_ACTION_MAGIC	0x556789aa
#define MT7921A_PHY_ACTION_VERSION	1

enum {
	MT7921A_PHY_TAG_NVRAM,
	MT7921A_PHY_TAG_CAL,
	MT7921A_PHY_TAG_FEM,
	MT7921A_PHY_TAG_LAA,
};

#define MT7921A_CAL_FORCE		0x01
#define MT7921A_CAL_USE_BACKUP		0x02
#define MT7921A_CAL_FORCE_RSP		0x81
#define MT7921A_CAL_USE_BACKUP_RSP	0x82
#define MT7921A_CAL_STATUS_FAIL		1
#define MT7921A_CAL_STATUS_RECAL	2

/* front end module and antenna pins: none on this board */
#define MT7921A_PHY_FEM_LEN		104
#define MT7921A_PHY_LAA_LEN		40

/* offset of a calibration result address in the firmware memory */
#define MT7921A_EMI_OFFSET		GENMASK(23, 0)

struct mt7921a_phy_action_hdr {
	__le32 magic;
	u8 tags;
	u8 version;
	__le16 len;
} __packed;

struct mt7921a_phy_action_tlv {
	__le16 tag;
	__le16 len;
} __packed;

struct mt7921a_phy_action_cal {
	u8 cmd;
	u8 save_result;
	u8 skip_cal;
	u8 rsv;
} __packed;

struct mt7921a_phy_action_rsp {
	struct mt7921a_phy_action_hdr hdr;
	struct mt7921a_phy_action_tlv tlv;
	u8 event;
	u8 status;
	u8 rsv[2];
	__le32 emi_addr;
	__le32 emi_len;
	__le32 temperature;
} __packed;

static int mt7921a_mcu_parse_response(struct mt76_dev *mdev, int cmd,
				      struct sk_buff *skb, int seq)
{
	struct mt76_connac2_mcu_rxd *rxd;

	if (!skb || (cmd != MCU_CMD(FW_IMAGE_START) &&
		     cmd != MCU_CMD(PHY_ACTION)))
		return mt7921_mcu_parse_response(mdev, cmd, skb, seq);

	/* boot ROM events have a shorter header */
	if (skb->len < sizeof(*rxd) - 4)
		return -EINVAL;

	rxd = (struct mt76_connac2_mcu_rxd *)skb->data;
	if (seq != rxd->seq)
		return -EAGAIN;

	skb_pull(skb, sizeof(*rxd) - 4);

	if (cmd == MCU_CMD(PHY_ACTION))
		return 0;

	/* the firmware start status */
	return skb->len ? *skb->data : -EINVAL;
}

static int mt7921a_mcu_send_message(struct mt76_dev *mdev, struct sk_buff *skb,
				    int cmd, int *seq)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int ret;

	/* the firmware is not running while the radio is off */
	if (!sdev->wf_on) {
		dev_kfree_skb(skb);
		return -ENETDOWN;
	}

	ret = mt76_connac2_mcu_fill_message(mdev, skb, cmd, seq);
	if (ret)
		return ret;

	mdev->mcu.timeout = cmd == MCU_CMD(PHY_ACTION) ? MT7921A_CAL_TIMEOUT :
							 3 * HZ;

	return mdev->queue_ops->tx_queue_skb_raw(mdev, mdev->q_mcu[MT_MCUQ_WM],
						 skb, 0);
}

int mt7921a_load_nvram(struct mt792x_dev *dev, const char *name)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, dev->mt76.dev);
	if (ret)
		return ret;

	if (fw->size < MT7921A_NVRAM_HDR_LEN + MT7921A_NVRAM_TLV_HDR_LEN) {
		ret = -EINVAL;
		goto out;
	}

	sdev->nvram = devm_kmemdup(dev->mt76.dev, fw->data, fw->size,
				   GFP_KERNEL);
	if (!sdev->nvram) {
		ret = -ENOMEM;
		goto out;
	}
	sdev->nvram_len = fw->size;

out:
	release_firmware(fw);

	return ret;
}

/* length of the NVRAM group at @ofs, 0 at the end */
static int mt7921a_nvram_tlv_len(struct mt7921a_dev *sdev, int ofs)
{
	const u8 *tlv = sdev->nvram + ofs;
	int len;

	if (ofs + MT7921A_NVRAM_TLV_HDR_LEN > sdev->nvram_len)
		return 0;

	if (!tlv[0] && !tlv[1] && !tlv[2])
		return 0;

	len = MT7921A_NVRAM_TLV_HDR_LEN + get_unaligned_le16(tlv + 1);
	if (ofs + len > sdev->nvram_len)
		return 0;

	return len;
}

static int mt7921a_mcu_set_nvram(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	int start = 0, ofs = MT7921A_NVRAM_HDR_LEN, len;

	while ((len = mt7921a_nvram_tlv_len(sdev, ofs))) {
		struct sk_buff *skb;
		int ret;

		ofs += len;
		if (ofs - start > MT7921A_NVRAM_CMD_LEN)
			return -EINVAL;

		skb = mt76_mcu_msg_alloc(&dev->mt76, NULL,
					 MT7921A_NVRAM_CMD_LEN);
		if (!skb)
			return -ENOMEM;

		skb_put_data(skb, sdev->nvram + start, ofs - start);
		skb_put_zero(skb, MT7921A_NVRAM_CMD_LEN - (ofs - start));

		ret = mt76_mcu_skb_send_msg(&dev->mt76, skb,
					    MCU_CE_CMD(SET_NVRAM), false);
		if (ret)
			return ret;

		start = ofs;
	}

	return 0;
}

/* the NVRAM groups of the calibration, padded to 32 bits */
static int mt7921a_nvram_phy_data(struct mt7921a_dev *sdev, u8 *buf)
{
	int ofs = MT7921A_NVRAM_HDR_LEN, len, n = 0;

	while ((len = mt7921a_nvram_tlv_len(sdev, ofs))) {
		u8 tag = sdev->nvram[ofs];

		if ((tag == MT7921A_NVRAM_2G_COMMON ||
		     tag == MT7921A_NVRAM_5G_COMMON ||
		     tag == MT7921A_NVRAM_6G_COMMON ||
		     tag == MT7921A_NVRAM_SYSTEM ||
		     tag & MT7921A_NVRAM_PHY_ACTION) &&
		    n + len <= MT7921A_NVRAM_PHY_MAX) {
			memcpy(buf + n, sdev->nvram + ofs, len);
			n += len;
		}

		ofs += len;
	}

	return ALIGN(n, 4);
}

static void *mt7921a_phy_action_tlv(struct sk_buff *skb, u16 tag, int len)
{
	struct mt7921a_phy_action_tlv *tlv;

	tlv = skb_put(skb, sizeof(*tlv));
	tlv->tag = cpu_to_le16(tag);
	tlv->len = cpu_to_le16(len);

	return skb_put_zero(skb, len);
}

/*
 * PHY action: the calibration command, if any, then the board front end
 * description. Return the calibration response.
 */
static int mt7921a_mcu_phy_action(struct mt792x_dev *dev, u8 cal,
				  struct mt7921a_phy_action_rsp *rsp)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	struct mt7921a_phy_action_hdr *hdr;
	struct mt7921a_phy_action_cal *req;
	struct sk_buff *skb, *ret_skb;
	u8 *nvram;
	int len, ret;

	nvram = kzalloc(MT7921A_NVRAM_PHY_MAX, GFP_KERNEL);
	if (!nvram)
		return -ENOMEM;

	len = mt7921a_nvram_phy_data(sdev, nvram);

	skb = mt76_mcu_msg_alloc(&dev->mt76, NULL, sizeof(*hdr) +
				 4 * sizeof(struct mt7921a_phy_action_tlv) +
				 sizeof(*req) + len + MT7921A_PHY_FEM_LEN +
				 MT7921A_PHY_LAA_LEN);
	if (!skb) {
		kfree(nvram);
		return -ENOMEM;
	}

	hdr = skb_put_zero(skb, sizeof(*hdr));
	hdr->magic = cpu_to_le32(MT7921A_PHY_ACTION_MAGIC);
	hdr->version = MT7921A_PHY_ACTION_VERSION;

	if (cal) {
		req = mt7921a_phy_action_tlv(skb, MT7921A_PHY_TAG_CAL,
					     sizeof(*req));
		req->cmd = cal;
		req->save_result = 1;
		hdr->tags++;
	}

	memcpy(mt7921a_phy_action_tlv(skb, MT7921A_PHY_TAG_NVRAM, len),
	       nvram, len);
	mt7921a_phy_action_tlv(skb, MT7921A_PHY_TAG_FEM, MT7921A_PHY_FEM_LEN);
	mt7921a_phy_action_tlv(skb, MT7921A_PHY_TAG_LAA, MT7921A_PHY_LAA_LEN);
	hdr->tags += 3;
	hdr->len = cpu_to_le16(skb->len - sizeof(*hdr));
	kfree(nvram);

	ret = mt76_mcu_skb_send_and_get_msg(&dev->mt76, skb,
					    MCU_CMD(PHY_ACTION), true,
					    &ret_skb);
	if (ret)
		return ret;

	if (ret_skb->len < sizeof(*rsp) ||
	    le32_to_cpu(((struct mt7921a_phy_action_hdr *)ret_skb->data)->magic) !=
	    MT7921A_PHY_ACTION_MAGIC)
		ret = -EINVAL;
	else
		memcpy(rsp, ret_skb->data, sizeof(*rsp));

	dev_kfree_skb(ret_skb);

	return ret;
}

/* copy the calibration result from or to the firmware memory */
static int mt7921a_cal_copy(struct mt792x_dev *dev, bool backup)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	phys_addr_t base;
	size_t size;
	void *emi;

	mtk_consys_get_emi(sdev->consys, &base, &size);
	if (sdev->cal_len > size || sdev->cal_offset > size - sdev->cal_len)
		return -EINVAL;

	emi = memremap(base + sdev->cal_offset, sdev->cal_len, MEMREMAP_WC);
	if (!emi)
		return -ENOMEM;

	if (backup)
		memcpy(sdev->cal, emi, sdev->cal_len);
	else
		memcpy(emi, sdev->cal, sdev->cal_len);

	memunmap(emi);

	return 0;
}

static void mt7921a_cal_backup(struct mt792x_dev *dev,
			       struct mt7921a_phy_action_rsp *rsp)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	u32 offset = le32_to_cpu(rsp->emi_addr) & MT7921A_EMI_OFFSET;
	u32 len = le32_to_cpu(rsp->emi_len);
	phys_addr_t base;
	size_t size;

	if (!len)
		return;

	mtk_consys_get_emi(sdev->consys, &base, &size);
	if (len > size || offset > size - len) {
		dev_warn(dev->mt76.dev,
			 "calibration result out of range: %#x+%#x\n",
			 offset, len);
		return;
	}

	if (sdev->cal && sdev->cal_len != len) {
		kvfree(sdev->cal);
		sdev->cal = NULL;
	}

	if (!sdev->cal) {
		sdev->cal = kvmalloc(len, GFP_KERNEL);
		if (!sdev->cal)
			return;
	}

	sdev->cal_offset = offset;
	sdev->cal_len = len;

	if (mt7921a_cal_copy(dev, true)) {
		kvfree(sdev->cal);
		sdev->cal = NULL;
	}
}

/*
 * Calibrate the radio on the first start and keep the result; later
 * starts restore it, unless the firmware finds it outdated.
 */
static int mt7921a_mcu_calibrate(struct mt792x_dev *dev)
{
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	struct mt7921a_phy_action_rsp rsp;
	int ret;

	if (sdev->cal && !mt7921a_cal_copy(dev, false)) {
		ret = mt7921a_mcu_phy_action(dev, MT7921A_CAL_USE_BACKUP, &rsp);
		if (ret)
			return ret;

		if (rsp.event == MT7921A_CAL_USE_BACKUP_RSP &&
		    rsp.status == MT7921A_CAL_STATUS_RECAL) {
			mt7921a_cal_backup(dev, &rsp);
		} else if (rsp.event != MT7921A_CAL_USE_BACKUP_RSP ||
			   rsp.status == MT7921A_CAL_STATUS_FAIL) {
			/* calibrate from scratch on the next start */
			dev_warn(dev->mt76.dev,
				 "calibration restore failed: %02x %02x\n",
				 rsp.event, rsp.status);
			kvfree(sdev->cal);
			sdev->cal = NULL;
		}

		return 0;
	}

	/* describe the front end first */
	ret = mt7921a_mcu_phy_action(dev, 0, &rsp);
	if (ret)
		return ret;

	ret = mt7921a_mcu_phy_action(dev, MT7921A_CAL_FORCE, &rsp);
	if (ret)
		return ret;

	if (rsp.event != MT7921A_CAL_FORCE_RSP || rsp.status) {
		dev_err(dev->mt76.dev, "calibration failed: %02x %02x\n",
			rsp.event, rsp.status);
		return -EIO;
	}

	mt7921a_cal_backup(dev, &rsp);

	return 0;
}

/* the boot loader loaded the firmware; start it */
static int mt7921a_start_firmware(struct mt792x_dev *dev)
{
	struct {
		__le32 option;
		__le32 addr;
	} req = {};
	int ret;

	ret = mt76_mcu_send_msg(&dev->mt76, MCU_CMD(FW_IMAGE_START), &req,
				sizeof(req), true);
	if (ret) {
		dev_err(dev->mt76.dev, "firmware start failed: %d\n", ret);
		return ret < 0 ? ret : -EIO;
	}

	if (!mt76_poll_msec(dev, MT_CONN_ON_MISC, MT_TOP_MISC2_FW_N9_RDY,
			    MT_TOP_MISC2_FW_N9_RDY, 1500)) {
		dev_err(dev->mt76.dev, "Timeout for initializing firmware\n");
		return -EIO;
	}

	return 0;
}

int mt7921a_mcu_init(struct mt792x_dev *dev)
{
	static const struct mt76_mcu_ops mt7921a_mcu_ops = {
		.headroom = sizeof(struct mt76_connac2_mcu_txd),
		.mcu_skb_send_msg = mt7921a_mcu_send_message,
		.mcu_parse_response = mt7921a_mcu_parse_response,
	};
	struct mt7921a_dev *sdev = to_mt7921a(dev);
	const u8 *addr = sdev->nvram + MT7921A_NVRAM_MAC;
	int ret;

	dev->mt76.mcu_ops = &mt7921a_mcu_ops;

	ret = __mt792x_mcu_drv_pmctrl(dev);
	if (ret)
		return ret;

	ret = mt7921a_mcu_calibrate(dev);
	if (ret)
		return ret;

	ret = mt7921a_start_firmware(dev);
	if (ret)
		return ret;

	/* let the DMA scheduler hold commands back from now on */
	mt7921a_dmashdl_init(dev);

	ret = mt7921_mcu_fw_init(dev);
	if (ret)
		return ret;

	/* the board MAC address is in the NVRAM */
	if (is_valid_ether_addr(addr))
		ether_addr_copy(dev->mphy.macaddr, addr);

	return mt7921a_mcu_set_nvram(dev);
}
