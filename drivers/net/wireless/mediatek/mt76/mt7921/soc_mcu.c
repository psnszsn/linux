// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Firmware start of the MT6878 connectivity subsystem Wi-Fi
 *
 * The boot loader loads the firmware; the boot ROM starts it on request.
 * The running firmware then gets the board calibration data (NVRAM).
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>

#include "soc.h"
#include "mcu.h"

/* commands of the boot ROM */
enum {
	MCU_CMD_FW_IMAGE_START = 0x42,
};

/*
 * NVRAM: a 256 byte header, then tag-length-value groups, each sent in a
 * command of its own; the first one together with the header.
 */
#define MT7921A_NVRAM_MAC		4
#define MT7921A_NVRAM_HDR_LEN		256
#define MT7921A_NVRAM_TLV_HDR_LEN	3
#define MT7921A_NVRAM_CMD_LEN		1500

static int mt7921a_mcu_parse_response(struct mt76_dev *mdev, int cmd,
				      struct sk_buff *skb, int seq)
{
	struct mt76_connac2_mcu_rxd *rxd;

	if (!skb || cmd != MCU_CMD(FW_IMAGE_START))
		return mt7921_mcu_parse_response(mdev, cmd, skb, seq);

	/* boot ROM events have a shorter header, then the status */
	if (skb->len < sizeof(*rxd) - 3)
		return -EINVAL;

	rxd = (struct mt76_connac2_mcu_rxd *)skb->data;
	if (seq != rxd->seq)
		return -EAGAIN;

	skb_pull(skb, sizeof(*rxd) - 4);

	return *skb->data;
}

static int mt7921a_mcu_send_message(struct mt76_dev *mdev, struct sk_buff *skb,
				    int cmd, int *seq)
{
	int ret;

	ret = mt76_connac2_mcu_fill_message(mdev, skb, cmd, seq);
	if (ret)
		return ret;

	mdev->mcu.timeout = 3 * HZ;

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
