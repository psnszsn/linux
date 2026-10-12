// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Commands of the MT7921 family firmware without unified (UNI) commands
 *
 * The Wi-Fi firmware of the MT6878 connectivity subsystem only takes the
 * older command set: the BSS, station record, key and channel request
 * commands that the unified commands replaced, and older formats of a few
 * commands mt7921 shares with its unified firmware.
 */

#include <linux/etherdevice.h>
#include "mt7921.h"
#include "mcu.h"

#define MT7921_LEGACY_BAND_2G		1
#define MT7921_LEGACY_BAND_5G		2
#define MT7921_LEGACY_BAND_6G		3

/* channel request: let the firmware pick the band of a dual band device */
#define MT7921_LEGACY_DBDC_AUTO		4

#define MT7921_LEGACY_SCO_SCA		1
#define MT7921_LEGACY_SCO_SCB		3

/* rate set bits of the legacy commands */
#define MT7921_LEGACY_RATE_CCK		GENMASK(3, 0)
#define MT7921_LEGACY_RATE_OFDM_SHIFT	6

/* PHY type bits */
#define MT7921_LEGACY_PHY_HR_DSSS	BIT(0)
#define MT7921_LEGACY_PHY_ERP		BIT(1)
#define MT7921_LEGACY_PHY_OFDM		BIT(3)
#define MT7921_LEGACY_PHY_HT		BIT(4)
#define MT7921_LEGACY_PHY_VHT		BIT(5)
#define MT7921_LEGACY_PHY_HE		BIT(6)

/* default rate of frames the firmware sends itself */
#define MT7921_LEGACY_RATE_CCK_1M	0x0000
#define MT7921_LEGACY_RATE_OFDM_6M	0x004b

static u8 mt7921_legacy_band(enum nl80211_band band)
{
	switch (band) {
	case NL80211_BAND_2GHZ:
		return MT7921_LEGACY_BAND_2G;
	case NL80211_BAND_6GHZ:
		return MT7921_LEGACY_BAND_6G;
	default:
		return MT7921_LEGACY_BAND_5G;
	}
}

/* activate or deactivate the BSS of an interface */
int mt7921_mcu_legacy_set_bss(struct mt792x_dev *dev, struct ieee80211_vif *vif,
			      bool enable)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct {
		u8 bss_idx;
		u8 active;
		u8 network_type;
		u8 omac_idx;
		u8 addr[ETH_ALEN];
		u8 bmc_wlan_idx;
		u8 link_idx;
	} __packed req = {
		.bss_idx = mvif->bss_conf.mt76.idx,
		.active = enable,
		.network_type = 0,	/* station */
		.omac_idx = mvif->bss_conf.mt76.omac_idx,
		.bmc_wlan_idx = mvif->sta.deflink.wcid.idx,
	};

	ether_addr_copy(req.addr, vif->addr);

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(BSS_ACTIVATE_CTRL),
				 &req, sizeof(req), false);
}

#define MT7921_LEGACY_PS_CAM		0	/* continuously awake */
#define MT7921_LEGACY_PS_FAST		2	/* fast switching power save */

/* power save profile of the BSS of a station interface */
int mt7921_mcu_legacy_set_ps(struct mt792x_dev *dev, struct ieee80211_vif *vif)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct {
		u8 bss_idx;
		u8 ps_profile;
		u8 rsv[2];
	} __packed req = {
		.bss_idx = mvif->bss_conf.mt76.idx,
		.ps_profile = vif->cfg.ps ? MT7921_LEGACY_PS_FAST :
					    MT7921_LEGACY_PS_CAM,
	};

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_PS_PROFILE),
				 &req, sizeof(req), false);
}

/*
 * Basic settings: receive checksum offload for IP, TCP and UDP, and a single
 * band: dual band concurrency (DBDC) would also use the second data ring.
 */
#define MT7921_LEGACY_CSUM_IP		BIT(0)
#define MT7921_LEGACY_CSUM_UDP		BIT(1)
#define MT7921_LEGACY_CSUM_TCP		BIT(2)
#define MT7921_LEGACY_CSUM_ALL		(MT7921_LEGACY_CSUM_IP |	\
					 MT7921_LEGACY_CSUM_UDP |	\
					 MT7921_LEGACY_CSUM_TCP)

int mt7921_mcu_legacy_init(struct mt792x_dev *dev)
{
	struct {
		u8 native_80211;
		u8 assert_path;
		u8 debug_level;
		u8 rsv0;
		__le16 rx_csum;
		__le16 tx_csum;
		u8 segment;
		u8 rsv1[3];
	} __packed basic = {
		.rx_csum = cpu_to_le16(MT7921_LEGACY_CSUM_ALL),
		.tx_csum = cpu_to_le16(MT7921_LEGACY_CSUM_ALL),
	};
	struct {
		u8 enable;
		u8 wmm_band_bitmap;
		u8 update_next_ch;
		u8 rsv0;
		u8 version;
		u8 aa_mode;
		__le16 len;
		u8 rsv1[28];
	} __packed dbdc = {
		.version = 1,
		.len = cpu_to_le16(sizeof(dbdc)),
	};
	int ret;

	ret = mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(BASIC_CONFIG), &basic,
				sizeof(basic), false);
	if (ret)
		return ret;

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_DBDC_PARMS), &dbdc,
				 sizeof(dbdc), false);
}

/*
 * Scan request: like struct mt76_connac_hw_scan_req, but the extended SSIDs
 * are 32-bit aligned and the tail is longer.
 */
#define MT7921_LEGACY_SCAN_PROBE_REQS	2	/* probe requests per channel */
#define MT7921_LEGACY_SCAN_LISTED	4	/* channel type: listed channels */

struct mt7921_legacy_scan_req {
	u8 seq_num;
	u8 bss_idx;
	u8 scan_type;
	u8 ssid_type;
	u8 ssids_num;
	u8 probe_req_num;
	u8 scan_func;
	u8 version;
	struct mt76_connac_mcu_scan_ssid ssids[4];
	__le16 probe_delay_time;
	__le16 channel_dwell_time;
	__le16 timeout_value;
	u8 channel_type;
	u8 channels_num;
	struct mt76_connac_mcu_scan_channel channels[32];
	__le16 ies_len;
	u8 ies[MT76_CONNAC_SCAN_IE_LEN];
	u8 ext_channels_num;
	u8 ext_ssids_num;
	__le16 channel_min_dwell_time;
	struct mt76_connac_mcu_scan_channel ext_channels[32];
	u8 pad0[2];
	struct mt76_connac_mcu_scan_ssid ext_ssids[6];
	u8 bssid[ETH_ALEN];
	u8 random_mac[ETH_ALEN];
	u8 pad1[40];
	u8 source;
	u8 pad2[27];
} __packed;

int mt7921_mcu_legacy_hw_scan(struct mt792x_phy *phy, struct ieee80211_vif *vif,
			      struct ieee80211_scan_request *scan_req)
{
	struct mt76_vif_link *mvif = (struct mt76_vif_link *)vif->drv_priv;
	struct cfg80211_scan_request *sreq = &scan_req->req;
	struct ieee80211_channel **scan_list = sreq->channels;
	struct mt76_phy *mphy = phy->mt76;
	struct mt7921_legacy_scan_req *req;
	struct sk_buff *skb;
	int n_ssids = 0, err, i;

	BUILD_BUG_ON(sizeof(*req) != 1192);

	if (test_bit(MT76_HW_SCANNING, &mphy->state))
		return -EBUSY;

	skb = mt76_mcu_msg_alloc(mphy->dev, NULL, sizeof(*req));
	if (!skb)
		return -ENOMEM;

	set_bit(MT76_HW_SCANNING, &mphy->state);
	mvif->scan_seq_num = (mvif->scan_seq_num + 1) & 0x7f;

	req = (struct mt7921_legacy_scan_req *)skb_put_zero(skb, sizeof(*req));
	req->seq_num = mvif->scan_seq_num | mvif->band_idx << 7;
	req->bss_idx = mvif->idx;
	req->scan_type = sreq->n_ssids ? 1 : 0;
	req->version = 1;
	req->source = 1;	/* requested by the host */

	for (i = 0; i < sreq->n_ssids; i++) {
		if (!sreq->ssids[i].ssid_len)
			continue;

		req->ssids[n_ssids].ssid_len =
			cpu_to_le32(sreq->ssids[i].ssid_len);
		memcpy(req->ssids[n_ssids].ssid, sreq->ssids[i].ssid,
		       sreq->ssids[i].ssid_len);
		n_ssids++;
	}
	req->ssid_type = n_ssids ? BIT(2) : BIT(0);
	req->ssids_num = n_ssids;
	if (n_ssids)
		req->probe_req_num = MT7921_LEGACY_SCAN_PROBE_REQS;

	/* longer channel lists are scans of the whole channel domain */
	if (sreq->n_channels &&
	    sreq->n_channels <= ARRAY_SIZE(req->channels) +
				ARRAY_SIZE(req->ext_channels)) {
		req->channel_type = MT7921_LEGACY_SCAN_LISTED;
		req->channels_num = min_t(u8, sreq->n_channels,
					  ARRAY_SIZE(req->channels));
		req->ext_channels_num = sreq->n_channels - req->channels_num;
	}

	for (i = 0; i < req->channels_num + req->ext_channels_num; i++) {
		struct mt76_connac_mcu_scan_channel *chan;

		if (i < ARRAY_SIZE(req->channels))
			chan = &req->channels[i];
		else
			chan = &req->ext_channels[i - ARRAY_SIZE(req->channels)];

		chan->band = mt7921_legacy_band(scan_list[i]->band);
		chan->channel_num = scan_list[i]->hw_value;
	}

	if (sreq->ie_len > 0) {
		memcpy(req->ies, sreq->ie, sreq->ie_len);
		req->ies_len = cpu_to_le16(sreq->ie_len);
	}

	/* come back to the operating channel between scanned channels */
	if (vif->cfg.assoc)
		req->scan_func |= SCAN_FUNC_SPLIT_SCAN;

	memcpy(req->bssid, sreq->bssid, ETH_ALEN);
	if (sreq->flags & NL80211_SCAN_FLAG_RANDOM_ADDR) {
		get_random_mask_addr(req->random_mac, sreq->mac_addr,
				     sreq->mac_addr_mask);
		req->scan_func |= SCAN_FUNC_RANDOM_MAC;
	}

	err = mt76_mcu_skb_send_msg(mphy->dev, skb, MCU_CE_CMD(START_HW_SCAN),
				    false);
	if (err < 0)
		clear_bit(MT76_HW_SCANNING, &mphy->state);

	return err;
}

/*
 * The channel domain is a list of channel ranges: one with all usable
 * channels, and one with the channels to scan passively. A range has
 * equally spaced channels, so a channel left out starts a new range.
 */
#define MT7921_LEGACY_SUBBANDS		7

struct mt7921_legacy_subband {
	u8 reg_class;
	u8 band;
	u8 channel_span;
	u8 first_channel;
	u8 channels_num;
	u8 rsv[3];
} __packed;

struct mt7921_legacy_domain_req {
	__le16 country;
	__le16 passive;
	struct mt7921_legacy_subband subband[MT7921_LEGACY_SUBBANDS];
	u8 bw_2g;
	u8 bw_5g;
	u8 rsv[2];
} __packed;

static const struct {
	u8 reg_class;
	enum nl80211_band band;
	u8 span;
	u8 first;
	u8 last;
} mt7921_legacy_subbands[] = {
	{  81, NL80211_BAND_2GHZ, 1,   1,  13 },
	{  82, NL80211_BAND_2GHZ, 1,  14,  14 },
	{ 115, NL80211_BAND_5GHZ, 4,  36,  48 },
	{ 118, NL80211_BAND_5GHZ, 4,  52,  64 },
	{ 121, NL80211_BAND_5GHZ, 4, 100, 144 },
	{ 125, NL80211_BAND_5GHZ, 4, 149, 177 },
	{ 131, NL80211_BAND_6GHZ, 4,   1, 233 },
};

static bool mt7921_legacy_chan_usable(struct ieee80211_channel *chan,
				      bool passive)
{
	if (chan->flags & IEEE80211_CHAN_DISABLED)
		return false;

	return !passive ||
	       chan->flags & (IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR);
}

static void
mt7921_legacy_fill_domain(struct wiphy *wiphy,
			  struct mt7921_legacy_domain_req *req, bool passive)
{
	int i, j, n = 0;

	for (i = 0; i < ARRAY_SIZE(mt7921_legacy_subbands); i++) {
		int first = mt7921_legacy_subbands[i].first;
		int last = mt7921_legacy_subbands[i].last;
		int span = mt7921_legacy_subbands[i].span;
		struct ieee80211_supported_band *sband;
		struct mt7921_legacy_subband *sub = NULL;

		sband = wiphy->bands[mt7921_legacy_subbands[i].band];
		if (!sband)
			continue;

		/* a range for each run of usable channels */
		for (j = 0; j < sband->n_channels; j++) {
			struct ieee80211_channel *chan = &sband->channels[j];
			int ch = chan->hw_value;

			if (ch < first || ch > last)
				continue;

			if (!mt7921_legacy_chan_usable(chan, passive)) {
				sub = NULL;
				continue;
			}

			if (sub &&
			    ch == sub->first_channel + sub->channels_num * span) {
				sub->channels_num++;
				continue;
			}

			if (n == MT7921_LEGACY_SUBBANDS) {
				wiphy_warn(wiphy,
					   "channel domain full, channels from %d left out\n",
					   ch);
				return;
			}

			sub = &req->subband[n++];
			sub->reg_class = mt7921_legacy_subbands[i].reg_class;
			sub->band = mt7921_legacy_band(sband->band);
			sub->channel_span = span;
			sub->first_channel = ch;
			sub->channels_num = 1;
		}
	}
}

int mt7921_mcu_legacy_set_channel_domain(struct mt792x_phy *phy)
{
	struct mt76_dev *dev = phy->mt76->dev;
	struct wiphy *wiphy = phy->mt76->hw->wiphy;
	struct mt7921_legacy_domain_req req = {};
	int err;

	BUILD_BUG_ON(sizeof(req) != 64);

	/* the passive channels first, they are kept apart */
	req.passive = cpu_to_le16(1);
	mt7921_legacy_fill_domain(wiphy, &req, true);
	err = mt76_mcu_send_msg(dev, MCU_CE_CMD(SET_CHAN_DOMAIN), &req,
				sizeof(req), false);
	if (err)
		return err;

	memset(&req, 0, sizeof(req));
	mt7921_legacy_fill_domain(wiphy, &req, false);

	return mt76_mcu_send_msg(dev, MCU_CE_CMD(SET_CHAN_DOMAIN), &req,
				 sizeof(req), false);
}

/*
 * Transmit power limits per channel and rate group, in units of 0.5 dBm.
 * The table is sent as one command per format: the 2.4/5 GHz channels in
 * the HT/VHT and in the HE format, the 6 GHz channels in three parts each
 * in the HE and the legacy rate format.
 */
#define MT7921_LEGACY_PWR_LIMIT_MAX	63
/* the per-channel limit tables of the country power limit command */
#define MT7921_LEGACY_PWR_LIMIT_TABLE	4
/* channel number, up to 21 limits and two flag bytes */
#define MT7921_LEGACY_PWR_ENTRY_LEN	24

enum {
	MT7921_LEGACY_PWR_LIMIT_HT_VHT = 1,
	MT7921_LEGACY_PWR_LIMIT_HE = 2,
	MT7921_LEGACY_PWR_LIMIT_6G_HE_1 = 4,
	MT7921_LEGACY_PWR_LIMIT_6G_HE_2 = 5,
	MT7921_LEGACY_PWR_LIMIT_6G_HE_3 = 6,
	MT7921_LEGACY_PWR_LIMIT_ANT = 7,
	MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_1 = 20,
	MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_2 = 21,
	MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_3 = 22,
};

struct mt7921_legacy_pwr_limit_hdr {
	__le16 country;
	u8 category;
	u8 channels_num;
	u8 keep;
	u8 band_idx;
	u8 type;
	u8 version;
} __packed;

static const struct {
	u8 type;
	u8 version;
	u8 first;
	u8 last;
	bool is_6ghz;
} mt7921_legacy_pwr_tables[] = {
	{ MT7921_LEGACY_PWR_LIMIT_HT_VHT, 1, 1, 165, false },
	{ MT7921_LEGACY_PWR_LIMIT_HE, 1, 1, 165, false },
	{ MT7921_LEGACY_PWR_LIMIT_6G_HE_1, 0, 1, 93, true },
	{ MT7921_LEGACY_PWR_LIMIT_6G_HE_2, 0, 95, 185, true },
	{ MT7921_LEGACY_PWR_LIMIT_6G_HE_3, 0, 187, 233, true },
	{ MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_1, 0, 1, 93, true },
	{ MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_2, 0, 95, 185, true },
	{ MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_3, 0, 187, 233, true },
};

/* the 20 MHz channels and the centres of the wider channels */
static bool mt7921_legacy_pwr_chan_valid(int ch, bool is_6ghz)
{
	if (is_6ghz)
		return ch == 2 || ch % 2;

	if (ch <= 14)
		return true;

	if (ch >= 36 && ch <= 64)
		return !(ch % 2);
	if (ch >= 100 && ch <= 144)
		return !(ch % 2);

	return ch >= 149 && ch <= 165 && ch % 2;
}

static s8 mt7921_legacy_pwr_min(const s8 *val, int n)
{
	s8 min = MT7921_LEGACY_PWR_LIMIT_MAX;

	while (n--)
		min = min_t(s8, min, val[n]);

	return min;
}

/* the lowest limit of MCS 0-4, 5-9 and 10-11 of a resource unit */
static int mt7921_legacy_pwr_he(s8 *dest, const s8 *ru)
{
	dest[0] = mt7921_legacy_pwr_min(ru, 5);
	dest[1] = mt7921_legacy_pwr_min(ru + 5, 5);
	dest[2] = mt7921_legacy_pwr_min(ru + 10, 2);

	return 3;
}

static int mt7921_legacy_pwr_entry(u8 type, s8 *dest,
				   struct mt76_power_limits *limits)
{
	int i, n = 0;

	switch (type) {
	case MT7921_LEGACY_PWR_LIMIT_HT_VHT:
	case MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_1:
	case MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_2:
	case MT7921_LEGACY_PWR_LIMIT_6G_LEGACY_3:
		/* CCK 1/2M, 5.5/11M, OFDM 6-18M, 24-54M */
		dest[n++] = mt7921_legacy_pwr_min(limits->cck, 2);
		dest[n++] = mt7921_legacy_pwr_min(limits->cck + 2, 2);
		dest[n++] = mt7921_legacy_pwr_min(limits->ofdm, 4);
		dest[n++] = mt7921_legacy_pwr_min(limits->ofdm + 4, 4);
		/* MCS 0-4 and 5-9 at 20, 40, 80 and 160 MHz */
		for (i = 0; i < ARRAY_SIZE(limits->mcs); i++) {
			dest[n++] = mt7921_legacy_pwr_min(limits->mcs[i], 5);
			dest[n++] = mt7921_legacy_pwr_min(limits->mcs[i] + 5, 5);
		}
		break;
	case MT7921_LEGACY_PWR_LIMIT_HE:
		/* RU26 to RU996 */
		for (i = 0; i < 6; i++)
			n += mt7921_legacy_pwr_he(dest + n, limits->ru[i]);
		break;
	default:
		/* RU26 to RU2x996 */
		for (i = 0; i < 7; i++)
			n += mt7921_legacy_pwr_he(dest + n, limits->ru[i]);
		break;
	}

	/* followed by two flag bytes */
	return n + 2;
}

static int
mt7921_legacy_send_pwr_table(struct mt792x_phy *phy, int table,
			     struct mt76_power_limits *limits, bool keep)
{
	bool is_6ghz = mt7921_legacy_pwr_tables[table].is_6ghz;
	struct mt76_phy *mphy = phy->mt76;
	int first = mt7921_legacy_pwr_tables[table].first;
	int last = mt7921_legacy_pwr_tables[table].last;
	struct mt7921_legacy_pwr_limit_hdr *hdr;
	struct sk_buff *skb;
	int ch, len;

	skb = mt76_mcu_msg_alloc(mphy->dev, NULL, sizeof(*hdr) +
				 (last - first + 1) *
				 MT7921_LEGACY_PWR_ENTRY_LEN);
	if (!skb)
		return -ENOMEM;

	hdr = (struct mt7921_legacy_pwr_limit_hdr *)skb_put_zero(skb,
								 sizeof(*hdr));
	hdr->category = MT7921_LEGACY_PWR_LIMIT_TABLE;
	hdr->keep = keep;
	hdr->type = mt7921_legacy_pwr_tables[table].type;
	hdr->version = mt7921_legacy_pwr_tables[table].version;

	for (ch = first; ch <= last; ch++) {
		struct ieee80211_channel chan = {
			.hw_value = ch,
		};
		u8 entry[MT7921_LEGACY_PWR_ENTRY_LEN] = {};
		s8 max_power;

		if (!mt7921_legacy_pwr_chan_valid(ch, is_6ghz))
			continue;

		if (is_6ghz)
			chan.band = NL80211_BAND_6GHZ;
		else if (ch <= 14)
			chan.band = NL80211_BAND_2GHZ;
		else
			chan.band = NL80211_BAND_5GHZ;

		max_power = mt76_connac_get_rate_power_limit(mphy, &chan,
							     limits);
		if (mphy->chandef.chan &&
		    mphy->chandef.chan->hw_value == ch &&
		    mphy->chandef.chan->band == chan.band)
			mt76_connac_set_txpower_cur(mphy, max_power);

		entry[0] = ch;
		len = mt7921_legacy_pwr_entry(hdr->type, (s8 *)entry + 1,
					      limits) + 1;
		skb_put_data(skb, entry, len);
		hdr->channels_num++;
	}

	return mt76_mcu_skb_send_msg(mphy->dev, skb,
				     MCU_CE_CMD(SET_COUNTRY_POWER_LIMIT),
				     false);
}

int mt7921_mcu_legacy_set_rate_txpower(struct mt792x_phy *phy)
{
	struct mt76_power_limits *limits;
	struct mt7921_legacy_pwr_limit_hdr hdr = {
		.category = MT7921_LEGACY_PWR_LIMIT_TABLE,
		.keep = 1,
		.type = MT7921_LEGACY_PWR_LIMIT_ANT,
		.version = 1,
	};
	int i, err = 0;

	limits = kmalloc_obj(*limits, GFP_KERNEL);
	if (!limits)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mt7921_legacy_pwr_tables); i++) {
		if (mt7921_legacy_pwr_tables[i].is_6ghz &&
		    !phy->mt76->cap.has_6ghz)
			continue;

		/* the first table replaces the old ones */
		err = mt7921_legacy_send_pwr_table(phy, i, limits, i > 0);
		if (err)
			goto out;
	}

	/* no per antenna limits */
	err = mt76_mcu_send_msg(&phy->dev->mt76,
				MCU_CE_CMD(SET_COUNTRY_POWER_LIMIT), &hdr,
				sizeof(hdr), false);
out:
	kfree(limits);

	return err;
}

/* the firmware takes the receive filter as packet type flags */
#define MT7921_LEGACY_RX_ALL_MULTICAST	BIT(2)
#define MT7921_LEGACY_RX_BROADCAST	BIT(3)
#define MT7921_LEGACY_RX_PROMISCUOUS	BIT(5)

int mt7921_mcu_legacy_set_rxfilter(struct mt792x_dev *dev, bool other_bss)
{
	struct {
		__le32 filter;
		u8 rsv[64];
	} __packed req = {};
	u32 filter = MT7921_LEGACY_RX_ALL_MULTICAST |
		     MT7921_LEGACY_RX_BROADCAST;

	if (other_bss)
		filter |= MT7921_LEGACY_RX_PROMISCUOUS;

	req.filter = cpu_to_le32(filter);

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_RX_FILTER), &req,
				 sizeof(req), false);
}

/* rates of a band as rate set bits */
static u16 mt7921_legacy_rate_set(enum nl80211_band band, u32 rates)
{
	if (band == NL80211_BAND_2GHZ)
		return (rates & MT7921_LEGACY_RATE_CCK) |
		       (rates >> 4) << MT7921_LEGACY_RATE_OFDM_SHIFT;

	return rates << MT7921_LEGACY_RATE_OFDM_SHIFT;
}

static u8 mt7921_legacy_phy_type(enum nl80211_band band,
				 struct ieee80211_sta *sta)
{
	u8 phy_type;

	if (band == NL80211_BAND_2GHZ)
		phy_type = MT7921_LEGACY_PHY_HR_DSSS | MT7921_LEGACY_PHY_ERP;
	else
		phy_type = MT7921_LEGACY_PHY_OFDM;

	if (!sta)
		return phy_type;

	if (sta->deflink.ht_cap.ht_supported)
		phy_type |= MT7921_LEGACY_PHY_HT;
	if (sta->deflink.vht_cap.vht_supported)
		phy_type |= MT7921_LEGACY_PHY_VHT;
	if (sta->deflink.he_cap.has_he)
		phy_type |= MT7921_LEGACY_PHY_HE;

	return phy_type;
}

struct mt7921_legacy_bss_rlm {
	u8 bss_idx;
	u8 band;
	u8 primary_channel;
	u8 sco;
	u8 erp_prot;
	u8 ht_prot;
	u8 gf_mode;
	u8 rifs_mode;
	__le16 ht_op_info3;
	__le16 ht_op_info2;
	u8 ht_op_info1;
	u8 short_preamble;
	u8 short_slot;
	u8 vht_width;
	u8 vht_center_seg1;
	u8 vht_center_seg2;
	__le16 vht_basic_mcs;
	u8 tx_nss;
	u8 rx_nss;
} __packed;

struct mt7921_legacy_bss_req {
	u8 bss_idx;
	u8 conn_state;
	u8 op_mode;
	u8 ssid_len;
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	u8 bssid[ETH_ALEN];
	u8 qos;
	u8 version;
	__le16 rate_set;
	__le16 basic_rates;
	u8 ap_sta_idx;
	u8 rsv0;
	__le16 fixed_rate;
	u8 nonht_basic_phy;
	u8 auth_mode;
	u8 enc_status;
	u8 phy_type;
	u8 wapi;
	u8 is_ap;
	u8 bmc_wlan_idx;
	u8 hidden_ssid;
	u8 disconnect_threshold;
	u8 iot_ap_act;
	u8 rsv1[2];
	__le32 private_data;
	struct mt7921_legacy_bss_rlm rlm;
	u8 dbdc_band;
	u8 wmm_idx;
	u8 dbdc_action;
	u8 nss;
	u8 rsv2[2];
	u8 he_op[3];
	u8 bss_color;
	__le16 he_basic_mcs;
	u8 max_bssid_ind;
	u8 mbssid_idx;
	u8 rsv3[12];
} __packed;

#define MT7921_LEGACY_CONN_STATE_CONNECTED	0
#define MT7921_LEGACY_CONN_STATE_DISCONNECTED	1

#define MT7921_LEGACY_STA_IDX_INVALID		0xfe

#define MT7921_LEGACY_AUTH_OPEN			0
#define MT7921_LEGACY_AUTH_WPA2_PSK		7
#define MT7921_LEGACY_ENC_DISABLED		1
#define MT7921_LEGACY_ENC_CCMP			6

/* secondary channel offset, width and centre channels of a channel */
static void mt7921_legacy_chan_info(const struct cfg80211_chan_def *chandef,
				    u8 *sco, u8 *width, u8 *seg1, u8 *seg2)
{
	*sco = 0;
	*width = 0;
	*seg1 = 0;
	*seg2 = 0;

	if (chandef->width > NL80211_CHAN_WIDTH_20) {
		if (chandef->center_freq1 > chandef->chan->center_freq)
			*sco = MT7921_LEGACY_SCO_SCA;
		else
			*sco = MT7921_LEGACY_SCO_SCB;
	}

	switch (chandef->width) {
	case NL80211_CHAN_WIDTH_80:
		*width = IEEE80211_VHT_CHANWIDTH_80MHZ;
		break;
	case NL80211_CHAN_WIDTH_160:
		*width = IEEE80211_VHT_CHANWIDTH_160MHZ;
		break;
	case NL80211_CHAN_WIDTH_80P80:
		*width = IEEE80211_VHT_CHANWIDTH_80P80MHZ;
		*seg2 = ieee80211_frequency_to_channel(chandef->center_freq2);
		break;
	default:
		return;
	}

	*seg1 = ieee80211_frequency_to_channel(chandef->center_freq1);
}

static void mt7921_legacy_fill_rlm(struct mt792x_phy *phy,
				   struct ieee80211_vif *vif,
				   struct cfg80211_chan_def *chandef,
				   struct mt7921_legacy_bss_req *req)
{
	struct mt7921_legacy_bss_rlm *rlm = &req->rlm;
	int nss = hweight8(phy->mt76->antenna_mask);
	u16 ht_op = vif->bss_conf.ht_operation_mode;

	rlm->bss_idx = req->bss_idx;
	rlm->band = mt7921_legacy_band(chandef->chan->band);
	rlm->primary_channel = chandef->chan->hw_value;
	rlm->erp_prot = vif->bss_conf.use_cts_prot;
	rlm->ht_prot = ht_op & IEEE80211_HT_OP_MODE_PROTECTION;
	rlm->gf_mode = !!(ht_op & IEEE80211_HT_OP_MODE_NON_GF_STA_PRSNT);
	rlm->ht_op_info2 = cpu_to_le16(ht_op);
	rlm->short_preamble = vif->bss_conf.use_short_preamble;
	rlm->short_slot = vif->bss_conf.use_short_slot ||
			  chandef->chan->band != NL80211_BAND_2GHZ;
	rlm->tx_nss = nss;
	rlm->rx_nss = nss;

	mt7921_legacy_chan_info(chandef, &rlm->sco, &rlm->vht_width,
				&rlm->vht_center_seg1, &rlm->vht_center_seg2);
	if (rlm->sco)
		rlm->ht_op_info1 = rlm->sco | IEEE80211_HT_PARAM_CHAN_WIDTH_ANY;
}

/*
 * Tell the firmware which BSS the interface is connected to, with its
 * channel, or that it is not connected.
 */
int mt7921_mcu_legacy_bss_info(struct mt792x_dev *dev,
			       struct ieee80211_vif *vif,
			       struct ieee80211_sta *sta, bool enable)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct ieee80211_bss_conf *conf = &vif->bss_conf;
	struct mt76_vif_link *mlink = &mvif->bss_conf.mt76;
	struct cfg80211_chan_def *chandef;
	struct mt7921_legacy_bss_req req = {
		.bss_idx = mlink->idx,
		.conn_state = MT7921_LEGACY_CONN_STATE_DISCONNECTED,
		.ap_sta_idx = MT7921_LEGACY_STA_IDX_INVALID,
		.bmc_wlan_idx = mvif->sta.deflink.wcid.idx,
		.dbdc_band = MT7921_LEGACY_DBDC_AUTO,
		.wmm_idx = mlink->wmm_idx,
		.nss = hweight8(mvif->phy->mt76->antenna_mask),
	};
	enum nl80211_band band;

	BUILD_BUG_ON(sizeof(req) != 116);

	if (!enable || !sta || !mlink->ctx)
		goto out;

	chandef = &mlink->ctx->def;
	band = chandef->chan->band;

	req.conn_state = MT7921_LEGACY_CONN_STATE_CONNECTED;
	req.ssid_len = vif->cfg.ssid_len;
	memcpy(req.ssid, vif->cfg.ssid, vif->cfg.ssid_len);
	ether_addr_copy(req.bssid, conf->bssid);
	req.qos = conf->qos;
	req.rate_set = cpu_to_le16(mt7921_legacy_rate_set(band,
					sta->deflink.supp_rates[band]));
	req.basic_rates = cpu_to_le16(mt7921_legacy_rate_set(band,
					conf->basic_rates));
	req.ap_sta_idx = ((struct mt792x_sta *)sta->drv_priv)->deflink.wcid.idx;
	req.phy_type = mt7921_legacy_phy_type(band, sta);

	if (band == NL80211_BAND_2GHZ) {
		req.fixed_rate = cpu_to_le16(MT7921_LEGACY_RATE_CCK_1M);
		req.nonht_basic_phy = __ffs(MT7921_LEGACY_PHY_ERP);
	} else {
		req.fixed_rate = cpu_to_le16(MT7921_LEGACY_RATE_OFDM_6M);
		req.nonht_basic_phy = __ffs(MT7921_LEGACY_PHY_OFDM);
	}

	/*
	 * The keys come later, from the supplicant; only tell whether the
	 * BSS is protected.
	 */
	if (conf->bss && conf->bss->capability & WLAN_CAPABILITY_PRIVACY) {
		req.auth_mode = MT7921_LEGACY_AUTH_WPA2_PSK;
		req.enc_status = MT7921_LEGACY_ENC_CCMP;
	} else {
		req.auth_mode = MT7921_LEGACY_AUTH_OPEN;
		req.enc_status = MT7921_LEGACY_ENC_DISABLED;
	}

	mt7921_legacy_fill_rlm(mvif->phy, vif, chandef, &req);

	if (conf->he_support) {
		put_unaligned_le24(conf->he_oper.params, req.he_op);
		req.bss_color = conf->he_bss_color.color;
		req.he_basic_mcs = cpu_to_le16(conf->he_oper.nss_set);
	}

out:
	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_BSS_INFO), &req,
				 sizeof(req), false);
}

struct mt7921_legacy_sta_req {
	u8 sta_idx;
	u8 sta_type;
	u8 addr[ETH_ALEN];
	__le16 aid;
	__le16 listen_interval;
	u8 bss_idx;
	u8 phy_type;
	__le16 rate_set;
	__le16 basic_rates;
	u8 qos;
	u8 uapsd;
	u8 state;
	u8 mcs_set;
	u8 mcs32;
	u8 version;
	u8 rx_mcs_bitmask[IEEE80211_HT_MCS_MASK_LEN];
	__le16 rx_highest_rate;
	__le32 tx_rate_info;
	__le16 ht_cap;
	__le16 ht_ext_cap;
	__le32 txbf_cap;
	u8 ampdu_param;
	u8 asel_cap;
	u8 rcpi;
	u8 need_resp;
	u8 uapsd_ac;
	u8 uapsd_sp;
	u8 wlan_idx;
	u8 bmc_wlan_idx;
	__le32 vht_cap;
	__le16 vht_rx_mcs_map;
	__le16 vht_rx_highest_rate;
	__le16 vht_tx_mcs_map;
	__le16 vht_tx_highest_rate;
	u8 rts_policy;
	u8 vht_op_mode;
	u8 traffic_type;
	u8 tx_gf;
	u8 tx_sgi;
	u8 tx_stbc;
	__le16 fixed_rate;
	u8 tx_ampdu;
	u8 rx_ampdu;
	u8 rsv0[2];
	__le32 fixed_phy_rate;
	__le16 max_link_speed;
	__le16 min_link_speed;
	__le32 flags;
	union {
		struct {
			u8 tx;
			u8 rx;
			u8 rsv[2];
		} ht;
		struct {
			__le16 tx;
			__le16 rx;
		} he;
	} ba_size;
	u8 txbf[32];
	u8 tx_amsdu_in_ampdu;
	u8 rx_amsdu_in_ampdu;
	u8 rsv1[2];
	__le32 tx_max_amsdu_len;
	u8 he_mac_cap[6];
	u8 he_phy_cap[11];
	u8 rsv2[3];
	__le16 he_rx_mcs_80;
	__le16 he_tx_mcs_80;
	__le16 he_rx_mcs_160;
	__le16 he_tx_mcs_160;
	__le16 he_rx_mcs_80p80;
	__le16 he_tx_mcs_80p80;
	__le16 he_6ghz_cap;
	u8 rsv3[34];
} __packed;

#define MT7921_LEGACY_STA_TYPE_AP	0x41
#define MT7921_LEGACY_STA_STATE_3	2
#define MT7921_LEGACY_WLAN_IDX_NONE	0xff
#define MT7921_LEGACY_RTS_LEGACY	3

static void mt7921_legacy_fill_sta_caps(struct ieee80211_sta *sta,
					struct mt7921_legacy_sta_req *req)
{
	struct ieee80211_link_sta *link = &sta->deflink;
	int nss = max_t(int, link->rx_nss, 1);

	if (link->ht_cap.ht_supported) {
		struct ieee80211_sta_ht_cap *ht = &link->ht_cap;

		memcpy(req->rx_mcs_bitmask, ht->mcs.rx_mask,
		       sizeof(req->rx_mcs_bitmask));
		req->mcs_set = ht->mcs.rx_mask[0];
		req->mcs32 = ht->mcs.rx_mask[4] & BIT(0);
		req->rx_highest_rate = ht->mcs.rx_highest;
		req->ht_cap = cpu_to_le16(ht->cap);
		req->ampdu_param = ht->ampdu_factor |
				   ht->ampdu_density << 2;
	}

	if (link->vht_cap.vht_supported) {
		struct ieee80211_sta_vht_cap *vht = &link->vht_cap;

		req->vht_cap = cpu_to_le32(vht->cap);
		req->vht_rx_mcs_map = vht->vht_mcs.rx_mcs_map;
		req->vht_rx_highest_rate = vht->vht_mcs.rx_highest;
		req->vht_tx_mcs_map = vht->vht_mcs.tx_mcs_map;
		req->vht_tx_highest_rate = vht->vht_mcs.tx_highest;
	}

	/* receive NSS and channel width of the peer */
	req->vht_op_mode = (nss - 1) << 4;
	switch (link->bandwidth) {
	case IEEE80211_STA_RX_BW_40:
		req->vht_op_mode |= 1;
		break;
	case IEEE80211_STA_RX_BW_80:
		req->vht_op_mode |= 2;
		break;
	case IEEE80211_STA_RX_BW_160:
		req->vht_op_mode |= 3;
		break;
	default:
		break;
	}

	if (link->he_cap.has_he) {
		struct ieee80211_sta_he_cap *he = &link->he_cap;

		memcpy(req->he_mac_cap, he->he_cap_elem.mac_cap_info,
		       sizeof(req->he_mac_cap));
		memcpy(req->he_phy_cap, he->he_cap_elem.phy_cap_info,
		       sizeof(req->he_phy_cap));
		req->he_rx_mcs_80 = he->he_mcs_nss_supp.rx_mcs_80;
		req->he_tx_mcs_80 = he->he_mcs_nss_supp.tx_mcs_80;
		req->he_rx_mcs_160 = cpu_to_le16(U16_MAX);
		req->he_tx_mcs_160 = cpu_to_le16(U16_MAX);
		req->he_rx_mcs_80p80 = cpu_to_le16(U16_MAX);
		req->he_tx_mcs_80p80 = cpu_to_le16(U16_MAX);
		if (he->he_cap_elem.phy_cap_info[0] &
		    IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G) {
			req->he_rx_mcs_160 = he->he_mcs_nss_supp.rx_mcs_160;
			req->he_tx_mcs_160 = he->he_mcs_nss_supp.tx_mcs_160;
		}
		if (he->he_cap_elem.phy_cap_info[0] &
		    IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_80PLUS80_MHZ_IN_5G) {
			req->he_rx_mcs_80p80 = he->he_mcs_nss_supp.rx_mcs_80p80;
			req->he_tx_mcs_80p80 = he->he_mcs_nss_supp.tx_mcs_80p80;
		}
		req->he_6ghz_cap = link->he_6ghz_capa.capa;
		req->ba_size.he.tx = cpu_to_le16(IEEE80211_MAX_AMPDU_BUF_HE);
		req->ba_size.he.rx = cpu_to_le16(IEEE80211_MAX_AMPDU_BUF_HE);
	} else {
		req->ba_size.ht.tx = IEEE80211_MAX_AMPDU_BUF_HT;
		req->ba_size.ht.rx = IEEE80211_MAX_AMPDU_BUF_HT;
	}

	/*
	 * Block acks are allowed from the first record on, like the vendor
	 * driver does; the firmware does not enable them later.
	 */
	req->tx_ampdu = 1;
	req->rx_ampdu = 1;
	req->tx_amsdu_in_ampdu = 1;
	req->rx_amsdu_in_ampdu = 1;
	req->tx_max_amsdu_len = cpu_to_le32(link->agg.max_amsdu_len);
}

/*
 * Station records describe the peers; in station mode the AP. Their index
 * is the WTBL index of the peer.
 */
int mt7921_mcu_legacy_sta_update(struct mt792x_dev *dev,
				 struct ieee80211_sta *sta,
				 struct ieee80211_vif *vif, bool enable,
				 enum mt76_sta_info_state state)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	struct mt76_vif_link *mlink = &mvif->bss_conf.mt76;
	struct mt7921_legacy_sta_req req = {
		.sta_idx = msta->deflink.wcid.idx,
		.sta_type = MT7921_LEGACY_STA_TYPE_AP,
		.bss_idx = mlink->idx,
		.version = 1,
		.wlan_idx = msta->deflink.wcid.idx,
		.bmc_wlan_idx = MT7921_LEGACY_WLAN_IDX_NONE,
		.rts_policy = MT7921_LEGACY_RTS_LEGACY,
	};
	enum nl80211_band band;
	int rssi;

	BUILD_BUG_ON(sizeof(req) != 204);

	if (!enable) {
		struct {
			u8 action;
			u8 sta_idx;
			u8 bss_idx;
			u8 rsv;
		} __packed rm = {
			.sta_idx = msta->deflink.wcid.idx,
			.bss_idx = mlink->idx,
		};

		return mt76_mcu_send_msg(&dev->mt76,
					 MCU_CE_CMD(REMOVE_STA_RECORD), &rm,
					 sizeof(rm), false);
	}

	ether_addr_copy(req.addr, sta->addr);

	band = mlink->ctx ? mlink->ctx->def.chan->band : NL80211_BAND_2GHZ;
	req.phy_type = mt7921_legacy_phy_type(band, sta);
	req.rate_set = cpu_to_le16(mt7921_legacy_rate_set(band,
					sta->deflink.supp_rates[band]));
	req.basic_rates = cpu_to_le16(mt7921_legacy_rate_set(band,
					vif->bss_conf.basic_rates));
	req.qos = sta->wme;
	req.fixed_rate = cpu_to_le16(band == NL80211_BAND_2GHZ ?
				     MT7921_LEGACY_RATE_CCK_1M :
				     MT7921_LEGACY_RATE_OFDM_6M);

	rssi = -ewma_rssi_read(&mvif->bss_conf.rssi);
	req.rcpi = rssi ? to_rcpi(rssi) : 0;

	mt7921_legacy_fill_sta_caps(sta, &req);

	if (state == MT76_STA_INFO_STATE_ASSOC) {
		req.state = MT7921_LEGACY_STA_STATE_3;
		req.aid = cpu_to_le16(vif->cfg.aid);
		req.listen_interval =
			cpu_to_le16(mt76_hw(dev)->conf.listen_interval);
	}

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(UPDATE_STA_RECORD),
				 &req, sizeof(req), false);
}

/* the integrity group key takes the last key slot */
#define MT7921_LEGACY_IGTK_KEY_ID	3

/* cipher suites of the legacy key command */
static int mt7921_legacy_cipher(u32 cipher)
{
	switch (cipher) {
	case WLAN_CIPHER_SUITE_WEP40:
		return 1;
	case WLAN_CIPHER_SUITE_TKIP:
		return 2;
	case WLAN_CIPHER_SUITE_CCMP:
		return 4;
	case WLAN_CIPHER_SUITE_WEP104:
		return 5;
	case WLAN_CIPHER_SUITE_AES_CMAC:
		return 6;
	case WLAN_CIPHER_SUITE_SMS4:
		return 8;
	case WLAN_CIPHER_SUITE_CCMP_256:
		return 10;
	case WLAN_CIPHER_SUITE_GCMP:
		return 11;
	case WLAN_CIPHER_SUITE_GCMP_256:
		return 12;
	default:
		return -EOPNOTSUPP;
	}
}

int mt7921_mcu_legacy_add_key(struct mt792x_dev *dev,
			      struct ieee80211_vif *vif,
			      struct mt76_wcid *wcid,
			      struct ieee80211_key_conf *key,
			      enum set_key_cmd cmd)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct {
		u8 add;
		u8 tx_key;
		u8 pairwise;
		u8 authenticator;
		u8 peer_addr[ETH_ALEN];
		u8 bss_idx;
		u8 cipher;
		u8 key_id;
		u8 key_len;
		u8 wlan_idx;
		u8 mgmt_prot;
		u8 key[32];
		u8 rsc[16];
	} __packed req = {
		.add = cmd == SET_KEY,
		.bss_idx = mvif->bss_conf.mt76.idx,
		.key_id = key->keyidx,
		.wlan_idx = wcid->idx,
	};
	int cipher;

	cipher = mt7921_legacy_cipher(key->cipher);
	if (cipher < 0)
		return cipher;

	if (key->cipher == WLAN_CIPHER_SUITE_AES_CMAC)
		req.key_id = MT7921_LEGACY_IGTK_KEY_ID;

	if (cmd == SET_KEY) {
		req.pairwise = !!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE);
		req.tx_key = req.pairwise;
		req.cipher = cipher;
		req.key_len = key->keylen;
		ether_addr_copy(req.peer_addr, vif->bss_conf.bssid);

		if (key->keylen > sizeof(req.key))
			return -EINVAL;

		if (key->cipher == WLAN_CIPHER_SUITE_TKIP) {
			/* rx/tx MIC keys are swapped */
			memcpy(req.key, key->key, 16);
			memcpy(req.key + 16, key->key + 24, 8);
			memcpy(req.key + 24, key->key + 16, 8);
		} else {
			memcpy(req.key, key->key, key->keylen);
		}
	}

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(ADD_REMOVE_KEY), &req,
				 sizeof(req), false);
}

/*
 * Channel requests: the firmware schedules the channel of a BSS before it
 * is connected, for joining it or to stay on another channel.
 */
struct mt7921_legacy_ch_privilege {
	u8 bss_idx;
	u8 token_id;
	u8 action;
	u8 primary_channel;
	u8 sco;
	u8 band;
	u8 width;
	u8 center_seg1;
	u8 center_seg2;
	u8 req_type;
	u8 dbdc_band;
	u8 rsv0;
	__le32 max_interval;
	u8 rsv1[8];
} __packed;

#define MT7921_LEGACY_CH_REQ	0
#define MT7921_LEGACY_CH_ABORT	1

int mt7921_mcu_legacy_set_roc(struct mt792x_phy *phy, struct mt792x_vif *vif,
			      struct ieee80211_channel *chan, int duration,
			      enum mt7921_roc_req type, u8 token_id)
{
	struct mt7921_legacy_ch_privilege req = {
		.bss_idx = vif->bss_conf.mt76.idx,
		.token_id = token_id,
		.action = MT7921_LEGACY_CH_REQ,
		.primary_channel = chan->hw_value,
		.band = mt7921_legacy_band(chan->band),
		.req_type = type,
		.dbdc_band = MT7921_LEGACY_DBDC_AUTO,
		.max_interval = cpu_to_le32(duration),
	};
	struct mt76_vif_link *mlink = &vif->bss_conf.mt76;

	/* join a BSS on its full channel */
	if (type == MT7921_ROC_REQ_JOIN && mlink->ctx &&
	    mlink->ctx->def.chan == chan)
		mt7921_legacy_chan_info(&mlink->ctx->def, &req.sco, &req.width,
					&req.center_seg1, &req.center_seg2);

	return mt76_mcu_send_msg(&phy->dev->mt76, MCU_CE_CMD(SET_ROC), &req,
				 sizeof(req), false);
}

int mt7921_mcu_legacy_abort_roc(struct mt792x_phy *phy, struct mt792x_vif *vif,
				u8 token_id)
{
	struct mt7921_legacy_ch_privilege req = {
		.bss_idx = vif->bss_conf.mt76.idx,
		.token_id = token_id,
		.action = MT7921_LEGACY_CH_ABORT,
		.dbdc_band = MT7921_LEGACY_DBDC_AUTO,
	};

	return mt76_mcu_send_msg(&phy->dev->mt76, MCU_CE_CMD(SET_ROC), &req,
				 sizeof(req), false);
}

static void mt7921_legacy_roc_event(struct mt792x_dev *dev,
				    struct sk_buff *skb)
{
	struct mt7921_legacy_ch_privilege *grant;
	struct mt792x_phy *phy = &dev->phy;

	if (skb->len < sizeof(*grant))
		return;

	grant = (struct mt7921_legacy_ch_privilege *)skb->data;
	if (grant->token_id != phy->roc_token_id)
		return;

	if (grant->req_type == MT7921_ROC_REQ_ROC)
		ieee80211_ready_on_channel(dev->mt76.phy.hw);

	phy->roc_grant = true;
	wake_up(&phy->roc_wait);
	mod_timer(&phy->roc_timer, jiffies +
		  msecs_to_jiffies(le32_to_cpu(grant->max_interval)));
}

/* the firmware leaves the channel of the BSS, for a scan or to sleep */
static void mt7921_legacy_bss_absence_event(struct mt792x_dev *dev,
					    struct sk_buff *skb)
{
	struct mt76_connac_mcu_bss_event *event;

	if (skb->len < sizeof(*event))
		return;

	event = (struct mt76_connac_mcu_bss_event *)skb->data;
	if (event->is_absent)
		ieee80211_stop_queues(mt76_hw(dev));
	else
		ieee80211_wake_queues(mt76_hw(dev));
}

/*
 * Block ack: the firmware answers the requests of the peer and only reports
 * the receive sessions, so that the frames are reordered.
 */
struct mt7921_legacy_rx_addba_event {
	u8 sta_idx;
	u8 dialog_token;
	__le16 param_set;
	__le16 timeout;
	__le16 ssn;
} __packed;

struct mt7921_legacy_rx_delba_event {
	u8 sta_idx;
	u8 tid;
	u8 rsv[2];
} __packed;

void mt7921_mcu_legacy_ba_work(struct work_struct *work)
{
	struct mt792x_dev *dev = container_of(work, struct mt792x_dev,
					      legacy_ba_work);
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&dev->legacy_ba_events))) {
		struct mt76_connac2_mcu_rxd *rxd = (void *)skb->data;
		struct mt76_wcid *wcid;
		u8 eid = rxd->eid, idx;
		unsigned int len;

		if (eid == MCU_EVENT_RX_ADDBA)
			len = sizeof(struct mt7921_legacy_rx_addba_event);
		else
			len = sizeof(struct mt7921_legacy_rx_delba_event);

		if (!skb_pull(skb, sizeof(*rxd)) || skb->len < len) {
			dev_kfree_skb(skb);
			continue;
		}

		/* both events start with the station index */
		idx = skb->data[0];

		mt792x_mutex_acquire(dev);

		wcid = rcu_dereference_protected(dev->mt76.wcid[idx],
					lockdep_is_held(&dev->mt76.mutex));
		if (!wcid || !wcid->sta)
			goto next;

		if (eid == MCU_EVENT_RX_ADDBA) {
			struct mt7921_legacy_rx_addba_event *ev;
			u16 param, size;

			ev = (struct mt7921_legacy_rx_addba_event *)skb->data;
			param = le16_to_cpu(ev->param_set);
			size = u16_get_bits(param,
					    IEEE80211_ADDBA_PARAM_BUF_SIZE_MASK);

			mt76_rx_aggr_start(&dev->mt76, wcid,
					   u16_get_bits(param,
							IEEE80211_ADDBA_PARAM_TID_MASK),
					   IEEE80211_SEQ_TO_SN(le16_to_cpu(ev->ssn)),
					   size ?: IEEE80211_MAX_AMPDU_BUF_HT);
		} else {
			struct mt7921_legacy_rx_delba_event *ev;

			ev = (struct mt7921_legacy_rx_delba_event *)skb->data;
			if (ev->tid < IEEE80211_NUM_TIDS)
				mt76_rx_aggr_stop(&dev->mt76, wcid, ev->tid);
		}
next:
		mt792x_mutex_release(dev);

		dev_kfree_skb(skb);
	}
}

/* Return true when the event was consumed. */
bool mt7921_mcu_legacy_rx_event(struct mt792x_dev *dev, struct sk_buff *skb)
{
	struct mt76_connac2_mcu_rxd *rxd = (struct mt76_connac2_mcu_rxd *)skb->data;

	switch (rxd->eid) {
	case MCU_EVENT_RX_ADDBA:
	case MCU_EVENT_RX_DELBA:
		skb_queue_tail(&dev->legacy_ba_events, skb);
		ieee80211_queue_work(mt76_hw(dev), &dev->legacy_ba_work);
		return true;
	case MCU_EVENT_ROC:
		if (skb_pull(skb, sizeof(*rxd)))
			mt7921_legacy_roc_event(dev, skb);
		break;
	case MCU_EVENT_BSS_ABSENCE:
		if (skb_pull(skb, sizeof(*rxd)))
			mt7921_legacy_bss_absence_event(dev, skb);
		break;
	default:
		return false;
	}

	dev_kfree_skb(skb);

	return true;
}
