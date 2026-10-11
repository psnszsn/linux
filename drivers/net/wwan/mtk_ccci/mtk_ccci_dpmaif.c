// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem: DPMAIF data path
 *
 * The DPMAIF (v3) engine moves IP packets between the AP memory and the
 * modem. Uplink: four DRB rings of descriptor pairs (message, payload);
 * the driver transmits a session on the queue the modem mapped it to.
 * Downlink: the AP lends buffers to the engine through two BAT rings
 * (packets and fragments), the engine reports received data in the PIT
 * ring. Packets are copied out of the coherent BAT buffers; no offloads.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/rtnetlink.h>
#include <linux/wwan.h>

#include "mtk_ccci.h"
#include "mtk_ccci_dpmaif.h"
#include "mtk_ccci_regs.h"

#define DP_BAT_COUNT		512
#define DP_PIT_COUNT		1024
#define DP_DRB_COUNT		512
#define DP_TX_QUEUES		4
#define DP_LINKS		21
#define DP_LINK_RESERVED	8
#define DP_MTU			3080
#define DP_BAT_SIZE		1664
#define DP_FRAG_SIZE		1920
#define DP_POLL_US		1000

/* INFRACFG_AO */
#define INFRA_DP_WAKE_CTRL	0xc00
#define INFRA_DP_WAKE_MASK	GENMASK(13, 12)
#define INFRA_DP_WAKE_MD	BIT(12)
#define INFRA_DP_BUS_CTRL	0x208
#define INFRA_DP_BUS_EN		BIT(15)
#define INFRA_DP_RST0		0x130
#define INFRA_DP_RST1		0x134

/* DPMAIF always-on registers */
#define DP_AO_UL_INIT		0x000
#define DP_AO_UL_ARB		0x01c
#define DP_AO_UL_MASK		0x080
#define DP_AO_UL_UNMASK		0x084
#define DP_AO_UL_MASK_SET	0x088
#define DP_AO_L1_MASK		0x08c
#define DP_AO_DL_MASK		0x090
#define DP_AO_DL_UNMASK		0x094
#define DP_AO_DL_MASK_SET	0x098
#define DP_AO_BUSY_MASK		0x09c
#define DP_AO_DL_INIT		0x400

/* DPMAIF registers */
#define DP_UL_DEBUG		0x088
#define DP_UL_IDLE		BIT(11)
#define DP_TX_ADD(q)		(0x0b0 + 4 * (q))
#define DP_DL_BAT_INIT		0x100
#define DP_DL_BAT_ADD		0x104
#define DP_DL_BAT_BASE		0x108
#define DP_DL_BAT_CFG		0x10c
#define DP_DL_PIT_INIT		0x120
#define DP_DL_PIT_ADD		0x124
#define DP_DL_PIT_BASE		0x128
#define DP_DL_PIT_CFG		0x12c
#define DP_DL_PIT_SEQ		0x130
#define DP_DL_PIT_EN		0x134
#define DP_DL_RESERVE		0x1a8
#define DP_DL_DEBUG		0x1b4
#define DP_DL_IDLE		BIT(23)
#define DP_UL_STATUS		0x400
#define DP_DL_STATUS		0x450
#define DP_BUSY			0x460
#define DP_TOPAXI_CFG		0x468
#define DP_SYNC			0x490
#define DP_MEM_CLEAR		0x494
#define DP_DL_PKT_CFG		0xc00
#define DP_DL_MTU		0xc04
#define DP_DL_FRAG_CFG		0xc08
#define DP_DL_BAT_THRES		0xc0c
#define DP_DL_FRAG_THRES	0xc10
#define DP_RX_WRITE		0xc60
#define DP_FRAG_READ		0xc78
#define DP_BAT_READ		0xcd8
#define DP_TX_BASE(q)		(0xd10 + 16 * (q))
#define DP_TX_CFG(q)		(0xd14 + 16 * (q))
#define DP_TX_READ(q)		(0xde0 + 4 * (q))
#define DP_REMAP(i)		(0xe0c + 4 * (i))

/* Ring commands: BAT_INIT, BAT_ADD, PIT_INIT, PIT_ADD, TX_ADD */
#define DP_CMD_BUSY		BIT(31)
#define DP_CMD_FRAG		BIT(16)		/* fragment BAT */
#define DP_CMD_INIT_ALL		BIT(0)

/* DL_BAT_CFG, DL_PIT_CFG, TX_CFG: ring base address high bits and size */
#define DP_RING_ADDR_HIGH	GENMASK(31, 24)
#define DP_BAT_CACHE_PRI	BIT(22)
#define DP_BAT_EN		BIT(16)
#define DP_BAT_RING_SIZE	GENMASK(15, 0)
#define DP_PIT_RING_SIZE	GENMASK(17, 0)
#define DP_DRB_RING_SIZE	GENMASK(15, 0)	/* in words */

/* Ring indexes */
#define DP_BAT_INDEX		GENMASK(15, 0)
#define DP_PIT_INDEX		GENMASK(17, 0)
#define DP_DRB_READ		GENMASK(31, 16)	/* in words */

/* DL_PKT_CFG */
#define DP_BID_MAXCNT		GENMASK(31, 16)	/* buffers per packet */
#define DP_REMAIN_MINSZ		GENMASK(15, 8)	/* in 16 bytes */
#define DP_BAT_RSV_LEN		GENMASK(7, 0)
/* DL_FRAG_CFG */
#define DP_PIT_CHK_NUM		GENMASK(31, 24)
#define DP_BAT_BUF_SZ		GENMASK(16, 8)	/* in 128 bytes */
#define DP_BAT_RSV_LEN2		GENMASK(7, 0)
/* DL_BAT_THRES */
#define DP_DL_CHECKSUM_EN	BIT(31)
#define DP_PKT_ALIGN		GENMASK(23, 22)
#define DP_PKT_ALIGN_EN		BIT(23)
#define DP_BAT_CHECK_THRES	GENMASK(21, 16)
#define DP_BURST_PIT_EN		BIT(13)
/* DL_FRAG_THRES */
#define DP_FRG_EN		BIT(28)
#define DP_FRG_BUF_SZ		GENMASK(15, 8)	/* in 128 bytes */
#define DP_FRG_CHECK_THRES	GENMASK(7, 0)

#define DP_TOPAXI_CLK_EN	GENMASK(6, 0)
#define DP_MEM_CLR		BIT(0)
#define DP_SRAM_SYNC		BIT(0)
#define DP_INIT_DONE		BIT(0)		/* AO UL and DL init */
/* AO_UL_ARB: arbitration enable and ready of each uplink queue */
#define DP_UL_ARB_EN		GENMASK(11, 8)
#define DP_UL_QUEUE_READY	GENMASK(3, 0)
/* Interrupts the engine keeps masked at its level 1 */
#define DP_L1_MASKED		(BIT(9) | BIT(10) | BIT(15) | BIT(16))
/* Mark of the downlink reserve register: the engine kept its state */
#define DP_DL_RESERVE_MARK	0xff

#define DP_UL_IRQ		(GENMASK(23, 20) | GENMASK(18, 15) | GENMASK(3, 0))
#define DP_UL_ERROR		GENMASK(23, 20)
#define DP_UL_MD_NOT_READY	GENMASK(18, 15)
#define DP_UL_DONE		GENMASK(3, 0)
#define DP_DL_IRQ		(BIT(6) | BIT(0))
#define DP_DL_ERROR		BIT(6)
/* Interrupts the vendor driver unmasks, restored if the engine lost them */
#define DP_UL_RESTORE_IRQ	(GENMASK(24, 15) | GENMASK(3, 0))

/* Uplink descriptor (DRB): a message one with the session, then the payload */
struct dp_desc {
	__le32 word[2];
};

#define DP_DRB_WORDS		2
#define DRB_DATA_LEN		GENMASK(31, 16)
#define DRB_PD_ADDR_HIGH	GENMASK(15, 8)
#define DRB_CONT		BIT(2)
#define DRB_DTYP		GENMASK(1, 0)
#define  DRB_DTYP_PD		0
#define  DRB_DTYP_MSG		1
#define DRB_MSG_CHANNEL_ID	GENMASK(23, 16)

/* Downlink entry (PIT): a message one with the session, then the buffers */
struct dp_pit {
	__le32 word[4];
};

/* First word */
#define PIT_MSG_DROP		BIT(31)
#define PIT_DATA_LEN		GENMASK(31, 16)
#define PIT_MSG_CHANNEL_ID	GENMASK(23, 16)
#define PIT_BUFFER_ID		GENMASK(15, 3)
#define PIT_MSG_ERROR		BIT(4)
#define PIT_BUFFER_FRAG		BIT(2)
#define PIT_CONT		BIT(1)
#define PIT_MSG			BIT(0)
/* Last word */
#define PIT_H_BID		GENMASK(10, 8)	/* buffer ID high bits */
#define PIT_SEQ			GENMASK(7, 0)
#define PIT_SEQ_MAX		0xfe

/* A ring of buffers lent to the engine, all of them in one block */
struct dp_bat {
	struct dp_desc *ring;
	dma_addr_t dma;
	void *buf;
	dma_addr_t buf_dma;
	DECLARE_BITMAP(consumed, DP_BAT_COUNT);
	u32 release;
	u32 size;
};

struct dp_tx {
	struct dp_desc *ring;
	dma_addr_t dma;
	struct sk_buff *skb[DP_DRB_COUNT];
	dma_addr_t mapped[DP_DRB_COUNT];
	u16 length[DP_DRB_COUNT];
	u32 read, write;
	spinlock_t lock;	/* ring indexes */
};

struct dp_link {
	struct mtk_dpmaif *dp;
	u32 id;
};

struct mtk_dpmaif {
	struct device *dev;
	void __iomem *ao;
	void __iomem *pd;
	struct regmap *infracfg_ao;
	struct regmap *infracfg;
	struct clk_bulk_data clks[3];
	phys_addr_t md_base;
	int irq;

	struct mutex lock;	/* start, stop, mapping */
	spinlock_t irq_lock;	/* interrupt masks */
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct net_device __rcu *links[DP_LINKS];
	u8 tx_queue[DP_LINKS];

	struct dp_pit *pit;
	dma_addr_t pit_dma;
	struct dp_bat bat[2];
	struct dp_tx tx[DP_TX_QUEUES];
	bool allocated;

	struct sk_buff *rx_skb;
	u32 pit_read, pit_seq, rx_link;
	bool rx_drop, rx_message;
	u32 ul_blocked;

	bool links_on;
	bool clocks_on;
	bool hw_owned;
	bool quiesced;
	bool running;
	bool napi_on;
	bool ready;
	bool fault;
	bool pm_suspended;
	bool pm_irq_pending;
	bool infra_saved;
	u32 infra_bus_saved;
	u32 infra_wake_saved;
};

static u32 dp_next(u32 index, u32 count)
{
	return index + 1 == count ? 0 : index + 1;
}

static void dp_update(void __iomem *base, u32 off, u32 mask, u32 value)
{
	writel((readl(base + off) & ~mask) | (value & mask), base + off);
}

/* Issue a command to a ring register once the previous one is done */
static int dp_cmd(struct mtk_dpmaif *dp, u32 off, u32 value)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout_atomic(dp->pd + off, v, !(v & DP_CMD_BUSY), 1,
					DP_POLL_US);
	if (ret)
		return ret;

	writel(value | DP_CMD_BUSY, dp->pd + off);

	return readl_poll_timeout_atomic(dp->pd + off, v, !(v & DP_CMD_BUSY), 1,
					 DP_POLL_US);
}

static void dp_mask(struct mtk_dpmaif *dp)
{
	writel(~0U, dp->ao + DP_AO_UL_MASK_SET);
	writel(~0U, dp->ao + DP_AO_DL_MASK_SET);
	readl(dp->ao + DP_AO_DL_MASK);
}

static void dp_unmask(struct mtk_dpmaif *dp)
{
	writel(DP_UL_IRQ & ~dp->ul_blocked, dp->ao + DP_AO_UL_UNMASK);
	writel(DP_DL_IRQ, dp->ao + DP_AO_DL_UNMASK);
}

static void dp_fault(struct mtk_dpmaif *dp, const char *why)
{
	struct net_device *dev;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&dp->irq_lock, flags);
	if (!dp->fault)
		dev_err(dp->dev, "data path stopped: %s\n", why);
	WRITE_ONCE(dp->fault, true);
	dp_mask(dp);
	spin_unlock_irqrestore(&dp->irq_lock, flags);

	rcu_read_lock();
	for (i = 0; i < DP_LINKS; i++) {
		dev = rcu_dereference(dp->links[i]);
		if (dev) {
			netif_stop_queue(dev);
			netif_carrier_off(dev);
		}
	}
	rcu_read_unlock();
}

static bool dp_usable(struct mtk_dpmaif *dp)
{
	return READ_ONCE(dp->running) && READ_ONCE(dp->ready) &&
	       !READ_ONCE(dp->fault);
}

static void dp_wake_links(struct mtk_dpmaif *dp)
{
	struct net_device *dev;
	int i;

	if (!dp_usable(dp) || READ_ONCE(dp->pm_suspended))
		return;

	rcu_read_lock();
	for (i = 0; i < DP_LINKS; i++) {
		dev = rcu_dereference(dp->links[i]);
		if (dev && netif_running(dev))
			netif_wake_queue(dev);
	}
	rcu_read_unlock();
}

/* Free descriptors of a TX ring, called with its lock held */
static u32 dp_tx_free(const struct dp_tx *tx)
{
	return (tx->read + DP_DRB_COUNT - tx->write - 1) % DP_DRB_COUNT;
}

/* Stop the links that transmit on a queue, called with its lock held */
static void dp_stop_links(struct mtk_dpmaif *dp, u32 queue)
{
	struct net_device *dev;
	int i;

	rcu_read_lock();
	for (i = 0; i < DP_LINKS; i++) {
		dev = rcu_dereference(dp->links[i]);
		if (dev && READ_ONCE(dp->tx_queue[i]) == queue)
			netif_stop_queue(dev);
	}
	rcu_read_unlock();
}

static void dp_tx_complete(struct mtk_dpmaif *dp)
{
	bool bad = false, reclaimed = false;
	u32 read, index;
	int q;

	for (q = 0; q < DP_TX_QUEUES; q++) {
		struct dp_tx *tx = &dp->tx[q];

		spin_lock_bh(&tx->lock);
		/* The engine counts 32-bit words, two per descriptor */
		read = FIELD_GET(DP_DRB_READ, readl(dp->pd + DP_TX_READ(q))) /
		       DP_DRB_WORDS;
		if (read >= DP_DRB_COUNT) {
			bad = true;
			goto unlock;
		}

		dma_rmb();
		while (tx->read != read) {
			if (tx->read == tx->write) {
				bad = true;
				break;
			}
			index = tx->read;
			if (tx->skb[index]) {
				dma_unmap_single(dp->dev, tx->mapped[index],
						 tx->length[index], DMA_TO_DEVICE);
				dev_consume_skb_any(tx->skb[index]);
				tx->skb[index] = NULL;
			}
			tx->read = dp_next(index, DP_DRB_COUNT);
			reclaimed = true;
		}
unlock:
		spin_unlock_bh(&tx->lock);
	}

	if (bad)
		dp_fault(dp, "invalid TX read index");
	else if (reclaimed)
		dp_wake_links(dp);
}

static netdev_tx_t dp_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct dp_link *link = wwan_netdev_drvpriv(dev);
	struct mtk_dpmaif *dp = link->dp;
	u32 first, payload, next, queue, len = skb->len;
	struct dp_tx *tx;
	dma_addr_t dma;
	int ret;

	if (unlikely(!dp_usable(dp) || READ_ONCE(dp->pm_suspended)))
		return NETDEV_TX_BUSY;
	if (!len || len > dev->mtu)
		goto drop;
	if (skb_linearize(skb))
		goto drop;
	if (skb->data[0] >> 4 != 4 && skb->data[0] >> 4 != 6)
		goto drop;

retry:
	queue = READ_ONCE(dp->tx_queue[link->id]);
	tx = &dp->tx[queue];
	spin_lock_bh(&tx->lock);
	/* The mapping changes with both queue locks held */
	if (queue != READ_ONCE(dp->tx_queue[link->id])) {
		spin_unlock_bh(&tx->lock);
		goto retry;
	}

	/* Full only when another link of the queue filled it */
	if (dp_tx_free(tx) < 2) {
		dp_stop_links(dp, queue);
		spin_unlock_bh(&tx->lock);
		return NETDEV_TX_BUSY;
	}
	if (!dp_usable(dp) || READ_ONCE(dp->pm_suspended)) {
		spin_unlock_bh(&tx->lock);
		return NETDEV_TX_BUSY;
	}

	dma = dma_map_single(dp->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(dp->dev, dma)) {
		spin_unlock_bh(&tx->lock);
		goto drop;
	}

	/* A message descriptor with the session, then the payload */
	first = tx->write;
	payload = dp_next(first, DP_DRB_COUNT);
	next = dp_next(payload, DP_DRB_COUNT);
	tx->ring[first].word[0] = cpu_to_le32(FIELD_PREP(DRB_DATA_LEN, len) |
					      DRB_CONT |
					      FIELD_PREP(DRB_DTYP, DRB_DTYP_MSG));
	tx->ring[first].word[1] = cpu_to_le32(FIELD_PREP(DRB_MSG_CHANNEL_ID,
							 link->id));
	tx->ring[payload].word[0] =
		cpu_to_le32(FIELD_PREP(DRB_DATA_LEN, len) |
			    FIELD_PREP(DRB_PD_ADDR_HIGH, upper_32_bits(dma)) |
			    FIELD_PREP(DRB_DTYP, DRB_DTYP_PD));
	tx->ring[payload].word[1] = cpu_to_le32(lower_32_bits(dma));
	tx->skb[payload] = skb;
	tx->mapped[payload] = dma;
	tx->length[payload] = len;
	tx->write = next;
	dma_wmb();
	ret = dp_cmd(dp, DP_TX_ADD(queue), 2 * DP_DRB_WORDS);
	/* Stop before the ring is full, the completion wakes the links */
	if (dp_tx_free(tx) < 2)
		dp_stop_links(dp, queue);
	spin_unlock_bh(&tx->lock);
	if (ret) {
		/* The engine may own the packet: keep it mapped until stop */
		dev->stats.tx_errors++;
		dp_fault(dp, "TX doorbell timeout");
		return NETDEV_TX_OK;
	}

	dev->stats.tx_packets++;
	dev->stats.tx_bytes += len;

	return NETDEV_TX_OK;

drop:
	dev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);

	return NETDEV_TX_OK;
}

static int dp_open(struct net_device *dev)
{
	struct dp_link *link = wwan_netdev_drvpriv(dev);

	if (dp_usable(link->dp)) {
		netif_carrier_on(dev);
		netif_start_queue(dev);
	} else {
		netif_carrier_off(dev);
		netif_stop_queue(dev);
	}

	return 0;
}

static int dp_close(struct net_device *dev)
{
	netif_stop_queue(dev);
	netif_carrier_off(dev);

	return 0;
}

static const struct net_device_ops dp_netdev_ops = {
	.ndo_open = dp_open,
	.ndo_stop = dp_close,
	.ndo_start_xmit = dp_xmit,
};

static void dp_setup(struct net_device *dev)
{
	dev->type = ARPHRD_NONE;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP;
	dev->mtu = ETH_DATA_LEN;
	dev->min_mtu = ETH_MIN_MTU;
	dev->max_mtu = DP_MTU;
	dev->tx_queue_len = 256;
	dev->features = NETIF_F_VLAN_CHALLENGED;
	dev->needs_free_netdev = true;
	dev->netdev_ops = &dp_netdev_ops;
}

static int dp_newlink(void *ctx, struct net_device *dev, u32 id,
		      struct netlink_ext_ack *extack)
{
	struct dp_link *link = wwan_netdev_drvpriv(dev);
	struct mtk_dpmaif *dp = ctx;
	int ret;

	if (id >= DP_LINKS || id == DP_LINK_RESERVED ||
	    rcu_access_pointer(dp->links[id]))
		return -EINVAL;

	link->dp = dp;
	link->id = id;
	netif_carrier_off(dev);
	ret = register_netdevice(dev);
	if (ret)
		return ret;

	rcu_assign_pointer(dp->links[id], dev);

	return 0;
}

static void dp_dellink(void *ctx, struct net_device *dev,
		       struct list_head *head)
{
	struct dp_link *link = wwan_netdev_drvpriv(dev);
	struct mtk_dpmaif *dp = ctx;

	RCU_INIT_POINTER(dp->links[link->id], NULL);
	synchronize_net();
	unregister_netdevice_queue(dev, head);
}

static const struct wwan_ops dp_wwan_ops = {
	.priv_size = sizeof(struct dp_link),
	.setup = dp_setup,
	.newlink = dp_newlink,
	.dellink = dp_dellink,
};

/* Give the buffers that are both consumed by the engine and copied back */
static int dp_refill(struct mtk_dpmaif *dp, unsigned int type)
{
	struct dp_bat *bat = &dp->bat[type];
	u32 read = FIELD_GET(DP_BAT_INDEX,
			     readl(dp->pd + (type ? DP_FRAG_READ : DP_BAT_READ)));
	u32 index = bat->release, count = 0;
	int ret;

	if (read >= DP_BAT_COUNT)
		return -EPROTO;

	while (index != read && test_bit(index, bat->consumed)) {
		index = dp_next(index, DP_BAT_COUNT);
		count++;
	}
	if (!count)
		return 0;

	dma_wmb();
	ret = dp_cmd(dp, DP_DL_BAT_ADD, count | (type ? DP_CMD_FRAG : 0));
	if (ret)
		return ret;

	while (bat->release != index) {
		__clear_bit(bat->release, bat->consumed);
		bat->release = dp_next(bat->release, DP_BAT_COUNT);
	}

	return 0;
}

static void dp_deliver(struct mtk_dpmaif *dp)
{
	struct sk_buff *skb = dp->rx_skb;
	struct net_device *dev;

	dp->rx_skb = NULL;
	if (!skb)
		return;

	rcu_read_lock();
	dev = dp->rx_link < DP_LINKS ? rcu_dereference(dp->links[dp->rx_link]) : NULL;
	if (!dev || !netif_running(dev) || !READ_ONCE(dp->ready) || dp->rx_drop ||
	    !skb->len || (skb->data[0] >> 4 != 4 && skb->data[0] >> 4 != 6)) {
		if (dev)
			dev->stats.rx_dropped++;
		dev_kfree_skb_any(skb);
	} else {
		skb->dev = dev;
		skb->protocol = htons(skb->data[0] >> 4 == 4 ? ETH_P_IP : ETH_P_IPV6);
		skb->ip_summed = CHECKSUM_NONE;
		skb_reset_network_header(skb);
		dev->stats.rx_packets++;
		dev->stats.rx_bytes += skb->len;
		napi_gro_receive(&dp->napi, skb);
	}
	rcu_read_unlock();
}

static int dp_rx_pit(struct mtk_dpmaif *dp, const struct dp_pit *pit)
{
	u32 header = le32_to_cpu(pit->word[0]);
	u32 footer = le32_to_cpu(pit->word[3]);
	dma_addr_t addr, buf_dma;
	struct dp_bat *bat;
	u32 type, bid, len;
	u64 offset;

	if (FIELD_GET(PIT_SEQ, footer) != dp->pit_seq)
		return -EPROTO;
	dp->pit_seq = dp->pit_seq == PIT_SEQ_MAX ? 0 : dp->pit_seq + 1;

	/* A message entry starts a packet, with its session */
	if (header & PIT_MSG) {
		if (dp->rx_message || dp->rx_skb)
			return -EPROTO;
		dp->rx_link = FIELD_GET(PIT_MSG_CHANNEL_ID, header);
		dp->rx_drop = header & (PIT_MSG_DROP | PIT_MSG_ERROR);
		dp->rx_message = true;
		return 0;
	}
	if (!dp->rx_message)
		return -EPROTO;

	type = !!(header & PIT_BUFFER_FRAG);
	bid = FIELD_GET(PIT_BUFFER_ID, header) |
	      (FIELD_GET(PIT_H_BID, footer) << hweight32(PIT_BUFFER_ID));
	len = FIELD_GET(PIT_DATA_LEN, header);
	bat = &dp->bat[type];
	if (bid >= DP_BAT_COUNT || test_bit(bid, bat->consumed))
		return -EPROTO;

	/* Only accept data within the buffer lent for this entry */
	buf_dma = bat->buf_dma + (dma_addr_t)bid * bat->size;
	addr = ((u64)le32_to_cpu(pit->word[2]) << 32) | le32_to_cpu(pit->word[1]);
	if (addr < buf_dma)
		return -EPROTO;
	offset = addr - buf_dma;
	if (offset > bat->size || len > bat->size - offset)
		return -EPROTO;

	if (!type) {
		if (dp->rx_skb)
			return -EPROTO;
		dp->rx_skb = napi_alloc_skb(&dp->napi, DP_MTU);
		if (!dp->rx_skb)
			dp->rx_drop = true;
	} else if (!dp->rx_skb && !dp->rx_drop) {
		return -EPROTO;
	}

	if (dp->rx_skb) {
		if (len > skb_tailroom(dp->rx_skb))
			return -EMSGSIZE;
		skb_put_data(dp->rx_skb, bat->buf + bid * bat->size + offset, len);
	}
	__set_bit(bid, bat->consumed);

	/* Last entry of the packet */
	if (!(header & PIT_CONT)) {
		dp_deliver(dp);
		dp->rx_message = false;
	}

	return 0;
}

/* Called with irq_lock held */
static u32 dp_clear_busy(struct mtk_dpmaif *dp)
{
	u32 busy = readl(dp->pd + DP_BUSY);

	if (busy)
		writel(busy, dp->pd + DP_BUSY);

	return busy;
}

static int dp_poll(struct napi_struct *napi, int budget)
{
	struct mtk_dpmaif *dp = container_of(napi, struct mtk_dpmaif, napi);
	unsigned long flags;
	u32 write, consumed = 0;
	int work = 0, ret;

	if (!budget)
		return 0;
	if (!READ_ONCE(dp->running) || READ_ONCE(dp->fault) ||
	    READ_ONCE(dp->pm_suspended))
		goto complete;

	dp_tx_complete(dp);
	if (READ_ONCE(dp->fault))
		goto complete;

	write = FIELD_GET(DP_PIT_INDEX, readl(dp->pd + DP_RX_WRITE));
	if (write >= DP_PIT_COUNT)
		goto invalid;

	dma_rmb();
	while (dp->pit_read != write && work < budget) {
		if (dp_rx_pit(dp, &dp->pit[dp->pit_read]))
			goto invalid;
		dp->pit_read = dp_next(dp->pit_read, DP_PIT_COUNT);
		consumed++;
		work++;
	}

	if (consumed) {
		ret = dp_refill(dp, 0);
		if (!ret)
			ret = dp_refill(dp, 1);
		if (!ret)
			ret = dp_cmd(dp, DP_DL_PIT_ADD, consumed);
		if (ret) {
			dp_fault(dp, "RX refill failed");
			goto complete;
		}
	}

	if (work == budget)
		return work;

complete:
	if (napi_complete_done(napi, work)) {
		spin_lock_irqsave(&dp->irq_lock, flags);
		if (dp->running && !dp->fault && !dp->pm_suspended) {
			/* Acknowledge activity latched while masked */
			dp_clear_busy(dp);
			dp_unmask(dp);
		}
		spin_unlock_irqrestore(&dp->irq_lock, flags);
	}

	return work;

invalid:
	dp_fault(dp, "invalid RX descriptor");
	goto complete;
}

static irqreturn_t dp_irq(int irq, void *data)
{
	struct mtk_dpmaif *dp = data;
	unsigned long flags;
	u32 ul, dl, busy;
	bool error;

	spin_lock_irqsave(&dp->irq_lock, flags);
	if (!dp->running) {
		spin_unlock_irqrestore(&dp->irq_lock, flags);
		return IRQ_NONE;
	}

	ul = readl(dp->pd + DP_UL_STATUS) & ~readl(dp->ao + DP_AO_UL_MASK);
	dl = readl(dp->pd + DP_DL_STATUS) & ~readl(dp->ao + DP_AO_DL_MASK);
	busy = dp_clear_busy(dp);
	if (!ul && !dl) {
		/* Activity can wake the AP without a queue interrupt. */
		if (busy && dp->pm_suspended)
			dp->pm_irq_pending = true;
		spin_unlock_irqrestore(&dp->irq_lock, flags);
		if (busy)
			pm_wakeup_event(dp->dev, CCCI_WAKEUP_MS);
		return busy ? IRQ_HANDLED : IRQ_NONE;
	}

	dp_mask(dp);
	writel(ul, dp->pd + DP_UL_STATUS);
	writel(dl, dp->pd + DP_DL_STATUS);
	error = (ul & DP_UL_ERROR) || (dl & DP_DL_ERROR);

	/* Keep "modem not ready" masked until a transfer completes */
	if (ul & DP_UL_DONE)
		dp->ul_blocked = 0;
	else
		dp->ul_blocked |= ul & DP_UL_MD_NOT_READY;

	if (dp->pm_suspended)
		dp->pm_irq_pending = true;
	else if (!error)
		napi_schedule_irqoff(&dp->napi);
	spin_unlock_irqrestore(&dp->irq_lock, flags);

	pm_wakeup_event(dp->dev, CCCI_WAKEUP_MS);
	if (error)
		dp_fault(dp, "packet length error");

	return IRQ_HANDLED;
}

static void dp_free(struct mtk_dpmaif *dp)
{
	int i, j;

	for (i = 0; i < ARRAY_SIZE(dp->bat); i++) {
		struct dp_bat *bat = &dp->bat[i];

		if (bat->buf)
			dma_free_coherent(dp->dev, DP_BAT_COUNT * bat->size,
					  bat->buf, bat->buf_dma);
		if (bat->ring)
			dma_free_coherent(dp->dev, DP_BAT_COUNT * sizeof(*bat->ring),
					  bat->ring, bat->dma);
	}

	for (i = 0; i < DP_TX_QUEUES; i++) {
		struct dp_tx *tx = &dp->tx[i];

		for (j = 0; j < DP_DRB_COUNT; j++)
			if (tx->skb[j]) {
				dma_unmap_single(dp->dev, tx->mapped[j],
						 tx->length[j], DMA_TO_DEVICE);
				dev_kfree_skb_any(tx->skb[j]);
			}
		if (tx->ring)
			dma_free_coherent(dp->dev, DP_DRB_COUNT * sizeof(*tx->ring),
					  tx->ring, tx->dma);
	}

	if (dp->pit)
		dma_free_coherent(dp->dev, DP_PIT_COUNT * sizeof(*dp->pit),
				  dp->pit, dp->pit_dma);
	dev_kfree_skb_any(dp->rx_skb);
}

/* Reset the rings and lend all buffers, for one session */
static void dp_reset_state(struct mtk_dpmaif *dp)
{
	int i;

	memset(dp->bat, 0, sizeof(dp->bat));
	memset(dp->tx, 0, sizeof(dp->tx));
	for (i = 0; i < DP_TX_QUEUES; i++)
		spin_lock_init(&dp->tx[i].lock);
	memset(dp->tx_queue, 0, sizeof(dp->tx_queue));
	dp->pit = NULL;
	dp->rx_skb = NULL;
	dp->pit_read = 0;
	dp->pit_seq = 0;
	dp->rx_message = false;
	dp->rx_drop = false;
	dp->ul_blocked = 0;
}

static int dp_alloc(struct mtk_dpmaif *dp)
{
	int i, j;

	dp_reset_state(dp);
	dp->allocated = true;

	dp->pit = dma_alloc_coherent(dp->dev, DP_PIT_COUNT * sizeof(*dp->pit),
				     &dp->pit_dma, GFP_KERNEL);
	if (!dp->pit)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(dp->bat); i++) {
		struct dp_bat *bat = &dp->bat[i];

		bat->size = i ? DP_FRAG_SIZE : DP_BAT_SIZE;
		bat->ring = dma_alloc_coherent(dp->dev,
					       DP_BAT_COUNT * sizeof(*bat->ring),
					       &bat->dma, GFP_KERNEL);
		if (!bat->ring)
			return -ENOMEM;

		bat->buf = dma_alloc_coherent(dp->dev, DP_BAT_COUNT * bat->size,
					      &bat->buf_dma, GFP_KERNEL);
		if (!bat->buf)
			return -ENOMEM;

		for (j = 0; j < DP_BAT_COUNT; j++) {
			dma_addr_t dma = bat->buf_dma + (dma_addr_t)j * bat->size;

			bat->ring[j].word[0] = cpu_to_le32(lower_32_bits(dma));
			bat->ring[j].word[1] = cpu_to_le32(upper_32_bits(dma));
		}
	}

	for (i = 0; i < DP_TX_QUEUES; i++) {
		struct dp_tx *tx = &dp->tx[i];

		tx->ring = dma_alloc_coherent(dp->dev, DP_DRB_COUNT * sizeof(*tx->ring),
					      &tx->dma, GFP_KERNEL);
		if (!tx->ring)
			return -ENOMEM;
	}

	return 0;
}

static int dp_bat_enable(struct mtk_dpmaif *dp, bool frag, bool enable)
{
	dp_update(dp->pd, DP_DL_BAT_CFG, DP_BAT_EN, enable ? DP_BAT_EN : 0);

	return dp_cmd(dp, DP_DL_BAT_INIT, frag ? DP_CMD_FRAG : 0);
}

static int dp_bat_init(struct mtk_dpmaif *dp, unsigned int type)
{
	struct dp_bat *bat = &dp->bat[type];

	writel(lower_32_bits(bat->dma), dp->pd + DP_DL_BAT_BASE);
	dp_update(dp->pd, DP_DL_BAT_CFG,
		  DP_RING_ADDR_HIGH | DP_BAT_EN | DP_BAT_RING_SIZE,
		  FIELD_PREP(DP_RING_ADDR_HIGH, upper_32_bits(bat->dma)) |
		  FIELD_PREP(DP_BAT_RING_SIZE, DP_BAT_COUNT));

	return dp_cmd(dp, DP_DL_BAT_INIT,
		      DP_CMD_INIT_ALL | (type ? DP_CMD_FRAG : 0));
}

/*
 * The engine sees the modem memory through eight groups of three 32 MiB
 * banks; only the banks of the modem image are enabled.
 */
static void dp_remap(struct mtk_dpmaif *dp)
{
	u32 value;
	int i, j;

	for (i = 0; i < 8; i++) {
		value = 0;
		for (j = 0; j < 3; j++) {
			u32 bank = 3 * i + j;
			u32 entry = ((dp->md_base + ((u64)bank << 25)) >> 24) & 0x3fe;

			if (bank < 16)
				entry |= 1;
			value |= entry << (j * 10);
		}
		writel(value, dp->pd + DP_REMAP(i));
	}
}

static int dp_hw_start(struct mtk_dpmaif *dp)
{
	u32 value;
	int ret, i;

	/* The modem wakes the AP through the DPMAIF */
	regmap_read(dp->infracfg_ao, INFRA_DP_WAKE_CTRL, &value);
	dp->infra_wake_saved = value & INFRA_DP_WAKE_MASK;
	regmap_update_bits(dp->infracfg_ao, INFRA_DP_WAKE_CTRL, INFRA_DP_WAKE_MASK,
			   INFRA_DP_WAKE_MD);

	regmap_read(dp->infracfg_ao, INFRA_DP_BUS_CTRL, &dp->infra_bus_saved);
	dp->infra_saved = true;
	regmap_update_bits(dp->infracfg_ao, INFRA_DP_BUS_CTRL, INFRA_DP_BUS_EN,
			   INFRA_DP_BUS_EN);
	dp->hw_owned = true;

	dp_mask(dp);
	dp_update(dp->pd, DP_MEM_CLEAR, DP_MEM_CLR, DP_MEM_CLR);
	ret = readl_poll_timeout(dp->pd + DP_MEM_CLEAR, value,
				 !(value & DP_MEM_CLR), 10, 100000);
	if (ret)
		return ret;

	writel(DP_TOPAXI_CLK_EN, dp->pd + DP_TOPAXI_CFG);
	dp_remap(dp);
	writel(DP_L1_MASKED, dp->ao + DP_AO_L1_MASK);
	writel(DP_DL_RESERVE_MARK, dp->pd + DP_DL_RESERVE);

	/*
	 * One packet per BAT buffer, with 64 bytes reserved, 64 bytes left at
	 * least, 64-byte aligned, then fragments; check 62 buffers ahead
	 */
	dp_update(dp->pd, DP_DL_PKT_CFG, ~0U,
		  FIELD_PREP(DP_BID_MAXCNT, 1) |
		  FIELD_PREP(DP_REMAIN_MINSZ, 64 / 16) |
		  FIELD_PREP(DP_BAT_RSV_LEN, 64));
	writel(DP_MTU, dp->pd + DP_DL_MTU);
	dp_update(dp->pd, DP_DL_FRAG_CFG,
		  DP_PIT_CHK_NUM | DP_BAT_BUF_SZ | DP_BAT_RSV_LEN2,
		  FIELD_PREP(DP_PIT_CHK_NUM, 2 * 62) |
		  FIELD_PREP(DP_BAT_BUF_SZ, DP_BAT_SIZE / 128));
	dp_update(dp->pd, DP_DL_BAT_THRES,
		  DP_DL_CHECKSUM_EN | DP_PKT_ALIGN | DP_BAT_CHECK_THRES |
		  DP_BURST_PIT_EN,
		  DP_DL_CHECKSUM_EN | DP_PKT_ALIGN_EN |
		  FIELD_PREP(DP_BAT_CHECK_THRES, 62) | DP_BURST_PIT_EN);
	dp_update(dp->pd, DP_DL_FRAG_THRES,
		  DP_FRG_EN | DP_FRG_BUF_SZ | DP_FRG_CHECK_THRES,
		  DP_FRG_EN | FIELD_PREP(DP_FRG_BUF_SZ, DP_FRAG_SIZE / 128) |
		  FIELD_PREP(DP_FRG_CHECK_THRES, 62));
	dp_update(dp->pd, DP_DL_BAT_CFG, DP_BAT_CACHE_PRI, DP_BAT_CACHE_PRI);

	writel(lower_32_bits(dp->pit_dma), dp->pd + DP_DL_PIT_BASE);
	writel(FIELD_PREP(DP_RING_ADDR_HIGH, upper_32_bits(dp->pit_dma)) |
	       FIELD_PREP(DP_PIT_RING_SIZE, DP_PIT_COUNT), dp->pd + DP_DL_PIT_CFG);
	writel(0, dp->pd + DP_DL_PIT_SEQ);
	writel(1, dp->pd + DP_DL_PIT_EN);
	ret = dp_cmd(dp, DP_DL_PIT_INIT, DP_CMD_INIT_ALL);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(dp->bat); i++) {
		ret = dp_bat_init(dp, i);
		if (ret)
			return ret;
	}

	dma_wmb();
	ret = dp_cmd(dp, DP_DL_BAT_ADD, DP_CMD_FRAG | (DP_BAT_COUNT - 1));
	if (!ret)
		ret = dp_cmd(dp, DP_DL_BAT_ADD, DP_BAT_COUNT - 1);
	if (!ret)
		ret = dp_bat_enable(dp, true, true);
	if (!ret)
		ret = dp_bat_enable(dp, false, true);
	if (ret)
		return ret;

	/* All four uplink queues, the modem selects the one of a session */
	writel(0, dp->ao + DP_AO_UL_ARB);
	for (i = 0; i < DP_TX_QUEUES; i++) {
		writel(lower_32_bits(dp->tx[i].dma), dp->pd + DP_TX_BASE(i));
		writel(FIELD_PREP(DP_RING_ADDR_HIGH, upper_32_bits(dp->tx[i].dma)) |
		       FIELD_PREP(DP_DRB_RING_SIZE, DP_DRB_COUNT * DP_DRB_WORDS),
		       dp->pd + DP_TX_CFG(i));
	}
	writel(DP_UL_ARB_EN | DP_UL_QUEUE_READY, dp->ao + DP_AO_UL_ARB);

	dp_update(dp->pd, DP_SYNC, DP_SRAM_SYNC, DP_SRAM_SYNC);
	ret = readl_poll_timeout(dp->pd + DP_SYNC, value,
				 !(value & DP_SRAM_SYNC), 10, 100000);
	if (ret)
		return ret;

	writel(DP_INIT_DONE, dp->ao + DP_AO_UL_INIT);
	writel(DP_INIT_DONE, dp->ao + DP_AO_DL_INIT);
	writel(~0U, dp->pd + DP_UL_STATUS);
	writel(~0U, dp->pd + DP_DL_STATUS);
	writel(~0U, dp->pd + DP_BUSY);
	writel(0, dp->ao + DP_AO_BUSY_MASK);

	return 0;
}

static int dp_hw_quiesce(struct mtk_dpmaif *dp)
{
	u32 value;
	int ret, err = 0;

	dp_mask(dp);
	dp_update(dp->ao, DP_AO_UL_ARB, DP_UL_ARB_EN, 0);
	ret = readl_poll_timeout(dp->pd + DP_UL_DEBUG, value, value & DP_UL_IDLE,
				 10, 100000);
	if (ret)
		err = ret;

	ret = dp_bat_enable(dp, false, false);
	if (ret)
		err = ret;
	ret = dp_bat_enable(dp, true, false);
	if (ret)
		err = ret;

	ret = readl_poll_timeout(dp->pd + DP_DL_DEBUG, value, value & DP_DL_IDLE,
				 10, 100000);
	if (ret)
		err = ret;

	return err;
}

/* With the clocks off: reset the engine through the always-on blocks */
static void dp_hw_reset(struct mtk_dpmaif *dp)
{
	u32 value;

	if (dp->hw_owned) {
		regmap_clear_bits(dp->infracfg_ao, INFRA_DP_BUS_CTRL, INFRA_DP_BUS_EN);
		fsleep(500);
		regmap_write(dp->infracfg, INFRACFG_RST_SET, INFRACFG_RST_DPMAIF);
		regmap_read(dp->infracfg, INFRACFG_RST_SET, &value);
		fsleep(500);
		regmap_write(dp->infracfg_ao, INFRA_DP_RST0, BIT(0));
		fsleep(500);
		regmap_write(dp->infracfg_ao, INFRA_DP_RST1, BIT(0));
		fsleep(500);
		regmap_write(dp->infracfg, INFRACFG_RST_CLR, INFRACFG_RST_DPMAIF);
		regmap_read(dp->infracfg, INFRACFG_RST_CLR, &value);
		dp->hw_owned = false;
	}

	if (dp->infra_saved) {
		regmap_update_bits(dp->infracfg_ao, INFRA_DP_BUS_CTRL,
				   INFRA_DP_BUS_EN, dp->infra_bus_saved);
		regmap_update_bits(dp->infracfg_ao, INFRA_DP_WAKE_CTRL,
				   INFRA_DP_WAKE_MASK, dp->infra_wake_saved);
		dp->infra_saved = false;
	}
}

/*
 * The network links exist while the modem runs, like its AT port: they
 * appear when the modem is ready and go when the session ends.
 */
static void dp_links_add(struct mtk_dpmaif *dp)
{
	int ret;

	if (dp->links_on)
		return;

	ret = wwan_register_ops(dp->dev, &dp_wwan_ops, dp, 0);
	if (ret)
		dev_err(dp->dev, "failed to add the network links: %d\n", ret);
	else
		dp->links_on = true;
}

static void dp_links_remove(struct mtk_dpmaif *dp)
{
	if (!dp->links_on)
		return;

	wwan_unregister_ops(dp->dev);
	dp->links_on = false;
}

void ccci_dpmaif_ready(struct mtk_dpmaif *dp, bool ready)
{
	struct net_device *dev;
	int i;

	WRITE_ONCE(dp->ready, ready);
	if (ready)
		dp_links_add(dp);

	rtnl_lock();
	for (i = 0; i < DP_LINKS; i++) {
		dev = rtnl_dereference(dp->links[i]);
		if (!dev)
			continue;
		if (dp_usable(dp)) {
			netif_carrier_on(dev);
			if (netif_running(dev))
				netif_wake_queue(dev);
		} else {
			netif_carrier_off(dev);
			netif_tx_disable(dev);
		}
	}
	rtnl_unlock();
}

/*
 * The modem maps the uplink of a session to a queue: LHIF queue 2 to
 * DPMAIF queue 0 (default), LHIF queue 3 to DPMAIF queue 3 (IMS).
 */
int ccci_dpmaif_remap(struct mtk_dpmaif *dp, u32 net_if, u32 lhif_q)
{
	int ret = 0;

	if (net_if >= DP_LINKS || net_if == DP_LINK_RESERVED ||
	    (lhif_q != 2 && lhif_q != 3))
		return -EINVAL;

	mutex_lock(&dp->lock);
	if (!dp->running || dp->fault || dp->pm_suspended) {
		ret = -ENETDOWN;
		goto out;
	}

	/* Queue 0 first; transmit and completion take a single queue lock */
	spin_lock_bh(&dp->tx[0].lock);
	spin_lock_nested(&dp->tx[3].lock, SINGLE_DEPTH_NESTING);
	WRITE_ONCE(dp->tx_queue[net_if], lhif_q == 2 ? 0 : 3);
	spin_unlock(&dp->tx[3].lock);
	spin_unlock_bh(&dp->tx[0].lock);

	dp_wake_links(dp);
out:
	mutex_unlock(&dp->lock);

	return ret;
}

/* Before the modem powers on */
int ccci_dpmaif_start(struct mtk_dpmaif *dp)
{
	unsigned long flags;
	int ret;

	mutex_lock(&dp->lock);
	dp->fault = false;
	dp->quiesced = false;

	ret = dp_alloc(dp);
	if (ret)
		goto out;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(dp->clks), dp->clks);
	if (ret)
		goto out;
	dp->clocks_on = true;

	ret = dp_hw_start(dp);
	if (ret) {
		dev_err(dp->dev, "failed to start the data path: %d\n", ret);
		goto out;
	}

	napi_enable(&dp->napi);
	dp->napi_on = true;
	spin_lock_irqsave(&dp->irq_lock, flags);
	WRITE_ONCE(dp->running, true);
	dp_unmask(dp);
	spin_unlock_irqrestore(&dp->irq_lock, flags);
	enable_irq(dp->irq);
	enable_irq_wake(dp->irq);
out:
	mutex_unlock(&dp->lock);

	return ret;
}

/* Before the modem powers off: stop the DMA, keep buffers and clocks */
int ccci_dpmaif_quiesce(struct mtk_dpmaif *dp)
{
	unsigned long flags;
	int ret = 0;

	ccci_dpmaif_ready(dp, false);

	mutex_lock(&dp->lock);
	if (dp->running) {
		spin_lock_irqsave(&dp->irq_lock, flags);
		WRITE_ONCE(dp->running, false);
		dp_mask(dp);
		spin_unlock_irqrestore(&dp->irq_lock, flags);
		disable_irq_wake(dp->irq);
		disable_irq(dp->irq);
	}
	if (dp->napi_on) {
		napi_disable(&dp->napi);
		dp->napi_on = false;
	}

	if (dp->clocks_on && dp->hw_owned) {
		ret = dp_hw_quiesce(dp);
		if (ret)
			dev_err(dp->dev, "data path does not stop: %d\n", ret);
	}
	dp->quiesced = !ret;
	mutex_unlock(&dp->lock);

	return ret;
}

/* After the modem and the CCIF are off: reset the engine, free the rings */
void ccci_dpmaif_stop(struct mtk_dpmaif *dp)
{
	dp_links_remove(dp);

	mutex_lock(&dp->lock);
	if (dp->clocks_on) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(dp->clks), dp->clks);
		dp->clocks_on = false;
	}

	dp_hw_reset(dp);

	if (dp->allocated) {
		/* Memory the engine may still have written to is never reused */
		if (dp->quiesced)
			dp_free(dp);
		else
			dev_err(dp->dev, "leaking the data path buffers\n");
		dp->allocated = false;
	}
	mutex_unlock(&dp->lock);
}

/*
 * System sleep keeps the engine, its rings and buffers and the modem
 * running: only transfers stop. The engine keeps signalling received data,
 * which wakes the system.
 */
int ccci_dpmaif_suspend(struct mtk_dpmaif *dp)
{
	struct net_device *dev;
	unsigned long flags;
	int i, ret = 0;

	mutex_lock(&dp->lock);
	if (!dp->running || !dp->ready || dp->fault) {
		ret = -EBUSY;
		goto out;
	}

	spin_lock_irqsave(&dp->irq_lock, flags);
	WRITE_ONCE(dp->pm_suspended, true);
	dp->pm_irq_pending = false;
	spin_unlock_irqrestore(&dp->irq_lock, flags);

	rcu_read_lock();
	for (i = 0; i < DP_LINKS; i++) {
		dev = rcu_dereference(dp->links[i]);
		if (dev)
			netif_tx_disable(dev);
	}
	rcu_read_unlock();

	/* Wait for transmitters that passed their check */
	for (i = 0; i < DP_TX_QUEUES; i++) {
		spin_lock_bh(&dp->tx[i].lock);
		spin_unlock_bh(&dp->tx[i].lock);
	}
	synchronize_irq(dp->irq);
	if (dp->napi_on) {
		napi_disable(&dp->napi);
		dp->napi_on = false;
	}

	/*
	 * No transmitter or poll can change the software rings now. Reclaim
	 * completions which raced the suspend flag, then refuse sleep while
	 * the engine still owns a TX descriptor or RX needs processing.
	 */
	dp_tx_complete(dp);
	for (i = 0; i < DP_TX_QUEUES; i++)
		if (dp->tx[i].read != dp->tx[i].write)
			ret = -EBUSY;
	if (FIELD_GET(DP_PIT_INDEX, readl(dp->pd + DP_RX_WRITE)) != dp->pit_read)
		ret = -EBUSY;

	spin_lock_irqsave(&dp->irq_lock, flags);
	/* Preserve activity even when it has not raised a queue interrupt. */
	if (dp_clear_busy(dp))
		dp->pm_irq_pending = true;
	if (readl(dp->pd + DP_BUSY) ||
	    (readl(dp->pd + DP_UL_STATUS) & DP_UL_IRQ & ~dp->ul_blocked) ||
	    (readl(dp->pd + DP_DL_STATUS) & DP_DL_IRQ))
		dp->pm_irq_pending = true;
	if (dp->fault || dp->pm_irq_pending)
		ret = -EBUSY;
	if (!ret)
		dp_unmask(dp);
	spin_unlock_irqrestore(&dp->irq_lock, flags);
out:
	mutex_unlock(&dp->lock);

	return ret;
}

/* Mark the downlink reserve, which tells whether the engine lost power */
void ccci_dpmaif_suspend_noirq(struct mtk_dpmaif *dp)
{
	if (!dp->pm_suspended || readl(dp->pd + DP_DL_RESERVE))
		return;

	writel(DP_DL_RESERVE_MARK, dp->pd + DP_DL_RESERVE);
	mb();	/* marked before the system sleeps */
}

/* If the engine lost its state, restore its interrupt masks */
void ccci_dpmaif_resume_noirq(struct mtk_dpmaif *dp)
{
	if (!dp->pm_suspended || readl(dp->pd + DP_DL_RESERVE))
		return;

	writel(DP_DL_RESERVE_MARK, dp->pd + DP_DL_RESERVE);
	writel((u32)~DP_UL_RESTORE_IRQ, dp->ao + DP_AO_UL_MASK_SET);
	writel((u32)~DP_UL_RESTORE_IRQ, dp->pd + DP_UL_STATUS);
	writel((u32)~DP_DL_IRQ, dp->ao + DP_AO_DL_MASK_SET);
	writel((u32)~DP_DL_IRQ, dp->pd + DP_DL_STATUS);
	mb();	/* restored before the transfers resume */
}

void ccci_dpmaif_resume(struct mtk_dpmaif *dp)
{
	unsigned long flags;

	mutex_lock(&dp->lock);
	if (!dp->pm_suspended)
		goto out;

	if (!dp->napi_on) {
		napi_enable(&dp->napi);
		dp->napi_on = true;
	}

	/* The poll runs when the bottom halves are enabled again */
	local_bh_disable();
	spin_lock_irqsave(&dp->irq_lock, flags);
	WRITE_ONCE(dp->pm_suspended, false);
	if (!dp->fault) {
		/* Poll the rings, whatever arrived while masked */
		dp_mask(dp);
		napi_schedule(&dp->napi);
	}
	spin_unlock_irqrestore(&dp->irq_lock, flags);
	local_bh_enable();

	dp_wake_links(dp);
out:
	mutex_unlock(&dp->lock);
}

struct mtk_dpmaif *ccci_dpmaif_init(struct mtk_ccci *ccci)
{
	struct platform_device *pdev = to_platform_device(ccci->dev);
	struct device *dev = ccci->dev;
	struct mtk_dpmaif *dp;
	int ret;

	dp = devm_kzalloc(dev, sizeof(*dp), GFP_KERNEL);
	if (!dp)
		return ERR_PTR(-ENOMEM);

	dp->dev = dev;
	dp->infracfg_ao = ccci->infracfg_ao;
	dp->infracfg = ccci->infracfg;
	dp->md_base = ccci->layout.md_base;
	mutex_init(&dp->lock);
	spin_lock_init(&dp->irq_lock);

	if (!IS_ALIGNED(dp->md_base, SZ_32M))
		return ERR_PTR(-EINVAL);

	dp->ao = devm_platform_ioremap_resource_byname(pdev, "dpmaif-ao");
	if (IS_ERR(dp->ao))
		return ERR_CAST(dp->ao);
	dp->pd = devm_platform_ioremap_resource_byname(pdev, "dpmaif-pd");
	if (IS_ERR(dp->pd))
		return ERR_CAST(dp->pd);

	dp->clks[0].id = "dpmaif";
	dp->clks[1].id = "dpmaif-bus";
	dp->clks[2].id = "dpmaif-26m";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(dp->clks), dp->clks);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret,
					     "failed to get the DPMAIF clocks\n"));

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ERR_PTR(ret);

	dp->irq = platform_get_irq_byname(pdev, "dpmaif");
	if (dp->irq < 0)
		return ERR_PTR(dp->irq);
	ret = devm_request_irq(dev, dp->irq, dp_irq, IRQF_NO_AUTOEN, "dpmaif", dp);
	if (ret)
		return ERR_PTR(ret);

	dp->napi_dev = alloc_netdev_dummy(0);
	if (!dp->napi_dev)
		return ERR_PTR(-ENOMEM);
	netif_napi_add(dp->napi_dev, &dp->napi, dp_poll);

	return dp;
}

void ccci_dpmaif_exit(struct mtk_dpmaif *dp)
{
	dp_links_remove(dp);
	netif_napi_del(&dp->napi);
	free_netdev(dp->napi_dev);
}
