// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem: WWAN ports and modem services
 *
 * The file system port carries the requests of the modem for its NVRAM
 * files to a user space daemon, and opening it starts the modem. The AT
 * port appears once the modem is ready.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/device.h>
#include <linux/skbuff.h>
#include <linux/unaligned.h>
#include <linux/wwan.h>

#include "mtk_ccci.h"

/* Fragmented FS request or response, more frames follow */
#define CCCI_FS_FRAGMENT	BIT(31)
#define CCCI_FS_RESPONSE	0xffff0000

/* SYSTEM: the modem asks for the TX power (SWTP) mode */
#define MD_SW_TX_POWER_QUERY	0x110
#define MD_SW_MD1_TX_POWER	0x10e

static bool ccci_ready(struct mtk_ccci *ccci)
{
	return READ_ONCE(ccci->hs2) && !READ_ONCE(ccci->ee) &&
	       !READ_ONCE(ccci->stopping);
}

static int ccci_fs_start(struct wwan_port *port)
{
	return ccci_session_start(wwan_port_get_drvdata(port));
}

static void ccci_fs_stop(struct wwan_port *port)
{
	ccci_session_stop(wwan_port_get_drvdata(port));
}

/* A response of the daemon, which must answer an outstanding request */
static int ccci_fs_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct mtk_ccci *ccci = wwan_port_get_drvdata(port);
	struct ccci_header *h;
	u32 len = skb->len, slot;
	int ret;

	if (len < CCCI_HEADER_LEN + 4 || len > CCCI_MAX_PACKET)
		return -EMSGSIZE;
	if (skb_linearize(skb))
		return -ENOMEM;

	h = (struct ccci_header *)skb->data;
	slot = le32_to_cpu(h->reserved);
	if (le16_to_cpu(h->channel) != CCCI_FS_TX ||
	    le32_to_cpu(h->data[1]) != len || slot >= CCCI_FS_SLOTS)
		return -EINVAL;

	mutex_lock(&ccci->ring_lock);
	if (ccci->pm_suspended) {
		ret = -EAGAIN;
	} else if (!ccci->rt_sent || ccci->ee || ccci->stopping) {
		ret = -ENETDOWN;
	} else if (!(ccci->fs_pending & ccci->fs_complete & BIT(slot)) ||
		   get_unaligned_le32(skb->data + CCCI_HEADER_LEN) !=
		   (ccci->fs_opcode[slot] | CCCI_FS_RESPONSE)) {
		ret = -EPROTO;
	} else {
		ret = ccci_ring_tx(ccci, CCCI_TXQ_FS, h, skb->data + CCCI_HEADER_LEN,
				   len - CCCI_HEADER_LEN);
		if (!ret && !(le32_to_cpu(h->data[0]) & CCCI_FS_FRAGMENT)) {
			ccci->fs_pending &= ~BIT(slot);
			ccci->fs_complete &= ~BIT(slot);
			/* A next request on this slot may wait in the ring */
			ccci_kick_rx(ccci, BIT(CCCI_TXQ_FS));
		}
	}
	mutex_unlock(&ccci->ring_lock);

	if (!ret)
		consume_skb(skb);

	return ret;
}

static const struct wwan_port_ops ccci_fs_port_ops = {
	.start = ccci_fs_start,
	.stop = ccci_fs_stop,
	.tx = ccci_fs_tx,
};

struct wwan_port *ccci_fs_port_create(struct mtk_ccci *ccci)
{
	struct wwan_port_caps caps = { .frag_len = CCCI_MAX_PACKET };

	return wwan_create_port(ccci->dev, WWAN_PORT_CCCI_FS, &ccci_fs_port_ops,
				&caps, ccci);
}

static int ccci_at_start(struct wwan_port *port)
{
	struct mtk_ccci *ccci = wwan_port_get_drvdata(port);
	int ret = -ENETDOWN;

	mutex_lock(&ccci->ring_lock);
	if (ccci_ready(ccci)) {
		ccci->at_open = true;
		ret = 0;
	}
	mutex_unlock(&ccci->ring_lock);

	return ret;
}

/* What the modem sends while the port is closed is dropped */
static void ccci_at_stop(struct wwan_port *port)
{
	struct mtk_ccci *ccci = wwan_port_get_drvdata(port);

	mutex_lock(&ccci->ring_lock);
	ccci->at_open = false;
	mutex_unlock(&ccci->ring_lock);
}

static int ccci_at_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct mtk_ccci *ccci = wwan_port_get_drvdata(port);
	struct ccci_header h = {
		.data[1] = cpu_to_le32(CCCI_HEADER_LEN + skb->len),
		.channel = cpu_to_le16(CCCI_AT_TX),
	};
	int ret;

	if (skb->len > CCCI_MTU)
		return -EMSGSIZE;

	mutex_lock(&ccci->ring_lock);
	if (ccci->pm_suspended)
		ret = -EAGAIN;
	else if (ccci_ready(ccci))
		ret = ccci_ring_tx(ccci, CCCI_TXQ_AT, &h, skb->data, skb->len);
	else
		ret = -ENETDOWN;
	mutex_unlock(&ccci->ring_lock);

	if (!ret)
		consume_skb(skb);

	return ret;
}

static const struct wwan_port_ops ccci_at_port_ops = {
	.start = ccci_at_start,
	.stop = ccci_at_stop,
	.tx = ccci_at_tx,
};

/* Called with ring_lock held, once the modem is ready */
int ccci_at_port_create(struct mtk_ccci *ccci)
{
	struct wwan_port *port;

	if (ccci->at_port)
		return 0;

	port = wwan_create_port(ccci->dev, WWAN_PORT_AT, &ccci_at_port_ops,
				NULL, ccci);
	if (IS_ERR(port))
		return PTR_ERR(port);

	ccci->at_port = port;

	return 0;
}

/*
 * The AT port goes when the session ends. The session ends with the lock
 * of the file system port held, a lock of the same class as the one
 * removing the AT port takes: remove it from a work item instead. The next
 * session queues its boot after it, on the same ordered workqueue.
 */
void ccci_at_port_remove(struct mtk_ccci *ccci)
{
	queue_work(ccci->ctrl_wq, &ccci->at_remove_work);
}

void ccci_at_remove_work(struct work_struct *work)
{
	struct mtk_ccci *ccci = container_of(work, struct mtk_ccci,
					     at_remove_work);
	struct wwan_port *port;

	mutex_lock(&ccci->ring_lock);
	port = ccci->at_port;
	ccci->at_port = NULL;
	mutex_unlock(&ccci->ring_lock);

	if (port)
		wwan_remove_port(port);
}

/* DIAGNOSTIC: what the modem sends that no service takes */
static void ccci_port_dropped(struct mtk_ccci *ccci, const struct ccci_header *h,
			      const u8 *pkt, u32 len)
{
	u32 blen = len > CCCI_HEADER_LEN ? len - CCCI_HEADER_LEN : 0;

	dev_info_ratelimited(ccci->dev, "dropped: channel %u len %u data %#x %#x arg %#x %*ph\n",
			     le16_to_cpu(h->channel), len, le32_to_cpu(h->data[0]),
			     le32_to_cpu(h->data[1]), le32_to_cpu(h->reserved),
			     (int)min_t(u32, blen, 32), pkt + CCCI_HEADER_LEN);
}

/* SWTP: the board runs a fixed TX power mode */
static bool ccci_system_rx(struct mtk_ccci *ccci, const struct ccci_header *h,
			   const u8 *pkt, u32 len)
{
	struct ccci_header reply = {
		.data = { cpu_to_le32(CCCI_MAGIC), cpu_to_le32(MD_SW_MD1_TX_POWER) },
		.channel = cpu_to_le16(CCCI_SYSTEM_TX),
		.reserved = cpu_to_le32(ccci->board->swtp_mode),
	};

	if (le32_to_cpu(h->data[0]) != CCCI_MAGIC ||
	    le32_to_cpu(h->data[1]) != MD_SW_TX_POWER_QUERY ||
	    len != CCCI_HEADER_LEN) {
		ccci_port_dropped(ccci, h, pkt, len);
		return true;
	}

	if (ccci_ring_tx(ccci, CCCI_TXQ_SYSTEM, &reply, NULL, 0) == -EAGAIN) {
		mod_delayed_work(ccci->wq, &ccci->rpc_retry,
				 msecs_to_jiffies(CCCI_TX_RETRY_MS));
		return false;
	}

	return true;
}

static bool ccci_fs_rx(struct mtk_ccci *ccci, const struct ccci_header *h,
		       const u8 *pkt, u32 len)
{
	u32 slot = le32_to_cpu(h->reserved), op;
	struct sk_buff *skb;

	if (len < CCCI_HEADER_LEN + 4 || slot >= CCCI_FS_SLOTS)
		goto invalid;
	op = get_unaligned_le32(pkt + CCCI_HEADER_LEN);
	if (op & CCCI_FS_RESPONSE)
		goto invalid;

	/* The previous request of this slot is not answered yet */
	if ((ccci->fs_pending & BIT(slot)) &&
	    (ccci->fs_opcode[slot] != op || (ccci->fs_complete & BIT(slot))))
		return false;

	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return false;
	skb_put_data(skb, pkt, len);

	ccci->fs_pending |= BIT(slot);
	ccci->fs_opcode[slot] = op;
	if (!(le32_to_cpu(h->data[0]) & CCCI_FS_FRAGMENT))
		ccci->fs_complete |= BIT(slot);

	wwan_port_rx(ccci->fs_port, skb);

	return true;

invalid:
	dev_warn_ratelimited(ccci->dev, "invalid file system request\n");
	return true;
}

static void ccci_at_rx(struct mtk_ccci *ccci, const u8 *pkt, u32 len)
{
	struct sk_buff *skb;

	if (!ccci->at_port || !ccci->at_open || len <= CCCI_HEADER_LEN) {
		dev_info_ratelimited(ccci->dev, "dropped: AT len %u (port %s) %*pE\n", len,
				     ccci->at_open ? "open" : "closed",
				     (int)min_t(u32, len > CCCI_HEADER_LEN ? len - CCCI_HEADER_LEN : 0, 64),
				     pkt + CCCI_HEADER_LEN);
		return;
	}

	skb = alloc_skb(len - CCCI_HEADER_LEN, GFP_KERNEL);
	if (!skb)
		return;
	skb_put_data(skb, pkt + CCCI_HEADER_LEN, len - CCCI_HEADER_LEN);
	wwan_port_rx(ccci->at_port, skb);
}

/*
 * Deliver a received packet. Returns false to keep the packet in its ring
 * when the service cannot take it yet. Called with ring_lock held.
 */
bool ccci_port_rx(struct mtk_ccci *ccci, const struct ccci_header *h,
		  const u8 *pkt, u32 len)
{
	switch (le16_to_cpu(h->channel)) {
	case CCCI_SYSTEM_RX:
		return ccci_system_rx(ccci, h, pkt, len);
	case CCCI_RPC_RX:
		return ccci_rpc_rx(ccci, h, pkt + CCCI_HEADER_LEN,
				   len - CCCI_HEADER_LEN);
	case CCCI_FS_RX:
		return ccci_fs_rx(ccci, h, pkt, len);
	case CCCI_AT_RX:
		ccci_at_rx(ccci, pkt, len);
		return true;
	case CCCI_CONTROL_RX:
		return true;
	default:
		ccci_port_dropped(ccci, h, pkt, len);
		return true;
	}
}
