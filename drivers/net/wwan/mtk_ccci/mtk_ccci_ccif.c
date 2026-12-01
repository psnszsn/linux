// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem: CCIF mailbox and shared memory rings
 *
 * The CCIF is a doorbell between the AP and the modem: 24 channels, a
 * 512-byte SRAM and an interrupt per direction. Channels 0-14 announce
 * packets in the ring buffer of the same queue in shared memory, channel
 * 15 carries the boot handshake in the SRAM and channels 16-21 the
 * exception handshake.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "mtk_ccci.h"
#include "mtk_ccci_regs.h"

#define PKG_HEADER		0xaabbaabb
#define PKG_FOOTER		0xccddeeff
#define PKG_OVERHEAD		16

/* Packets handled per queue before the work yields */
#define RX_BUDGET		64

/* Settling time of the CCIF4/5 modem side power controls */
#define CCIF_OFF_DELAY_US	1000

/* Software reset of the CCIF, then its SRAM, with the debug area at its end */
void ccci_ccif_hw_reset(struct mtk_ccci *ccci)
{
	const struct ccci_smem_region *mdss =
		&ccci->layout.rgn[SMEM_USER_RAW_MDSS_DBG];
	unsigned int i;

	regmap_write(ccci->infracfg, INFRACFG_RST_SET, INFRACFG_RST_CCIF);
	regmap_write(ccci->infracfg, INFRACFG_RST_CLR, INFRACFG_RST_CCIF);

	for (i = 0; i < CCIF_SRAM_SIZE / 4; i++) {
		writel(0, ccci->ccif_ap + APCCIF_CHDATA + 4 * i);
		writel(0, ccci->ccif_md + APCCIF_CHDATA + 4 * i);
	}

	writel(CCIF_SRAM_MDSS_MAGIC, ccci->ccif_ap + CCIF_SRAM_MDSS_DBG);
	writel(mdss->md_addr, ccci->ccif_ap + CCIF_SRAM_MDSS_DBG + 4);
	writel(mdss->size, ccci->ccif_ap + CCIF_SRAM_MDSS_DBG + 8);
}

int ccci_ccif_clocks_on(struct mtk_ccci *ccci)
{
	int ret;

	while (ccci->ccif_clks_on < ARRAY_SIZE(ccci->ccif_clks)) {
		ret = clk_prepare_enable(ccci->ccif_clks[ccci->ccif_clks_on].clk);
		if (ret)
			return ret;
		ccci->ccif_clks_on++;
	}

	return 0;
}

/*
 * The CCIF4 and CCIF5 connect the modem with the Wi-Fi and the Bluetooth
 * of the connectivity subsystem, for their coexistence. Their modem sides
 * are only clocked through the AP: before gating them, drop their ready
 * and power state and acknowledge whatever is pending in both directions.
 * A message of the modem that the other side never took, such as the one
 * the modem sends to the Wi-Fi when it starts, keeps the CCIF requesting
 * the 26 MHz clock and the other SPM resources after the modem is off,
 * which keeps the system out of its deep sleep states.
 */
void ccci_ccif_clocks_off(struct mtk_ccci *ccci)
{
	unsigned int i;

	for (i = 0; i < ccci->ccif_clks_on; i++) {
		if (i >= 4) {
			bool ccif4 = i == 4;

			regmap_write(ccci->infracfg_ao, INFRA_AO_PCCIF_CTRL,
				     INFRA_AO_PCCIF_OFF);
			fsleep(CCIF_OFF_DELAY_US);
			writel(0xff, (ccif4 ? ccci->ccif4_ap : ccci->ccif5_ap) +
			       APCCIF_ACK);
			writel(0xff, (ccif4 ? ccci->ccif4_md : ccci->ccif5_md) +
			       APCCIF_ACK);
			mb();	/* acknowledged before the clock stops */
		}
		clk_disable_unprepare(ccci->ccif_clks[i].clk);
	}
	ccci->ccif_clks_on = 0;
}

/*
 * No driver here takes the coexistence messages of the modem on the CCIF4
 * and CCIF5 (the Wi-Fi and Bluetooth drivers do not use them). Left
 * pending, they keep the CCIF requesting the 26 MHz clock and VCORE, and
 * the system cannot reach its deep sleep states while the modem runs:
 * drop them before sleeping.
 */
void ccci_ccif_drop_conn_msgs(struct mtk_ccci *ccci)
{
	void __iomem *ap[] = { ccci->ccif4_ap, ccci->ccif5_ap };
	unsigned int i;
	u32 ch;

	/* Their modem sides are clocked from the fifth CCIF clock on */
	for (i = 0; i < ARRAY_SIZE(ap) && 4 + i < ccci->ccif_clks_on; i++) {
		ch = readl(ap[i] + APCCIF_RCHNUM);
		if (ch)
			writel(ch, ap[i] + APCCIF_ACK);
	}
}

static void ccci_queue_rx(struct mtk_ccci *ccci)
{
	if (!READ_ONCE(ccci->stopping) && !READ_ONCE(ccci->pm_suspended))
		queue_work(ccci->wq, &ccci->rx_work);
}

void ccci_kick_rx(struct mtk_ccci *ccci, unsigned long queues)
{
	unsigned long flags;

	spin_lock_irqsave(&ccci->irq_lock, flags);
	ccci->pending |= queues;
	spin_unlock_irqrestore(&ccci->irq_lock, flags);
	ccci_queue_rx(ccci);
}

irqreturn_t ccci_ccif_isr(int irq, void *data)
{
	struct mtk_ccci *ccci = data;
	u32 ch = readl(ccci->ccif_ap + APCCIF_RCHNUM);

	writel(ch & GENMASK(CCIF_CHANNELS - 1, 0), ccci->ccif_ap + APCCIF_ACK);

	spin_lock(&ccci->irq_lock);
	ccci->pending |= ch;
	ccci->seen |= ch;
	if (READ_ONCE(ccci->pm_suspended))
		ccci->wake_ch |= ch;
	spin_unlock(&ccci->irq_lock);

	pm_wakeup_event(ccci->dev, CCCI_WAKEUP_MS);
	ccci_queue_rx(ccci);

	return IRQ_HANDLED;
}

irqreturn_t ccci_wdt_isr(int irq, void *data)
{
	struct mtk_ccci *ccci = data;

	if (atomic_xchg(&ccci->wdt_irq_on, 0))
		disable_irq_nosync(irq);
	atomic_set(&ccci->wdt_fired, 1);
	wake_up_all(&ccci->wait);

	pm_wakeup_event(ccci->dev, CCCI_WAKEUP_MS);
	ccci_queue_rx(ccci);

	return IRQ_HANDLED;
}

static void __iomem *ccci_ring(struct mtk_ccci *ccci, unsigned int q)
{
	if (ccci->exp_mode)
		return ccci->ccism_exp + ccci->ring[1][q].off;

	return ccci->ccism + ccci->ring[0][q].off;
}

static void ccci_ring_read(void __iomem *buf, u32 pos, u32 len, u32 size,
			   void *dst)
{
	u32 first = min(len, size - pos);

	memcpy_fromio(dst, buf + pos, first);
	if (len > first)
		memcpy_fromio(dst + first, buf, len - first);
}

static void ccci_ring_write(void __iomem *buf, u32 pos, u32 len, u32 size,
			    const void *src)
{
	u32 first = min(len, size - pos);

	memcpy_toio(buf + pos, src, first);
	if (len > first)
		memcpy_toio(buf, src + first, len - first);
}

/* Ring the doorbell of a channel, unless the modem has not taken it yet */
void ccci_ccif_send(struct mtk_ccci *ccci, unsigned int ch)
{
	u32 busy = readl(ccci->ccif_ap + APCCIF_BUSY);

	if (busy & BIT(ch))
		return;

	writel(BIT(ch), ccci->ccif_ap + APCCIF_BUSY);
	writel(ch, ccci->ccif_ap + APCCIF_TCHNUM);
}

/*
 * Write a packet into the TX ring of queue @q and ring its doorbell.
 * Called with ring_lock held.
 */
int ccci_ring_tx(struct mtk_ccci *ccci, unsigned int q, struct ccci_header *h,
		 const void *body, u32 len)
{
	const struct ccci_ring *ring = &ccci->ring[ccci->exp_mode][q];
	void __iomem *rb = ccci_ring(ccci, q);
	void __iomem *buf = rb + RB_BUF + ring->rx_size;
	u32 size = ring->tx_size;
	u32 plen = CCCI_HEADER_LEN + len, need = ALIGN(plen + PKG_OVERHEAD, 8);
	__le32 pkg_head[2] = { cpu_to_le32(PKG_HEADER), cpu_to_le32(plen) };
	__le32 pkg_foot[2] = { cpu_to_le32(PKG_FOOTER), cpu_to_le32(PKG_FOOTER) };
	u16 ch = le16_to_cpu(h->channel), seq;
	u32 read, write, space;

	lockdep_assert_held(&ccci->ring_lock);

	if (!size || ch >= CCCI_CHANNELS)
		return -EINVAL;
	if (need >= size)
		return -EMSGSIZE;

	read = readl(rb + RB_TX_READ);
	write = readl(rb + RB_TX_WRITE);
	if (read >= size || write >= size)
		return -EIO;

	if (read == write)
		space = size - 1;
	else if (read < write)
		space = size - write - 1 + read;
	else
		space = read - write - 1;
	if (need > space)
		return -EAGAIN;

	/* Once booted, the modem does not check the order of FS and RPC */
	seq = ccci->tx_seq[ch]++ & 0x7fff;
	if (!((ch == CCCI_FS_TX || ch == CCCI_RPC_TX) && ccci->hs2))
		seq |= 0x8000;
	h->seq = cpu_to_le16(seq);

	ccci_ring_write(buf, write, sizeof(pkg_head), size, pkg_head);
	write = (write + sizeof(pkg_head)) % size;
	ccci_ring_write(buf, write, CCCI_HEADER_LEN, size, h);
	if (len)
		ccci_ring_write(buf, (write + CCCI_HEADER_LEN) % size, len, size,
				body);
	write = (write + ALIGN(plen, 8)) % size;
	ccci_ring_write(buf, write, sizeof(pkg_foot), size, pkg_foot);
	write = (write + sizeof(pkg_foot)) % size;

	mb();	/* packet visible before the write index */
	writel(write, rb + RB_TX_WRITE);
	mb();	/* write index visible before the doorbell */
	ccci_ccif_send(ccci, q);

	return 0;
}

static bool ccci_ring_rx(struct mtk_ccci *ccci, unsigned int q)
{
	void __iomem *rb, *buf;
	bool exp, more = false;
	u8 *pkt = NULL;
	u32 size;
	int n;

	mutex_lock(&ccci->ring_lock);
	exp = ccci->exp_mode;
	if (ccci->stopping || ccci->pm_suspended || ccci->ring_broken[exp][q])
		goto out;

	rb = ccci_ring(ccci, q);
	buf = rb + RB_BUF;
	size = ccci->ring[exp][q].rx_size;
	if (!size)
		goto out;

	for (n = 0; ; n++) {
		u32 read = readl(rb + RB_RX_READ), write = readl(rb + RB_RX_WRITE);
		__le32 head[2], foot[2];
		struct ccci_header h;
		u32 avail, plen, pkglen;

		if (n == RX_BUDGET) {
			more = true;
			break;
		}
		if (read >= size || write >= size) {
			dev_err(ccci->dev, "queue %u: corrupt ring indexes\n", q);
			ccci->ring_broken[exp][q] = true;
			break;
		}

		avail = write >= read ? write - read : size - read + write;
		if (avail < PKG_OVERHEAD + CCCI_HEADER_LEN)
			break;

		ccci_ring_read(buf, read, sizeof(head), size, head);
		plen = le32_to_cpu(head[1]);
		if (le32_to_cpu(head[0]) != PKG_HEADER ||
		    plen < CCCI_HEADER_LEN || plen > CCCI_MAX_PACKET) {
			dev_err(ccci->dev, "queue %u: corrupt packet\n", q);
			ccci->ring_broken[exp][q] = true;
			break;
		}

		/* The modem may still be writing it */
		pkglen = ALIGN(plen + PKG_OVERHEAD, 8);
		if (pkglen > avail)
			break;

		ccci_ring_read(buf, (read + pkglen - sizeof(foot)) % size,
			       sizeof(foot), size, foot);
		if (le32_to_cpu(foot[0]) != PKG_FOOTER ||
		    le32_to_cpu(foot[1]) != PKG_FOOTER) {
			dev_err(ccci->dev, "queue %u: corrupt packet\n", q);
			ccci->ring_broken[exp][q] = true;
			break;
		}

		kfree(pkt);
		pkt = kmalloc(plen, GFP_KERNEL);
		if (!pkt)
			break;
		ccci_ring_read(buf, (read + sizeof(head)) % size, plen, size, pkt);
		memcpy(&h, pkt, sizeof(h));

		/* Tell what the modem had to say when it woke the system */
		if (ccci->wake_log) {
			u16 wch = le16_to_cpu(h.channel);

			ccci->wake_log--;
			dev_info(ccci->dev, "wakeup: queue %u channel %u len %u msg %#x arg %#x %*pE\n",
				 q, wch, plen, le32_to_cpu(h.data[1]),
				 le32_to_cpu(h.reserved),
				 wch == CCCI_AT_RX ? (int)min_t(u32, plen - CCCI_HEADER_LEN, 64) : 0,
				 pkt + CCCI_HEADER_LEN);
		}

		/* A service that cannot take it now keeps it in the ring */
		if (!ccci_port_rx(ccci, &h, pkt, plen))
			break;

		writel(ALIGN(read + plen + PKG_OVERHEAD, 8) % size,
		       rb + RB_RX_READ);

		if (le16_to_cpu(h.channel) == CCCI_CONTROL_RX)
			ccci_control_rx(ccci, q, &h, pkt + CCCI_HEADER_LEN,
					plen - CCCI_HEADER_LEN);
	}

out:
	mutex_unlock(&ccci->ring_lock);
	kfree(pkt);

	return more;
}

static const char * const ccci_ee_channels[] = {
	[D2H_EXCEPTION_INIT] = "init",
	[D2H_EXCEPTION_INIT_DONE] = "init done",
	[D2H_EXCEPTION_CLEARQ_DONE] = "queues cleared",
	[D2H_EXCEPTION_ALLQ_RESET] = "queues reset",
	[AP_MD_SEQ_ERROR] = "sequence error",
};

void ccci_rx_work(struct work_struct *work)
{
	struct mtk_ccci *ccci = container_of(work, struct mtk_ccci, rx_work);
	unsigned long ch, flags;
	unsigned int i;

	/* In system sleep, events wait for the resume */
	spin_lock_irqsave(&ccci->irq_lock, flags);
	if (READ_ONCE(ccci->pm_suspended)) {
		spin_unlock_irqrestore(&ccci->irq_lock, flags);
		return;
	}
	ch = ccci->pending;
	ccci->pending = 0;
	spin_unlock_irqrestore(&ccci->irq_lock, flags);

	if (atomic_read(&ccci->wdt_fired) && !test_bit(CCCI_FAILED, &ccci->flags)) {
		dev_err(ccci->dev, "modem watchdog\n");
		ccci_fail(ccci);
	}

	if (ch & BIT(D2H_SRAM))
		ccci_hs1_rx(ccci);

	for (i = D2H_EXCEPTION_INIT; i <= AP_MD_SEQ_ERROR; i++) {
		if (!(ch & BIT(i)) || i == AP_MD_PEER_WAKEUP)
			continue;
		dev_err(ccci->dev, "modem exception: %s\n", ccci_ee_channels[i]);
		ccci_exception(ccci);
	}

	if ((ch & BIT(D2H_EXCEPTION_INIT)) && !READ_ONCE(ccci->stopping) &&
	    !test_and_set_bit(CCCI_EE_STARTED, &ccci->flags))
		queue_work(ccci->ee_wq, &ccci->ee_work);

	for (i = 0; i < D2H_SRAM; i++)
		if ((ch & BIT(i)) && ccci_ring_rx(ccci, i))
			ccci_kick_rx(ccci, BIT(i));
}

/* Retry services that found their TX ring full */
void ccci_rpc_retry_work(struct work_struct *work)
{
	struct mtk_ccci *ccci = container_of(to_delayed_work(work),
					     struct mtk_ccci, rpc_retry);

	if (!READ_ONCE(ccci->ee) && !READ_ONCE(ccci->pm_suspended))
		ccci_kick_rx(ccci, BIT(CCCI_TXQ_SYSTEM) | BIT(CCCI_TXQ_RPC));
}

/* Switch to the exception rings, called with ring_lock held */
void ccci_rings_exception(struct mtk_ccci *ccci)
{
	unsigned int q;

	lockdep_assert_held(&ccci->ring_lock);

	ccci->exp_mode = true;
	for (q = 0; q < CCCI_QUEUES; q++) {
		void __iomem *rb = ccci_ring(ccci, q);

		writel(0, rb + RB_RX_READ);
		writel(0, rb + RB_RX_WRITE);
		writel(0, rb + RB_TX_READ);
		writel(0, rb + RB_TX_WRITE);
	}
	memset(ccci->tx_seq, 0, sizeof(ccci->tx_seq));
}

/* All rings empty in both directions, called with ring_lock held */
bool ccci_rings_idle(struct mtk_ccci *ccci)
{
	unsigned int q;

	for (q = 0; q < CCCI_QUEUES; q++) {
		void __iomem *rb = ccci_ring(ccci, q);

		if (readl(rb + RB_RX_READ) != readl(rb + RB_RX_WRITE) ||
		    readl(rb + RB_TX_READ) != readl(rb + RB_TX_WRITE))
			return false;
	}

	return true;
}
