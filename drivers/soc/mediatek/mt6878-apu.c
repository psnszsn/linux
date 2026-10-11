// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU microcontroller driver
 *
 * The APU has a RISC-V microcontroller that controls the APU power. The boot
 * loader loads its firmware; the secure firmware starts it on request, but
 * only for a limited time after power-on. Once running, the microcontroller
 * powers the APU down when it is idle, which is what lets the SPM put INFRA
 * to sleep.
 *
 * The microcontroller reads a configuration buffer and exchanges messages
 * with the host through a shared buffer, both at fixed addresses behind bank
 * 0 of the APU IOMMU, and signals the host through a mailbox. The secure
 * world (GenieZone) serves the microcontroller's view of that IOMMU from
 * the host page table once the pages have been shared with it.
 *
 * The host must never write the APU power controller (RPC) registers, which
 * resets the SoC, and must not access the APU while its vcore is off: power
 * changes go through the secure firmware and the RPC is only polled.
 *
 * Message protocol and boot sequence from the MediaTek MT6878 APU driver.
 */

#include <clocksource/arm_arch_timer.h>
#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/io-pgtable.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sched/clock.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mt6878-lpm.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/string.h>
#include <linux/unaligned.h>

/* SPM to APU handshake */
#define SPM2APU_CON			0x414
#define SPM2APU_VCORE_ACK		BIT(8)

/* Remote power controller, read only */
#define RPC_STATUS			0x14
#define RPC_STATUS_SLEEP		BIT(0)
#define RPC_TOP_INIT			0x34
#define RPC_TOP_INIT_READY		BIT(13)
#define RPC_INTF_RDY			0x44
#define RPC_INTF_PWR_RDY		BIT(0)
#define RPC_PWR_ACK			0x48
#define RPC_PWR_ACK_MASK		GENMASK(1, 0)

/* Mailbox: message headers are id, length, serial number and checksum. */
#define MBOX_INBOX			0x00
#define MBOX_OUTBOX			0x20
#define MBOX_HDR_ID			0x0
#define MBOX_HDR_LEN			0x4
#define MBOX_HDR_SERIAL			0x8
#define MBOX_HDR_CSUM			0xc
#define MBOX_CONF_ADDR			0x48
#define MBOX_INBOX_STA			0xc0
#define MBOX_OUTBOX_STA			0xc4
#define MBOX_INBOX_MASK			0xd0
#define MBOX_INBOX_MASK_SLOT3		0xfffffff7	/* only slot 3 is used */
#define MBOX_SLOTS			GENMASK(7, 0)

/* APU IOMMU bank 0 */
#define IOMMU_PT_BASE_ADDR		0x000
#define IOMMU_CTRL_REG			0x110
#define IOMMU_CTRL_EN			0x22
#define IOMMU_IVRP_PADDR		0x114
#define IOMMU_INT_CONTROL0		0x120
#define IOMMU_INT_CONTROL0_EN		0x63
#define IOMMU_INT_MAIN_CONTROL		0x124
#define IOMMU_INT_MAIN_CONTROL_EN	0x1fbf

/* Addresses of the shared buffers as the microcontroller sees them */
#define APU_IOVA_CONF			0xffef9000
#define APU_IOVA_IPI			0xffef6000
#define APU_IOVA_LOG			0xffc00000
#define APU_LOG_SIZE			SZ_1M

/*
 * The configuration and message buffers share a 1 MiB buffer, as GenieZone
 * is given whole 1 MiB regions: configuration at 0, messages at 4 KiB.
 */
#define APU_SHARED_SIZE			SZ_1M
#define APU_SHARED_IPI			SZ_4K

/* Shared message buffer: microcontroller to host at 0, host to it at 0x100 */
#define IPI_UC_TO_HOST			0x0
#define IPI_HOST_TO_UC			0x100
#define IPI_PAYLOAD_MAX			256

/* Configuration buffer */
#define CONF_MAGIC			0xc0de0101
#define CONF_VERSION			1
#define CONF_ENTRY_TABLE		0x34
#define CONF_SIZE			0x250
#define CONF_TIMESYNC_CLOCK		0x1c
#define CONF_TIMESYNC_NS		0x24
#define CONF_TIMESYNC_TICKS		0x2c
/* Entries, listed in the entry table; entries 2, 4 and 5 stay zero */
#define CONF_IPI_HOST_TO_UC		0x4c
#define CONF_IPI_UC_TO_HOST		0x54
#define CONF_LOGGER			0x5c
#define CONF_ENTRY2			0xd4
#define CONF_SW_LOGGER			0xe4
#define CONF_ENTRY4			0xfc
#define CONF_ENTRY5			0x200

/* Messages */
#define IPI_ID_INIT			0
#define IPI_ID_DEEPIDLE			2
#define IPI_ID_TIMESYNC			10

#define DEEPIDLE_LOCK			0x5a00
#define DEEPIDLE_UNLOCK			0x5a01
#define DEEPIDLE_POWER_OFF		0x5a02

/* Secure firmware calls */
#define APU_PWR_RCX			26
#define APU_PWR_RCX_SEL			0
#define APU_PWR_RCX_WAKE		1
#define APU_PWR_RCX_CG			2
#define APU_CE_EXCEPTION_INIT		29
#define APU_DEVAPC_INIT			7
#define APU_SETUP_APUMMU		30
#define APU_RESET_MP			9
#define APU_SETUP_BOOT			10
#define APU_START_MP			11

#define IOMMU_SEC_BK_INIT		0x01000400

/* GenieZone calls on its APU IOMMU table */
#define GZ_SHARE_REGION			0xbb00ffa5
#define GZ_SYNC_MAP			0xbb00ffa7
#define GZ_APU_TABLE			1
#define GZ_PFN_SHIFT			12

struct mt6878_apu {
	struct device *dev;
	struct regmap *spm;
	void __iomem *mbox;
	void __iomem *rpc;
	void __iomem *iommu;

	u32 *conf;
	dma_addr_t conf_dma;
	void *ipi;
	dma_addr_t ipi_dma;
	dma_addr_t log_dma;
	u32 ttbr;

	/* serializes the message handling against the boot */
	struct mutex lock;
	u32 tx_serial;
	bool booted;
	bool online;
	bool deepidle_locked;
};

static long mt6878_apu_smc(u32 op, u32 arg)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, op, arg, 0, 0, 0, 0, 0, &res);

	return res.a0;
}

static void mt6878_apu_gz_smc(u32 func, unsigned long arg0, unsigned long arg1)
{
	struct arm_smccc_res res;

	arm_smccc_smc(func, arg0, arg1, GZ_APU_TABLE, 0, 0, 0, 0, &res);
}

static bool mt6878_apu_vcore_on(struct mt6878_apu *apu)
{
	u32 val;

	return !regmap_read(apu->spm, SPM2APU_CON, &val) &&
	       (val & SPM2APU_VCORE_ACK);
}

/* Power the APU top on through the secure firmware and wait for the RPC. */
static int mt6878_apu_power_on(struct mt6878_apu *apu)
{
	long ret;
	u32 val;

	ret = mt6878_apu_smc(APU_PWR_RCX, APU_PWR_RCX_SEL);
	if (ret < 0)
		return -EIO;

	ret = mt6878_apu_smc(APU_PWR_RCX, APU_PWR_RCX_WAKE);
	if (ret < 0)
		return -EIO;

	ret = readl_poll_timeout(apu->rpc + RPC_INTF_RDY, val,
				 val & RPC_INTF_PWR_RDY, 100, 100 * USEC_PER_MSEC);
	if (ret)
		return ret;

	ret = readl_poll_timeout(apu->rpc + RPC_TOP_INIT, val,
				 val & RPC_TOP_INIT_READY, 100,
				 100 * USEC_PER_MSEC);
	if (ret)
		return ret;

	/* The power acknowledge is only waited for, as the stock driver does. */
	readl_poll_timeout(apu->rpc + RPC_PWR_ACK, val, val & RPC_PWR_ACK_MASK,
			   100, 100 * USEC_PER_MSEC);

	ret = mt6878_apu_smc(APU_PWR_RCX, APU_PWR_RCX_CG);

	return ret < 0 ? -EIO : 0;
}

/* After its power-off request, the microcontroller takes the APU down. */
static void mt6878_apu_power_off_wait(struct mt6878_apu *apu)
{
	u32 val;

	if (!mt6878_apu_vcore_on(apu))
		return;

	if (readl_poll_timeout(apu->rpc + RPC_INTF_RDY, val,
			       !(val & RPC_INTF_PWR_RDY), 50,
			       500 * USEC_PER_MSEC))
		return;

	readl_poll_timeout(apu->rpc + RPC_STATUS, val, val & RPC_STATUS_SLEEP,
			   50, 10 * USEC_PER_MSEC);
}

/* 64-bit fields of the configuration buffer are only 32-bit aligned. */
static void mt6878_apu_conf_write64(struct mt6878_apu *apu, unsigned int offset,
				    u64 val)
{
	apu->conf[offset / 4] = lower_32_bits(val);
	apu->conf[offset / 4 + 1] = upper_32_bits(val);
}

/* The APU timestamps with the system counter. */
static void mt6878_apu_timesync(struct mt6878_apu *apu)
{
	u32 rate = arch_timer_get_rate();
	u64 now = sched_clock();
	u64 cnt = arch_timer_read_counter();

	mt6878_apu_conf_write64(apu, CONF_TIMESYNC_CLOCK, now);
	mt6878_apu_conf_write64(apu, CONF_TIMESYNC_NS,
				mul_u64_u32_div(cnt, NSEC_PER_SEC, rate) - now);
	mt6878_apu_conf_write64(apu, CONF_TIMESYNC_TICKS,
				cnt - mul_u64_u32_div(now, rate, NSEC_PER_SEC));
	/* Visible to the microcontroller before the next secure call */
	wmb();
}

static void mt6878_apu_init_conf(struct mt6878_apu *apu)
{
	static const u32 entries[] = {
		CONF_IPI_HOST_TO_UC, CONF_LOGGER, CONF_ENTRY2, CONF_SW_LOGGER,
		CONF_ENTRY4, CONF_ENTRY5,
	};
	u32 *conf = apu->conf;

	conf[0] = CONF_MAGIC;
	conf[1] = CONF_VERSION;
	conf[2] = CONF_ENTRY_TABLE;
	conf[3] = CONF_SIZE;
	memcpy(&conf[CONF_ENTRY_TABLE / 4], entries, sizeof(entries));

	mt6878_apu_conf_write64(apu, CONF_IPI_HOST_TO_UC,
				APU_IOVA_IPI + IPI_HOST_TO_UC);
	mt6878_apu_conf_write64(apu, CONF_IPI_UC_TO_HOST,
				APU_IOVA_IPI + IPI_UC_TO_HOST);

	/* The firmware waits for its logger until it finds a buffer. */
	conf[CONF_LOGGER / 4] = APU_IOVA_LOG;
	conf[CONF_SW_LOGGER / 4] = APU_IOVA_LOG;
}

static int mt6878_apu_alloc_buffers(struct mt6878_apu *apu)
{
	struct device *dev = apu->dev;
	int ret;

	/* The microcontroller is 32-bit, as is its IOMMU here. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Aligned to its size, so that the 1 MiB region shared is just it */
	apu->conf = dmam_alloc_coherent(dev, APU_SHARED_SIZE, &apu->conf_dma,
					GFP_KERNEL);
	if (!apu->conf)
		return -ENOMEM;

	apu->ipi = (void *)apu->conf + APU_SHARED_IPI;
	apu->ipi_dma = apu->conf_dma + APU_SHARED_IPI;

	if (!dmam_alloc_coherent(dev, APU_LOG_SIZE, &apu->log_dma, GFP_KERNEL))
		return -ENOMEM;

	return 0;
}

static void mt6878_apu_free_pgtable(void *data)
{
	free_io_pgtable_ops(data);
}

/* Build the bank 0 page table mapping the shared buffers. */
static int mt6878_apu_map_buffers(struct mt6878_apu *apu)
{
	const int prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
	struct io_pgtable_cfg cfg = {
		.quirks = IO_PGTABLE_QUIRK_ARM_NS | IO_PGTABLE_QUIRK_NO_PERMS |
			  IO_PGTABLE_QUIRK_ARM_MTK_EXT,
		.pgsize_bitmap = SZ_4K | SZ_64K | SZ_1M | SZ_16M,
		.ias = 32,
		.oas = 32,
		.iommu_dev = apu->dev,
	};
	struct io_pgtable_ops *ops;
	size_t mapped;
	int ret;

	ops = alloc_io_pgtable_ops(ARM_V7S, &cfg, apu);
	if (!ops)
		return -ENOMEM;

	ret = devm_add_action_or_reset(apu->dev, mt6878_apu_free_pgtable, ops);
	if (ret)
		return ret;

	/* The level 1 table is below 4 GiB, so this is its address. */
	apu->ttbr = lower_32_bits(cfg.arm_v7s_cfg.ttbr);

	ret = ops->map_pages(ops, APU_IOVA_CONF, apu->conf_dma, SZ_4K, 1, prot,
			     GFP_KERNEL, &mapped);
	if (ret)
		return ret;

	ret = ops->map_pages(ops, APU_IOVA_IPI, apu->ipi_dma, SZ_4K, 1, prot,
			     GFP_KERNEL, &mapped);
	if (ret)
		return ret;

	return ops->map_pages(ops, APU_IOVA_LOG, apu->log_dma, SZ_4K,
			      APU_LOG_SIZE / SZ_4K, prot, GFP_KERNEL, &mapped);
}

/*
 * Share the 1 MiB pages holding a buffer with GenieZone (and the page holding
 * the page table if asked), then have it copy the mapping into the table the
 * microcontroller uses.
 */
static void mt6878_apu_gz_share(struct mt6878_apu *apu, u32 iova,
				phys_addr_t pa, size_t size, bool table)
{
	phys_addr_t start = round_down(pa, SZ_1M);
	phys_addr_t end = round_up(pa + size, SZ_1M);
	phys_addr_t pt;

	mt6878_apu_gz_smc(GZ_SHARE_REGION, start >> GZ_PFN_SHIFT,
			  (end - start) >> GZ_PFN_SHIFT);

	if (table) {
		pt = round_down(readl(apu->iommu + IOMMU_IVRP_PADDR), SZ_1M);
		if (pt && pt != start)
			mt6878_apu_gz_smc(GZ_SHARE_REGION, pt >> GZ_PFN_SHIFT,
					  SZ_1M >> GZ_PFN_SHIFT);
	}

	mt6878_apu_gz_smc(GZ_SYNC_MAP, iova, iova + size - 1);
}

static void mt6878_apu_setup_iommu(struct mt6878_apu *apu)
{
	void __iomem *base = apu->iommu;
	struct arm_smccc_res res;

	writel(readl(base + IOMMU_CTRL_REG) | IOMMU_CTRL_EN,
	       base + IOMMU_CTRL_REG);
	writel(IOMMU_INT_CONTROL0_EN, base + IOMMU_INT_CONTROL0);
	writel(IOMMU_INT_MAIN_CONTROL_EN, base + IOMMU_INT_MAIN_CONTROL);
	writel(apu->ttbr, base + IOMMU_IVRP_PADDR);
	/* GenieZone traps this write and takes the table over. */
	writel(apu->ttbr, base + IOMMU_PT_BASE_ADDR);

	arm_smccc_smc(MTK_SIP_KERNEL_IOMMU_CONTROL, IOMMU_SEC_BK_INIT, 0, 0, 0,
		      0, 0, 0, &res);

	mt6878_apu_gz_share(apu, APU_IOVA_CONF, apu->conf_dma, SZ_4K, true);
	mt6878_apu_gz_share(apu, APU_IOVA_IPI, apu->ipi_dma, SZ_4K, true);

	/*
	 * GenieZone only records a table whose pages it shares: program the
	 * table again now that they are, and share the buffers again.
	 */
	writel(readl(base + IOMMU_IVRP_PADDR), base + IOMMU_IVRP_PADDR);
	writel(apu->ttbr, base + IOMMU_PT_BASE_ADDR);

	mt6878_apu_gz_share(apu, APU_IOVA_CONF, apu->conf_dma, SZ_4K, true);
	mt6878_apu_gz_share(apu, APU_IOVA_IPI, apu->ipi_dma, SZ_4K, true);
	mt6878_apu_gz_share(apu, APU_IOVA_LOG, apu->log_dma, APU_LOG_SIZE,
			    false);

	writel(APU_IOVA_CONF, apu->mbox + MBOX_CONF_ADDR);
}

static void mt6878_apu_mbox_init(struct mt6878_apu *apu)
{
	void __iomem *mbox = apu->mbox;
	u32 val;

	val = readl(mbox + MBOX_OUTBOX_STA);
	writel(MBOX_INBOX_MASK_SLOT3, mbox + MBOX_INBOX_MASK);
	writel(val, mbox + MBOX_OUTBOX_STA);

	/* Powering the APU on leaves a stale inbox header behind. */
	writel(0, mbox + MBOX_INBOX + MBOX_HDR_ID);
	writel(0, mbox + MBOX_INBOX + MBOX_HDR_LEN);
	writel(0, mbox + MBOX_INBOX + MBOX_HDR_SERIAL);
	writel(0, mbox + MBOX_INBOX + MBOX_HDR_CSUM);

	val = readl(mbox + MBOX_INBOX_STA);
	writel(val, mbox + MBOX_INBOX_STA);
}

/* Sum of the 32-bit little-endian words, the last one zero-padded */
static u32 mt6878_apu_csum(const void *data, u32 len)
{
	const u8 *p = data;
	u32 sum = 0, tail = 0;
	u32 i;

	for (i = 0; i < len / 4; i++)
		sum += get_unaligned_le32(p + i * 4);

	for (i = 0; i < len % 4; i++)
		tail |= p[(len & ~3) + i] << (8 * i);

	return sum + tail;
}

static u32 mt6878_apu_inbox_busy(struct mt6878_apu *apu)
{
	return readl(apu->mbox + MBOX_INBOX_STA) &
	       ~readl(apu->mbox + MBOX_INBOX_MASK) & MBOX_SLOTS;
}

/* Called from the interrupt thread, with the lock held. */
static int mt6878_apu_send(struct mt6878_apu *apu, u32 id, const void *data,
			   u32 len)
{
	void __iomem *inbox = apu->mbox + MBOX_INBOX;
	u32 busy;
	int ret;

	if (!apu->online)
		return -ENODEV;

	/* While idle is being negotiated, only that may be answered. */
	if (id != IPI_ID_DEEPIDLE && apu->deepidle_locked)
		return -EAGAIN;

	writel(MBOX_INBOX_MASK_SLOT3, apu->mbox + MBOX_INBOX_MASK);

	ret = read_poll_timeout(mt6878_apu_inbox_busy, busy, !busy, 100,
				USEC_PER_SEC, false, apu);
	if (ret) {
		dev_err(apu->dev, "mailbox busy, message %u dropped\n", id);
		return ret;
	}

	memcpy(apu->ipi + IPI_HOST_TO_UC, data, len);

	writel(id, inbox + MBOX_HDR_ID);
	writel(len, inbox + MBOX_HDR_LEN);
	writel(apu->tx_serial++, inbox + MBOX_HDR_SERIAL);
	writel(mt6878_apu_csum(data, len), inbox + MBOX_HDR_CSUM);

	return 0;
}

static void mt6878_apu_deepidle_reply(struct mt6878_apu *apu, u32 cmd,
				      u32 busy)
{
	u32 reply[2] = { cmd, busy };

	mt6878_apu_send(apu, IPI_ID_DEEPIDLE, reply, sizeof(reply));
}

static void mt6878_apu_deepidle(struct mt6878_apu *apu, const u32 *msg,
				u32 len)
{
	if (len != 2 * sizeof(u32))
		return;

	switch (msg[0]) {
	case DEEPIDLE_LOCK:
		if (apu->deepidle_locked) {
			mt6878_apu_deepidle_reply(apu, msg[0], 1);
		} else {
			apu->deepidle_locked = true;
			mt6878_apu_deepidle_reply(apu, msg[0], 0);
		}
		break;
	case DEEPIDLE_UNLOCK:
		apu->deepidle_locked = false;
		mt6878_apu_deepidle_reply(apu, msg[0], 0);
		break;
	case DEEPIDLE_POWER_OFF:
		mt6878_apu_deepidle_reply(apu, msg[0], 0);
		mt6878_apu_power_off_wait(apu);
		apu->online = false;
		apu->deepidle_locked = false;
		break;
	}
}

static irqreturn_t mt6878_apu_irq(int irq, void *data)
{
	void __iomem *outbox;
	struct mt6878_apu *apu = data;
	u32 msg[IPI_PAYLOAD_MAX / 4];
	u32 id, len;
	u64 now;

	outbox = apu->mbox + MBOX_OUTBOX;
	id = readl(outbox + MBOX_HDR_ID);
	len = readl(outbox + MBOX_HDR_LEN);

	if (len <= sizeof(msg))
		memcpy(msg, apu->ipi + IPI_UC_TO_HOST, len);

	writel(readl(apu->mbox + MBOX_OUTBOX_STA), apu->mbox + MBOX_OUTBOX_STA);

	if (len > sizeof(msg))
		return IRQ_HANDLED;

	mutex_lock(&apu->lock);

	switch (id) {
	case IPI_ID_INIT:
		/* The payload is the firmware version. */
		dev_info(apu->dev, "microcontroller up, firmware %.*s\n", len,
			 (char *)msg);
		apu->booted = true;
		apu->online = true;
		mt6878_lpm_apu_ready();
		break;
	case IPI_ID_DEEPIDLE:
		mt6878_apu_deepidle(apu, msg, len);
		break;
	case IPI_ID_TIMESYNC:
		now = sched_clock();
		mt6878_apu_send(apu, IPI_ID_TIMESYNC, &now, sizeof(now));
		break;
	}

	mutex_unlock(&apu->lock);

	return IRQ_HANDLED;
}

/* Boot the microcontroller in the stock order; each call works only once. */
static void mt6878_apu_start(struct mt6878_apu *apu)
{
	static const u32 ops[] = {
		APU_CE_EXCEPTION_INIT, APU_DEVAPC_INIT, APU_SETUP_APUMMU,
		APU_RESET_MP, APU_SETUP_BOOT, APU_START_MP,
	};
	long ret;
	int i;

	for (i = 0; i < ARRAY_SIZE(ops); i++) {
		ret = mt6878_apu_smc(ops[i], 0);
		if (ret >= 0)
			continue;

		dev_err(apu->dev, "firmware call %u failed: %ld\n", ops[i], ret);
		/* As in the stock driver, only this failure stops the boot. */
		if (ops[i] == APU_SETUP_APUMMU)
			return;
	}

	/*
	 * The stock driver powers the APU top on again, unless the
	 * microcontroller has already reported in: it may even have powered
	 * the APU down again since.
	 */
	mutex_lock(&apu->lock);
	if (!apu->booted) {
		mt6878_apu_timesync(apu);

		ret = mt6878_apu_power_on(apu);
		if (ret)
			dev_err(apu->dev, "cannot power the APU on: %ld\n", ret);
	}
	mutex_unlock(&apu->lock);
}

static int mt6878_apu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6878_apu *apu;
	int irq, ret;

	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;

	apu->dev = dev;

	ret = devm_mutex_init(dev, &apu->lock);
	if (ret)
		return ret;

	apu->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(apu->spm))
		return dev_err_probe(dev, PTR_ERR(apu->spm), "no SPM\n");

	apu->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(apu->mbox))
		return PTR_ERR(apu->mbox);

	apu->rpc = devm_platform_ioremap_resource_byname(pdev, "rpc");
	if (IS_ERR(apu->rpc))
		return PTR_ERR(apu->rpc);

	apu->iommu = devm_platform_ioremap_resource_byname(pdev, "iommu");
	if (IS_ERR(apu->iommu))
		return PTR_ERR(apu->iommu);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/* Enabled once the mailbox has been initialized. */
	ret = devm_request_threaded_irq(dev, irq, NULL, mt6878_apu_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), apu);
	if (ret)
		return ret;

	ret = mt6878_apu_alloc_buffers(apu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot allocate buffers\n");

	ret = mt6878_apu_map_buffers(apu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot map buffers\n");

	mt6878_apu_init_conf(apu);

	ret = mt6878_apu_power_on(apu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power the APU on\n");

	/*
	 * From here on the APU may access the buffers: whatever fails, keep
	 * them and stay bound.
	 */
	mt6878_apu_timesync(apu);
	mt6878_apu_setup_iommu(apu);
	mt6878_apu_mbox_init(apu);
	enable_irq(irq);

	mt6878_apu_start(apu);

	return 0;
}

static const struct of_device_id mt6878_apu_of_match[] = {
	{ .compatible = "mediatek,mt6878-apu" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6878_apu_of_match);

static struct platform_driver mt6878_apu_driver = {
	.probe = mt6878_apu_probe,
	.driver = {
		.name = "mt6878-apu",
		.of_match_table = mt6878_apu_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6878_apu_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 APU microcontroller driver");
MODULE_LICENSE("GPL");
