/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 CCCI modem driver
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#ifndef __MTK_CCCI_H__
#define __MTK_CCCI_H__

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/irqreturn.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

struct device;
struct firmware;
struct gpio_desc;
struct iio_channel;
struct regmap;
struct wwan_port;
struct mtk_dpmaif;

/* CCCI packet header, followed by the payload */
struct ccci_header {
	__le32 data[2];		/* [0]: magic or fragment flag, [1]: length or message */
	__le16 channel;
	__le16 seq;		/* sequence number:15, assert bit:1 */
	__le32 reserved;	/* message argument, FS request slot */
} __packed;

#define CCCI_HEADER_LEN		sizeof(struct ccci_header)
#define CCCI_MAGIC		0xffffffff
#define CCCI_MAX_PACKET		SZ_64K

/* CCCI channels */
#define CCCI_CONTROL_RX		0
#define CCCI_CONTROL_TX		1
#define CCCI_SYSTEM_RX		2
#define CCCI_SYSTEM_TX		3
#define CCCI_AT_RX		10
#define CCCI_AT_TX		12
#define CCCI_FS_RX		14
#define CCCI_FS_TX		15
#define CCCI_RPC_RX		32
#define CCCI_RPC_TX		33
#define CCCI_CHANNELS		512

/* Ring buffer queues of each direction, in the CCISM shared memory */
#define CCCI_QUEUES		16
#define CCCI_TXQ_SYSTEM		0
#define CCCI_TXQ_RPC		1
#define CCCI_TXQ_FS		4
#define CCCI_TXQ_AT		5

/* Packet size of the AT port and the network: SKB_4K minus the CCCI header */
#define CCCI_MTU		(3584 - CCCI_HEADER_LEN)

/* Modem view of the shared memory */
#define MD_SMEM_BASE		0x40000000

/* Runtime data of the AP then of the modem, in their shared memory */
#define RUNTIME_AP_SIZE		0x800
#define RUNTIME_MD_SIZE		0x800

/* System wakeup on an event of the modem */
#define CCCI_WAKEUP_MS		500
/* Retry of a service that found its TX ring full */
#define CCCI_TX_RETRY_MS	20

/*
 * Ring buffer queue in shared memory: a control block (an 8-byte header,
 * the indexes and sizes), the RX then the TX buffer, then a footer
 */
#define RB_RX_READ		8
#define RB_RX_WRITE		12
#define RB_RX_LEN		16
#define RB_TX_READ		20
#define RB_TX_WRITE		24
#define RB_TX_LEN		28
#define RB_BUF			32

/* File system request slots of the modem */
#define CCCI_FS_SLOTS		5

/* Shared memory users (vendor SMEM_USER_ID) */
enum {
	SMEM_USER_RAW_DBM = 0,
	SMEM_USER_CCB_DHL = 1,
	SMEM_USER_CCB_MD_MONITOR = 2,
	SMEM_USER_CCB_META = 3,
	SMEM_USER_RAW_CCB_CTRL = 4,
	SMEM_USER_RAW_DHL = 5,
	SMEM_USER_RAW_MDM = 6,
	SMEM_USER_RAW_NETD = 7,
	SMEM_USER_RAW_USB = 8,
	SMEM_USER_RAW_AUDIO = 9,
	SMEM_USER_RAW_DFD = 10,
	SMEM_USER_RAW_LWA = 11,
	SMEM_USER_RAW_MDCCCI_DBG = 12,
	SMEM_USER_RAW_MDSS_DBG = 13,
	SMEM_USER_RAW_RUNTIME_DATA = 14,
	SMEM_USER_RAW_FORCE_ASSERT = 15,
	SMEM_USER_CCISM_SCP = 16,
	SMEM_USER_RAW_MD2MD = 17,
	SMEM_USER_RAW_RESERVED = 18,
	SMEM_USER_CCISM_MCU = 19,
	SMEM_USER_CCISM_MCU_EXP = 20,
	SMEM_USER_SMART_LOGGING = 21,
	SMEM_USER_RAW_MD_CONSYS = 22,
	SMEM_USER_RAW_PHY_CAP = 23,
	SMEM_USER_RAW_USIP = 24,
	SMEM_USER_RAW_UDC_DATA = 27,
	SMEM_USER_RAW_UDC_DESCTAB = 28,
	SMEM_USER_RAW_AMMS_POS = 29,
	SMEM_USER_RAW_ALIGN_PADDING = 30,
	SMEM_USER_MD_WIFI_PROXY = 31,
	SMEM_USER_MD_NVRAM_CACHE = 32,
	SMEM_USER_LOW_POWER = 33,
	SMEM_USER_SECURITY_SMEM = 34,
	SMEM_USER_32K_LOW_POWER = 37,
	SMEM_USER_RESERVED = 40,
	SMEM_USER_MD_DRDI = 41,
	SMEM_USER_MAX = 42,
};

/* A shared memory region, as the AP and the modem see it */
struct ccci_smem_region {
	bool valid;
	bool nomap;
	u64 ap_phys;
	u32 md_addr;
	u32 size;
};

/* Board configuration the modem asks for, which its device tree lacks */
struct ccci_board {
	u32 sbp_id;		/* operator configuration (SBP) */
	u32 rat_mask;		/* radio access technologies */
	u32 swtp_mode;		/* TX power mode (SWTP) */
	u32 sar_table;		/* SAR table */
	u32 adc_channel;	/* board ID ADC, as the modem numbers it */
};

/* A ring buffer queue as the AP laid it out, the modem cannot change it */
struct ccci_ring {
	u32 off;
	u32 rx_size;
	u32 tx_size;
};

/* Memory layout handed over by the boot loader */
struct ccci_layout {
	struct ccci_smem_region rgn[SMEM_USER_MAX];
	u64 md_base;		/* modem ROM/RAM */
	u32 md_size;
	u64 nc_base;		/* non-cacheable shared memory reservation */
	u32 nc_size;
	u64 c_base;		/* cacheable shared memory reservation */
	u32 c_size;
	u32 nc_md, nc_total;	/* modem view of the regions in both */
	u32 c_md, c_total;
	u32 cache_offset;
	u32 md_img_size;
	u32 phy_cap_size;
	u32 sib_size;
	u32 mtee;
	s32 amms_pos_size;
};

struct mtk_ccci {
	struct device *dev;
	struct regulator_bulk_data supplies[3];
	u32 boot_microvolt[3];

	/* Registers */
	void __iomem *ccif_ap;
	void __iomem *ccif_md;
	void __iomem *ccif4_ap;
	void __iomem *ccif4_md;
	void __iomem *ccif5_ap;
	void __iomem *ccif5_md;
	struct regmap *infracfg_ao;
	struct regmap *infracfg;
	struct clk_bulk_data ccif_clks[6];
	unsigned int ccif_clks_on;
	int irq_ccif[2];
	int irq_wdt;

	/* Board */
	const struct ccci_board *board;
	struct iio_channel *adc;
	const char *drdi_name;
	struct gpio_desc *band_gpio[2];
	u32 band_pin[2];
	unsigned int num_band_gpios;
	u32 sim_pins[2][4];
	unsigned int num_sims;

	/* Shared memory */
	struct ccci_layout layout;
	bool smem_initialized;
	void __iomem *ccism;
	void __iomem *ccism_exp;
	void __iomem *rt_data;
	u32 ccism_used;
	struct ccci_ring ring[2][CCCI_QUEUES];	/* normal, exception */

	/* Session: from the opening to the closing of the FS port */
	struct mutex lock;		/* session start and stop */
	bool session;
	struct workqueue_struct *ctrl_wq;
	struct work_struct boot_work;
	struct work_struct hangup_work;
	struct work_struct at_remove_work;
	struct workqueue_struct *ee_wq;
	struct work_struct ee_work;
	unsigned long flags;
#define CCCI_FAILED		0
#define CCCI_EE_STARTED		1
	bool md_powered;
	bool ccif_started;
	bool ccif_irqs_on;
	atomic_t wdt_irq_on;
	bool wdt_wake;

	/* Modem state */
	wait_queue_head_t wait;
	bool hs1;
	bool rt_sent;
	int rt_error;
	bool hs2;
	bool ee;
	bool rec_ok;
	bool ex_pass;
	bool stopping;
	bool exp_mode;
	bool multi_mpu;
	bool pm_suspended;

	/* CCIF events */
	spinlock_t irq_lock;		/* pending and seen */
	unsigned long pending;
	unsigned long seen;
	unsigned long wake_ch;		/* channels that rang in system sleep */
	unsigned int wake_log;		/* packets left to log after a wakeup */
	atomic_t wdt_fired;
	struct workqueue_struct *wq;
	struct work_struct rx_work;
	struct delayed_work rpc_retry;

	/* Rings */
	struct mutex ring_lock;		/* ring writers, stop and suspend */
	u16 tx_seq[CCCI_CHANNELS];
	bool ring_broken[2][CCCI_QUEUES];

	/* Ports */
	struct mutex port_lock;		/* replacement of the FS port */
	bool removing;
	struct wwan_port *fs_port;
	struct wwan_port *at_port;
	bool at_open;
	u8 fs_pending;
	u8 fs_complete;
	u32 fs_opcode[CCCI_FS_SLOTS];

	/* RPC services */
	const struct firmware *drdi_fw;
	unsigned int drdi_ranges;
	bool drdi_ready;
	int adc_raw;

	struct mtk_dpmaif *dpmaif;
};

/* mtk_ccci_smem.c */
int ccci_layout_init(struct mtk_ccci *ccci);
void __iomem *ccci_smem_map(struct mtk_ccci *ccci, unsigned int id);
void ccci_smem_clear(struct mtk_ccci *ccci);
int ccci_ccb_init(struct mtk_ccci *ccci);
int ccci_rings_init(struct mtk_ccci *ccci);

/* mtk_ccci_ccif.c */
void ccci_ccif_hw_reset(struct mtk_ccci *ccci);
int ccci_ccif_clocks_on(struct mtk_ccci *ccci);
void ccci_ccif_clocks_off(struct mtk_ccci *ccci);
void ccci_ccif_drop_conn_msgs(struct mtk_ccci *ccci);
void ccci_ccif_send(struct mtk_ccci *ccci, unsigned int ch);
irqreturn_t ccci_ccif_isr(int irq, void *data);
irqreturn_t ccci_wdt_isr(int irq, void *data);
void ccci_rx_work(struct work_struct *work);
void ccci_rpc_retry_work(struct work_struct *work);
int ccci_ring_tx(struct mtk_ccci *ccci, unsigned int q, struct ccci_header *h,
		 const void *body, u32 len);
void ccci_kick_rx(struct mtk_ccci *ccci, unsigned long queues);
void ccci_rings_exception(struct mtk_ccci *ccci);
bool ccci_rings_idle(struct mtk_ccci *ccci);

/* mtk_ccci_hs.c */
void ccci_hs1_rx(struct mtk_ccci *ccci);
void ccci_control_rx(struct mtk_ccci *ccci, unsigned int q,
		     const struct ccci_header *h, const u8 *body, u32 len);
void ccci_exception(struct mtk_ccci *ccci);
void ccci_ee_work(struct work_struct *work);

/* mtk_ccci_main.c */
int ccci_session_start(struct mtk_ccci *ccci);
void ccci_session_stop(struct mtk_ccci *ccci);
void ccci_fail(struct mtk_ccci *ccci);

/* mtk_ccci_port.c */
struct wwan_port *ccci_fs_port_create(struct mtk_ccci *ccci);
int ccci_at_port_create(struct mtk_ccci *ccci);
void ccci_at_port_remove(struct mtk_ccci *ccci);
void ccci_at_remove_work(struct work_struct *work);
bool ccci_port_rx(struct mtk_ccci *ccci, const struct ccci_header *h,
		  const u8 *pkt, u32 len);

/* mtk_ccci_rpc.c */
int ccci_rpc_init(struct mtk_ccci *ccci);
int ccci_rpc_start(struct mtk_ccci *ccci);
void ccci_rpc_stop(struct mtk_ccci *ccci);
bool ccci_rpc_rx(struct mtk_ccci *ccci, const struct ccci_header *request,
		 const u8 *body, u32 len);

#endif /* __MTK_CCCI_H__ */
