/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/*
 * Wi-Fi function of the MediaTek MT6878 connectivity subsystem
 */

#ifndef __MT7921_SOC_H
#define __MT7921_SOC_H

#include "mt7921.h"

struct mtk_consys;
struct regmap;

struct mt7921a_dev {
	struct mt792x_dev mdev;
	struct mtk_consys *consys;
	/* CONN_INFRA, through the subsystem driver */
	struct regmap *conn;
	/* WFSYS and its remap window; the WFDMA window is mt76.mmio.regs */
	void __iomem *wfsys;

	/* board calibration data (NVRAM) */
	const u8 *nvram;
	size_t nvram_len;

	/* radio calibration result, restored on power-on */
	void *cal;
	u32 cal_offset;
	u32 cal_len;

	/* serialises the CONN_INFRA off domain wake requests */
	struct mutex conninfra_lock;

	int irq;
	int ccif_irq;

	/* WFSYS powered: its registers are reachable */
	bool wf_on;
	/* interrupts, NAPI and the transmit worker running */
	bool hif_on;
	/* mac80211 started the device */
	bool started;
};

static inline struct mt7921a_dev *to_mt7921a(struct mt792x_dev *dev)
{
	return container_of(dev, struct mt7921a_dev, mdev);
}

void mt7921a_dmashdl_init(struct mt792x_dev *dev);
int mt7921a_load_nvram(struct mt792x_dev *dev, const char *name);
int mt7921a_mcu_init(struct mt792x_dev *dev);

#endif
