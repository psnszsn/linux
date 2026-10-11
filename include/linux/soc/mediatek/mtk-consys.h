/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek connectivity subsystem (CONNSYS) power control
 */

#ifndef __SOC_MEDIATEK_MTK_CONSYS_H
#define __SOC_MEDIATEK_MTK_CONSYS_H

#include <linux/types.h>

struct device;
struct mtk_consys;
struct regmap;

/*
 * The radios of the subsystem. The values are the bits of the radio status
 * word that the subsystem firmware reads.
 */
enum mtk_consys_radio {
	MTK_CONSYS_RADIO_BT = 0,
	MTK_CONSYS_RADIO_GPS = 2,
	MTK_CONSYS_RADIO_WIFI = 3,
};

struct mtk_consys *devm_mtk_consys_get(struct device *dev);

int mtk_consys_power_on(struct mtk_consys *consys, enum mtk_consys_radio radio);
void mtk_consys_power_off(struct mtk_consys *consys, enum mtk_consys_radio radio);

void mtk_consys_get_emi(struct mtk_consys *consys, phys_addr_t *base, size_t *size);
struct regmap *mtk_consys_get_regmap(struct mtk_consys *consys);

#endif /* __SOC_MEDIATEK_MTK_CONSYS_H */
