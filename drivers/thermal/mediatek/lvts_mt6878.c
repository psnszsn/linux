// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 LVTS thermal sensors, read-only.
 *
 * On MT6878 the LVTS controllers are initialised and left running by the
 * boot firmware (which also owns the hardware reboot protection).  This
 * driver only reads the measurement registers and converts them with the
 * v2 formula of the downstream soc_temp_lvts.c:
 *
 *   a    = COF_A_T_SLP_GLD - COF_A_CONST_OFS + COF_A_CONST_OFS * count_r / COF_A_COUNT_R_GLD
 *   temp = (a << 14) / raw + golden_temp * 500 - a          [m°C]
 *
 * Calibration (golden temperature, per-sensor count_r) comes from the efuse
 * copy the bootloader passes in /chosen "atag,devinfo" (the efuse block itself
 * is secure-only); the words are the same the downstream nvmem cells expose.
 *
 * Sensor ids follow the downstream enumeration + 1 (0 is the maximum of all),
 * matching the vendor thermal-zones.  The GPU controller lives in the MFG power
 * domain and is not read.
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "../thermal_hwmon.h"

#define LVTS_MSR(n)		(0x90 + 4 * (n))
#define LVTS_MSR_RAW		GENMASK(15, 0)

#define COF_A_T_SLP_GLD		219960
#define COF_A_COUNT_R_GLD	14437
#define COF_A_CONST_OFS		280000
#define DEFAULT_GOLDEN		60

#define NUM_SENSORS		24	/* TS1_0 .. TS8_0 */
#define NUM_EFUSE		24

/* efuse word offsets (bytes) of the four downstream cells inside devinfo data */
static const struct { u32 off, len; } mt6878_efuse_cells[] = {
	{ 0x1ac, 0x30 }, { 0x140, 0x14 }, { 0x310, 0x0c }, { 0x2d8, 0x04 },
};

struct lvts_sensor {
	s8 region;	/* reg index: 0 MCU, 1 AP, -1 not readable */
	u16 offset;	/* controller offset inside the region */
	u8 msr;		/* measurement register index */
	u8 efuse;	/* efuse word holding count_r */
	u8 shift;	/* 16 = high half, 0 = low half */
};

/* downstream mt6878_tc_settings / mt6878_efuse_to_cal_data, in sensor enum order */
static const struct lvts_sensor mt6878_sensors[NUM_SENSORS] = {
	{ 0, 0x000, 0, 1, 16 }, { 0, 0x000, 1, 1, 0 }, { 0, 0x000, 2, 2, 16 }, { 0, 0x000, 3, 2, 0 },
	{ 0, 0x100, 0, 3, 16 }, { 0, 0x100, 1, 3, 0 }, { 0, 0x100, 2, 4, 16 }, { 0, 0x100, 3, 4, 0 },
	{ 0, 0x200, 0, 5, 16 }, { 0, 0x200, 1, 5, 0 }, { 0, 0x200, 2, 6, 16 }, { 0, 0x200, 3, 6, 0 },
	{ 0, 0x300, 0, 7, 16 }, { 0, 0x300, 1, 7, 0 },				/* TS4 */
	{ 1, 0x000, 0, 8, 16 }, { 1, 0x000, 1, 8, 0 }, { 1, 0x000, 2, 9, 16 },	/* TS5 */
	{ 1, 0x100, 0, 9, 0 }, { 1, 0x100, 1, 10, 16 },				/* TS6 */
	{ 1, 0x200, 0, 11, 16 }, { 1, 0x200, 1, 11, 0 },			/* TS7 */
	{ 1, 0x200, 2, 12, 16 }, { 1, 0x200, 3, 12, 0 },
	{ -1, 0, 0, 10, 0 },							/* TS8 (GPU) */
};

struct lvts_mt6878;

struct lvts_zone {
	struct lvts_mt6878 *lvts;
	int id;		/* 0: maximum of all sensors, n: sensor n - 1 */
};

struct lvts_mt6878 {
	struct device *dev;
	void __iomem *base[2];
	int golden;
	s64 a[NUM_SENSORS];
	struct lvts_zone zone[NUM_SENSORS + 1];
};

static int lvts_read_sensor(struct lvts_mt6878 *lvts, int i, int *temp)
{
	const struct lvts_sensor *s = &mt6878_sensors[i];
	u32 raw;

	if (s->region < 0)
		return -ENODATA;

	raw = readl(lvts->base[s->region] + s->offset + LVTS_MSR(s->msr)) & LVTS_MSR_RAW;
	if (!raw)
		return -EAGAIN;

	*temp = div_s64(lvts->a[i] << 14, raw) + lvts->golden * 500 - lvts->a[i];
	return 0;
}

static int lvts_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct lvts_zone *zone = thermal_zone_device_priv(tz);
	struct lvts_mt6878 *lvts = zone->lvts;
	int i, t, max = INT_MIN, ret = -EAGAIN;

	if (zone->id)
		return lvts_read_sensor(lvts, zone->id - 1, temp);

	for (i = 0; i < NUM_SENSORS; i++) {
		if (lvts_read_sensor(lvts, i, &t))
			continue;
		max = max(max, t);
		ret = 0;
	}
	if (!ret)
		*temp = max;
	return ret;
}

static const struct thermal_zone_device_ops lvts_ops = {
	.get_temp = lvts_get_temp,
};

static void lvts_load_calibration(struct lvts_mt6878 *lvts)
{
	struct device_node *chosen;
	u32 efuse[NUM_EFUSE] = {};
	const __be32 *devinfo;
	int len, i, j, n = 0;
	bool calibrated = false;

	chosen = of_find_node_by_path("/chosen");
	devinfo = chosen ? of_get_property(chosen, "atag,devinfo", &len) : NULL;
	of_node_put(chosen);

	if (devinfo) {
		/* word 0: number of efuse words that follow */
		for (i = 0; i < ARRAY_SIZE(mt6878_efuse_cells); i++) {
			u32 off = mt6878_efuse_cells[i].off;

			for (j = 0; j < mt6878_efuse_cells[i].len / 4 && n < NUM_EFUSE; j++, n++) {
				u32 idx = 1 + off / 4 + j;

				if ((idx + 1) * 4 > len)
					break;
				/* little-endian words, as the firmware wrote them */
				efuse[n] = le32_to_cpu((__force __le32)devinfo[idx]);
			}
		}
	} else {
		dev_warn(lvts->dev, "no atag,devinfo: using default calibration\n");
	}

	lvts->golden = efuse[0] & 0xff;
	for (i = 0; i < NUM_EFUSE; i++)
		calibrated |= efuse[i] != 0;

	for (i = 0; i < NUM_SENSORS; i++) {
		const struct lvts_sensor *s = &mt6878_sensors[i];
		u32 count_r = calibrated ? (efuse[s->efuse] >> s->shift) & 0xffff : 0;

		if (!count_r)
			count_r = COF_A_COUNT_R_GLD;
		lvts->a[i] = COF_A_T_SLP_GLD - COF_A_CONST_OFS +
			     div_u64((u64)COF_A_CONST_OFS * count_r, COF_A_COUNT_R_GLD);
	}
	if (!lvts->golden)
		lvts->golden = DEFAULT_GOLDEN;

	dev_dbg(lvts->dev, "golden temp %d, %s\n", lvts->golden,
		calibrated ? "efuse calibration" : "default calibration");
}

static int lvts_mt6878_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct lvts_mt6878 *lvts;
	int i;

	lvts = devm_kzalloc(dev, sizeof(*lvts), GFP_KERNEL);
	if (!lvts)
		return -ENOMEM;
	lvts->dev = dev;

	for (i = 0; i < 2; i++) {
		lvts->base[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(lvts->base[i]))
			return PTR_ERR(lvts->base[i]);
	}

	lvts_load_calibration(lvts);

	for (i = 0; i <= NUM_SENSORS; i++) {
		lvts->zone[i].lvts = lvts;
		lvts->zone[i].id = i;
		if (i && mt6878_sensors[i - 1].region < 0)
			continue;

		tz = devm_thermal_of_zone_register(dev, i, &lvts->zone[i], &lvts_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz), "zone %d\n", i);
		}
		devm_thermal_add_hwmon_sysfs(dev, tz);
	}

	return 0;
}

static const struct of_device_id lvts_mt6878_of_match[] = {
	{ .compatible = "mediatek,mt6878-lvts" },
	{ }
};
MODULE_DEVICE_TABLE(of, lvts_mt6878_of_match);

static struct platform_driver lvts_mt6878_driver = {
	.driver = {
		.name = "lvts-mt6878",
		.of_match_table = lvts_mt6878_of_match,
	},
	.probe = lvts_mt6878_probe,
};
module_platform_driver(lvts_mt6878_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("MediaTek MT6878 LVTS thermal sensors (read-only)");
MODULE_LICENSE("GPL");
