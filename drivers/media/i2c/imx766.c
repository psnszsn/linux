// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX766 image sensor driver
 *
 * One mode: 4096x3072 RAW10 (2x2 binned full field of view of the 8192x6144
 * quad-Bayer array, remosaiced to a standard Bayer pattern in the sensor),
 * MIPI CSI-2 C-PHY with 3 trios at 674 Msps/trio, 24 MHz external clock,
 * 24 fps.  This is the MediaTek "custom1" mode, the lowest link rate of the
 * vendor modes.
 *
 * The register tables are the MediaTek imgsensor tables of the IMX766
 * (imx766_init_setting and imx766_custom1_setting from
 * mtkcam/imgsensor/src-v4l2/common/imx766_mipi_raw/imx766_Sensor_setting.h,
 * GPL-2.0, Copyright (c) 2019 MediaTek Inc.), identical to the ones used by
 * the Unihertz Titan 2 Elite stock kernel.  The exposure, gain, frame length,
 * orientation and chip ID registers are the ones of the vendor driver, which
 * are the standard Sony SMIA/CCS-style registers.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX766_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX766_CHIP_ID			0x0766

#define IMX766_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX766_MODE_STANDBY		0x00
#define IMX766_MODE_STREAMING		0x01

/*
 * Image orientation: bit 0 horizontal mirror, bit 1 vertical flip.  The
 * vendor driver writes IMAGE_HV_MIRROR (3) after the init table; its Bayer
 * order (SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_B) is for that state.
 */
#define IMX766_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX766_ORIENTATION_STOCK	0x03

/* frame length in lines (vendor frame_length_max 0xfffc, step 2) */
#define IMX766_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX766_VTS_MAX			0xfffc
#define IMX766_VTS_STEP			2

/* coarse integration time in lines (vendor: min 8, step 2, margin 48) */
#define IMX766_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX766_EXPOSURE_MIN		8
#define IMX766_EXPOSURE_STEP		2
#define IMX766_EXPOSURE_MARGIN		48

/* analogue gain code: gain = 16384 / (16384 - code), 1x..64x */
#define IMX766_REG_ANALOGUE_GAIN	CCI_REG16(0x0204)
#define IMX766_ANA_GAIN_MIN		0
#define IMX766_ANA_GAIN_MAX		16128
#define IMX766_ANA_GAIN_STEP		1
#define IMX766_ANA_GAIN_DEFAULT		0	/* custom1 table */

#define IMX766_XCLK_FREQ		(24 * HZ_PER_MHZ)
#define IMX766_DATA_LANES		3	/* C-PHY trios */
/*
 * C-PHY link frequency as defined by V4L2 (tx-rx.rst: pixel_rate =
 * link_freq * 2 * nr_of_lanes * 16 / 7 / bits_per_sample): half the symbol
 * rate.  The custom1 table sets the output PLL to 24 MHz / 3 * 337 = 2696 MHz
 * divided by 4, i.e. 674 Msps per trio; the vendor mode_struct gives the
 * matching mipi_pixel_rate 462170000 (rounded).
 */
#define IMX766_LINK_FREQ		337000000ULL
#define IMX766_PIXEL_RATE		462171428ULL

#define IMX766_NATIVE_WIDTH		8192
#define IMX766_NATIVE_HEIGHT		6144

#define IMX766_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10

static const char * const imx766_supply_names[] = {
	"avdd",		/* analog 2.8 V */
	"dvdd",		/* core 1.1 V */
	"dovdd",	/* I/O 1.8 V */
};

#define IMX766_NUM_SUPPLIES ARRAY_SIZE(imx766_supply_names)

/* stock power-up delays after AVDD, DVDD, DOVDD (ms) */
static const unsigned int imx766_supply_delay_ms[IMX766_NUM_SUPPLIES] = {
	3, 4, 1,
};

static const s64 imx766_link_freq_menu[] = {
	IMX766_LINK_FREQ,
};

static const struct cci_reg_sequence imx766_init_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x33f0), 0x02 },
	{ CCI_REG8(0x33f1), 0x09 },
	{ CCI_REG8(0x0111), 0x03 },
	{ CCI_REG8(0x33d3), 0x01 },
	{ CCI_REG8(0x3892), 0x01 },
	{ CCI_REG8(0x4c14), 0x00 },
	{ CCI_REG8(0x4c15), 0x07 },
	{ CCI_REG8(0x4c16), 0x00 },
	{ CCI_REG8(0x4c17), 0x1b },
	{ CCI_REG8(0x4c1a), 0x00 },
	{ CCI_REG8(0x4c1b), 0x03 },
	{ CCI_REG8(0x4c1c), 0x00 },
	{ CCI_REG8(0x4c1d), 0x00 },
	{ CCI_REG8(0x4c1e), 0x00 },
	{ CCI_REG8(0x4c1f), 0x02 },
	{ CCI_REG8(0x4c20), 0x00 },
	{ CCI_REG8(0x4c21), 0x5f },
	{ CCI_REG8(0x4c26), 0x00 },
	{ CCI_REG8(0x4c27), 0x43 },
	{ CCI_REG8(0x4c28), 0x00 },
	{ CCI_REG8(0x4c29), 0x09 },
	{ CCI_REG8(0x4c2a), 0x00 },
	{ CCI_REG8(0x4c2b), 0x4a },
	{ CCI_REG8(0x4c2c), 0x00 },
	{ CCI_REG8(0x4c2d), 0x00 },
	{ CCI_REG8(0x4c2e), 0x00 },
	{ CCI_REG8(0x4c2f), 0x02 },
	{ CCI_REG8(0x4c30), 0x00 },
	{ CCI_REG8(0x4c31), 0xc6 },
	{ CCI_REG8(0x4c3e), 0x00 },
	{ CCI_REG8(0x4c3f), 0x55 },
	{ CCI_REG8(0x4c52), 0x00 },
	{ CCI_REG8(0x4c53), 0x97 },
	{ CCI_REG8(0x4cb4), 0x00 },
	{ CCI_REG8(0x4cb5), 0x55 },
	{ CCI_REG8(0x4cc8), 0x00 },
	{ CCI_REG8(0x4cc9), 0x97 },
	{ CCI_REG8(0x4d04), 0x00 },
	{ CCI_REG8(0x4d05), 0x4f },
	{ CCI_REG8(0x4d74), 0x00 },
	{ CCI_REG8(0x4d75), 0x55 },
	{ CCI_REG8(0x4f06), 0x00 },
	{ CCI_REG8(0x4f07), 0x5f },
	{ CCI_REG8(0x4f48), 0x00 },
	{ CCI_REG8(0x4f49), 0xc6 },
	{ CCI_REG8(0x544a), 0xff },
	{ CCI_REG8(0x544b), 0xff },
	{ CCI_REG8(0x544e), 0x01 },
	{ CCI_REG8(0x544f), 0xbd },
	{ CCI_REG8(0x5452), 0xff },
	{ CCI_REG8(0x5453), 0xff },
	{ CCI_REG8(0x5456), 0x00 },
	{ CCI_REG8(0x5457), 0xa5 },
	{ CCI_REG8(0x545a), 0xff },
	{ CCI_REG8(0x545b), 0xff },
	{ CCI_REG8(0x545e), 0x00 },
	{ CCI_REG8(0x545f), 0xa5 },
	{ CCI_REG8(0x5496), 0x00 },
	{ CCI_REG8(0x5497), 0xa2 },
	{ CCI_REG8(0x54f6), 0x01 },
	{ CCI_REG8(0x54f7), 0x55 },
	{ CCI_REG8(0x54f8), 0x01 },
	{ CCI_REG8(0x54f9), 0x61 },
	{ CCI_REG8(0x5670), 0x00 },
	{ CCI_REG8(0x5671), 0x85 },
	{ CCI_REG8(0x5672), 0x01 },
	{ CCI_REG8(0x5673), 0x77 },
	{ CCI_REG8(0x5674), 0x01 },
	{ CCI_REG8(0x5675), 0x2f },
	{ CCI_REG8(0x5676), 0x02 },
	{ CCI_REG8(0x5677), 0x55 },
	{ CCI_REG8(0x5678), 0x00 },
	{ CCI_REG8(0x5679), 0x85 },
	{ CCI_REG8(0x567a), 0x01 },
	{ CCI_REG8(0x567b), 0x77 },
	{ CCI_REG8(0x567c), 0x01 },
	{ CCI_REG8(0x567d), 0x2f },
	{ CCI_REG8(0x567e), 0x02 },
	{ CCI_REG8(0x567f), 0x55 },
	{ CCI_REG8(0x5680), 0x00 },
	{ CCI_REG8(0x5681), 0x85 },
	{ CCI_REG8(0x5682), 0x01 },
	{ CCI_REG8(0x5683), 0x77 },
	{ CCI_REG8(0x5684), 0x01 },
	{ CCI_REG8(0x5685), 0x2f },
	{ CCI_REG8(0x5686), 0x02 },
	{ CCI_REG8(0x5687), 0x55 },
	{ CCI_REG8(0x5688), 0x00 },
	{ CCI_REG8(0x5689), 0x85 },
	{ CCI_REG8(0x568a), 0x01 },
	{ CCI_REG8(0x568b), 0x77 },
	{ CCI_REG8(0x568c), 0x01 },
	{ CCI_REG8(0x568d), 0x2f },
	{ CCI_REG8(0x568e), 0x02 },
	{ CCI_REG8(0x568f), 0x55 },
	{ CCI_REG8(0x5690), 0x01 },
	{ CCI_REG8(0x5691), 0x7a },
	{ CCI_REG8(0x5692), 0x02 },
	{ CCI_REG8(0x5693), 0x6c },
	{ CCI_REG8(0x5694), 0x01 },
	{ CCI_REG8(0x5695), 0x35 },
	{ CCI_REG8(0x5696), 0x02 },
	{ CCI_REG8(0x5697), 0x5b },
	{ CCI_REG8(0x5698), 0x01 },
	{ CCI_REG8(0x5699), 0x7a },
	{ CCI_REG8(0x569a), 0x02 },
	{ CCI_REG8(0x569b), 0x6c },
	{ CCI_REG8(0x569c), 0x01 },
	{ CCI_REG8(0x569d), 0x35 },
	{ CCI_REG8(0x569e), 0x02 },
	{ CCI_REG8(0x569f), 0x5b },
	{ CCI_REG8(0x56a0), 0x01 },
	{ CCI_REG8(0x56a1), 0x7a },
	{ CCI_REG8(0x56a2), 0x02 },
	{ CCI_REG8(0x56a3), 0x6c },
	{ CCI_REG8(0x56a4), 0x01 },
	{ CCI_REG8(0x56a5), 0x35 },
	{ CCI_REG8(0x56a6), 0x02 },
	{ CCI_REG8(0x56a7), 0x5b },
	{ CCI_REG8(0x56a8), 0x01 },
	{ CCI_REG8(0x56a9), 0x80 },
	{ CCI_REG8(0x56aa), 0x02 },
	{ CCI_REG8(0x56ab), 0x72 },
	{ CCI_REG8(0x56ac), 0x01 },
	{ CCI_REG8(0x56ad), 0x2f },
	{ CCI_REG8(0x56ae), 0x02 },
	{ CCI_REG8(0x56af), 0x55 },
	{ CCI_REG8(0x5902), 0x0e },
	{ CCI_REG8(0x5a69), 0x01 },
	{ CCI_REG8(0x5d90), 0x03 },
	{ CCI_REG8(0x5d91), 0x0a },
	{ CCI_REG8(0x5d92), 0x1f },
	{ CCI_REG8(0x5d93), 0x05 },
	{ CCI_REG8(0x5d97), 0x1f },
	{ CCI_REG8(0x5d9a), 0x06 },
	{ CCI_REG8(0x5d9c), 0x1f },
	{ CCI_REG8(0x5da1), 0x1f },
	{ CCI_REG8(0x5da6), 0x1f },
	{ CCI_REG8(0x5da8), 0x1f },
	{ CCI_REG8(0x5dab), 0x1f },
	{ CCI_REG8(0x5e3e), 0x00 },
	{ CCI_REG8(0x5e3f), 0x00 },
	{ CCI_REG8(0x5e41), 0x00 },
	{ CCI_REG8(0x5e48), 0x00 },
	{ CCI_REG8(0x5e49), 0x00 },
	{ CCI_REG8(0x5e4a), 0x00 },
	{ CCI_REG8(0x5e4c), 0x00 },
	{ CCI_REG8(0x5e4d), 0x00 },
	{ CCI_REG8(0x5e4e), 0x00 },
	{ CCI_REG8(0x6026), 0x03 },
	{ CCI_REG8(0x6028), 0x03 },
	{ CCI_REG8(0x602a), 0x03 },
	{ CCI_REG8(0x602c), 0x03 },
	{ CCI_REG8(0x602f), 0x03 },
	{ CCI_REG8(0x6036), 0x03 },
	{ CCI_REG8(0x6038), 0x03 },
	{ CCI_REG8(0x603a), 0x03 },
	{ CCI_REG8(0x603c), 0x03 },
	{ CCI_REG8(0x603f), 0x03 },
	{ CCI_REG8(0x6074), 0x19 },
	{ CCI_REG8(0x6076), 0x19 },
	{ CCI_REG8(0x6078), 0x19 },
	{ CCI_REG8(0x607a), 0x19 },
	{ CCI_REG8(0x607d), 0x19 },
	{ CCI_REG8(0x6084), 0x32 },
	{ CCI_REG8(0x6086), 0x32 },
	{ CCI_REG8(0x6088), 0x32 },
	{ CCI_REG8(0x608a), 0x32 },
	{ CCI_REG8(0x608d), 0x32 },
	{ CCI_REG8(0x62f9), 0x14 },
	{ CCI_REG8(0x630d), 0x0d },
	{ CCI_REG8(0x6317), 0x0d },
	{ CCI_REG8(0x6352), 0x00 },
	{ CCI_REG8(0x6353), 0x5f },
	{ CCI_REG8(0x6366), 0x00 },
	{ CCI_REG8(0x6367), 0x5f },
	{ CCI_REG8(0x63b2), 0x00 },
	{ CCI_REG8(0x63b3), 0xc6 },
	{ CCI_REG8(0x63c6), 0x00 },
	{ CCI_REG8(0x63c7), 0xc6 },
	{ CCI_REG8(0x8bdb), 0x02 },
	{ CCI_REG8(0x8bde), 0x02 },
	{ CCI_REG8(0x8be1), 0x2d },
	{ CCI_REG8(0x8be4), 0x00 },
	{ CCI_REG8(0x8be5), 0x00 },
	{ CCI_REG8(0x8be6), 0x01 },
	{ CCI_REG8(0x9002), 0x14 },
	{ CCI_REG8(0x9200), 0xb5 },
	{ CCI_REG8(0x9201), 0x9e },
	{ CCI_REG8(0x9202), 0xb5 },
	{ CCI_REG8(0x9203), 0x42 },
	{ CCI_REG8(0x9204), 0xb5 },
	{ CCI_REG8(0x9205), 0x43 },
	{ CCI_REG8(0x9206), 0xbd },
	{ CCI_REG8(0x9207), 0x20 },
	{ CCI_REG8(0x9208), 0xbd },
	{ CCI_REG8(0x9209), 0x22 },
	{ CCI_REG8(0x920a), 0xbd },
	{ CCI_REG8(0x920b), 0x23 },
	{ CCI_REG8(0xb5d7), 0x10 },
	{ CCI_REG8(0xbd24), 0x00 },
	{ CCI_REG8(0xbd25), 0x00 },
	{ CCI_REG8(0xbd26), 0x00 },
	{ CCI_REG8(0xbd27), 0x00 },
	{ CCI_REG8(0xbd28), 0x00 },
	{ CCI_REG8(0xbd29), 0x00 },
	{ CCI_REG8(0xbd2a), 0x00 },
	{ CCI_REG8(0xbd2b), 0x00 },
	{ CCI_REG8(0xbd2c), 0x32 },
	{ CCI_REG8(0xbd2d), 0x70 },
	{ CCI_REG8(0xbd2e), 0x25 },
	{ CCI_REG8(0xbd2f), 0x30 },
	{ CCI_REG8(0xbd30), 0x3b },
	{ CCI_REG8(0xbd31), 0xe0 },
	{ CCI_REG8(0xbd32), 0x69 },
	{ CCI_REG8(0xbd33), 0x40 },
	{ CCI_REG8(0xbd34), 0x25 },
	{ CCI_REG8(0xbd35), 0x90 },
	{ CCI_REG8(0xbd36), 0x58 },
	{ CCI_REG8(0xbd37), 0x00 },
	{ CCI_REG8(0xbd38), 0x00 },
	{ CCI_REG8(0xbd39), 0x00 },
	{ CCI_REG8(0xbd3a), 0x00 },
	{ CCI_REG8(0xbd3b), 0x00 },
	{ CCI_REG8(0xbd3c), 0x32 },
	{ CCI_REG8(0xbd3d), 0x70 },
	{ CCI_REG8(0xbd3e), 0x25 },
	{ CCI_REG8(0xbd3f), 0x90 },
	{ CCI_REG8(0xbd40), 0x58 },
	{ CCI_REG8(0xbd41), 0x00 },
	{ CCI_REG8(0x793b), 0x01 },
	{ CCI_REG8(0xacc6), 0x00 },
	{ CCI_REG8(0xacf5), 0x00 },
	{ CCI_REG8(0x793b), 0x00 },
	{ CCI_REG8(0x1f04), 0xb3 },
	{ CCI_REG8(0x1f05), 0x01 },
	{ CCI_REG8(0x1f06), 0x07 },
	{ CCI_REG8(0x1f07), 0x66 },
	{ CCI_REG8(0x1f08), 0x01 },
	{ CCI_REG8(0x4d18), 0x00 },
	{ CCI_REG8(0x4d19), 0x9d },
	{ CCI_REG8(0x4d88), 0x00 },
	{ CCI_REG8(0x4d89), 0x97 },
	{ CCI_REG8(0x5c57), 0x0a },
	{ CCI_REG8(0x5d94), 0x1f },
	{ CCI_REG8(0x5d9e), 0x1f },
	{ CCI_REG8(0x33f2), 0x01 },
	{ CCI_REG8(0x1f04), 0xa3 },
	{ CCI_REG8(0x1f05), 0x01 },
	{ CCI_REG8(0x4d18), 0x00 },
	{ CCI_REG8(0x4d19), 0xb1 },
	{ CCI_REG8(0x4d88), 0x00 },
	{ CCI_REG8(0x4d89), 0xab },
	{ CCI_REG8(0x5c57), 0x09 },
	{ CCI_REG8(0x5d94), 0x0a },
	{ CCI_REG8(0x5d9e), 0x0a },
	{ CCI_REG8(0x60c6), 0x36 },
	{ CCI_REG8(0x60c8), 0x36 },
	{ CCI_REG8(0x60d6), 0x36 },
	{ CCI_REG8(0x60d8), 0x36 },
	{ CCI_REG8(0x33f2), 0x02 },
	{ CCI_REG8(0x1f08), 0x00 },
};

static const struct cci_reg_sequence imx766_custom1_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x7a },
	{ CCI_REG8(0x0343), 0x00 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0x68 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x17 },
	{ CCI_REG8(0x034b), 0xff },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3005), 0x02 },
	{ CCI_REG8(0x3120), 0x04 },
	{ CCI_REG8(0x3121), 0x01 },
	{ CCI_REG8(0x3200), 0x41 },
	{ CCI_REG8(0x3201), 0x41 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x10 },
	{ CCI_REG8(0x040d), 0x00 },
	{ CCI_REG8(0x040e), 0x0c },
	{ CCI_REG8(0x040f), 0x00 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x00 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x00 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xf8 },
	{ CCI_REG8(0x030b), 0x04 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x51 },
	{ CCI_REG8(0x30cb), 0x00 },
	{ CCI_REG8(0x30cc), 0x10 },
	{ CCI_REG8(0x30cd), 0x00 },
	{ CCI_REG8(0x30ce), 0x03 },
	{ CCI_REG8(0x30cf), 0x00 },
	{ CCI_REG8(0x319c), 0x01 },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0x01 },
	{ CCI_REG8(0x3802), 0x02 },
	{ CCI_REG8(0x3847), 0x03 },
	{ CCI_REG8(0x38b0), 0x00 },
	{ CCI_REG8(0x38b1), 0x64 },
	{ CCI_REG8(0x38b2), 0x00 },
	{ CCI_REG8(0x38b3), 0x64 },
	{ CCI_REG8(0x38c4), 0x00 },
	{ CCI_REG8(0x38c5), 0x64 },
	{ CCI_REG8(0x4c3a), 0x02 },
	{ CCI_REG8(0x4c3b), 0xd2 },
	{ CCI_REG8(0x4c68), 0x04 },
	{ CCI_REG8(0x4c69), 0x7e },
	{ CCI_REG8(0x4cf8), 0x0f },
	{ CCI_REG8(0x4cf9), 0x40 },
	{ CCI_REG8(0x4db8), 0x08 },
	{ CCI_REG8(0x4db9), 0x98 },
	{ CCI_REG8(0x0202), 0x0c },
	{ CCI_REG8(0x0203), 0x38 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x17 },
	{ CCI_REG8(0x3805), 0xc0 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x0860), 0x01 },
	{ CCI_REG8(0x0861), 0x2d },
	{ CCI_REG8(0x0862), 0x01 },
	{ CCI_REG8(0x0863), 0x2d },
	{ CCI_REG8(0x30b4), 0x01 },
	{ CCI_REG8(0x3066), 0x00 },
	{ CCI_REG8(0x3067), 0x30 },
	{ CCI_REG8(0x3068), 0x06 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3070), 0x01 },
	{ CCI_REG8(0x3077), 0x01 },
	{ CCI_REG8(0x3078), 0x30 },
	{ CCI_REG8(0x3079), 0x07 },
	{ CCI_REG8(0x307a), 0x30 },
	{ CCI_REG8(0x307b), 0x01 },
	{ CCI_REG8(0x3080), 0x02 },
	{ CCI_REG8(0x3087), 0x02 },
	{ CCI_REG8(0x3088), 0x30 },
	{ CCI_REG8(0x3089), 0x08 },
	{ CCI_REG8(0x308a), 0x30 },
	{ CCI_REG8(0x308b), 0x02 },
	{ CCI_REG8(0x3901), 0x2b },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x12 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x01 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x02 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0x0808), 0x02 },
	{ CCI_REG8(0x084e), 0x00 },
	{ CCI_REG8(0x084f), 0x07 },
	{ CCI_REG8(0x0850), 0x00 },
	{ CCI_REG8(0x0851), 0x07 },
	{ CCI_REG8(0x0852), 0x00 },
	{ CCI_REG8(0x0853), 0x0d },
	{ CCI_REG8(0x0854), 0x00 },
	{ CCI_REG8(0x0855), 0x29 },
	{ CCI_REG8(0x0858), 0x00 },
	{ CCI_REG8(0x0859), 0x1f },
};

struct imx766_mode {
	u32 width;
	u32 height;
	/* line length in pixel-rate units, frame length in lines */
	u32 hts;
	u32 vts_def;
	u32 exposure_def;
	struct v4l2_rect crop;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

static const struct imx766_mode imx766_mode = {
	.width = 4096,
	.height = 3072,
	/*
	 * Vendor custom1: pclk 2380.8 MHz, line length 31232, frame length
	 * 3176.  The line time 31232 / 2380.8 MHz = 13.118 us is 6063 periods
	 * of the 462.17 MHz pixel rate (24.0 fps).
	 */
	.hts = 6063,
	.vts_def = 3176,
	.exposure_def = 3128,	/* custom1 table: 0x0202 = 0x0c38 */
	.crop = {
		.left = 0,
		.top = 0,
		.width = IMX766_NATIVE_WIDTH,
		.height = IMX766_NATIVE_HEIGHT,
	},
	.regs = imx766_custom1_regs,
	.num_regs = ARRAY_SIZE(imx766_custom1_regs),
};

struct imx766 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[IMX766_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
};

static inline struct imx766 *to_imx766(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx766, sd);
}

static int imx766_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx766 *imx766 = to_imx766(sd);
	unsigned int i;
	int ret;

	/*
	 * Stock order (imgsensor pw_seq): MCLK, PDN low, RST low +1 ms,
	 * AVDD +3 ms, DVDD +4 ms, DOVDD +1 ms, MCLK pad +6 ms, PDN high,
	 * RST high +5 ms.  The MCLK pad is muxed by the default pinctrl state.
	 */
	ret = clk_prepare_enable(imx766->xclk);
	if (ret) {
		dev_err(dev, "failed to enable xclk: %d\n", ret);
		return ret;
	}

	gpiod_set_value_cansleep(imx766->powerdown_gpio, 1);
	gpiod_set_value_cansleep(imx766->reset_gpio, 1);
	usleep_range(1000, 1100);

	for (i = 0; i < IMX766_NUM_SUPPLIES; i++) {
		ret = regulator_enable(imx766->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "failed to enable %s: %d\n",
				imx766->supplies[i].supply, ret);
			goto err_supplies;
		}
		usleep_range(imx766_supply_delay_ms[i] * 1000,
			     imx766_supply_delay_ms[i] * 1000 + 100);
	}

	usleep_range(6000, 6100);
	gpiod_set_value_cansleep(imx766->powerdown_gpio, 0);
	gpiod_set_value_cansleep(imx766->reset_gpio, 0);
	usleep_range(5000, 6000);

	return 0;

err_supplies:
	while (i--)
		regulator_disable(imx766->supplies[i].consumer);
	gpiod_set_value_cansleep(imx766->reset_gpio, 1);
	clk_disable_unprepare(imx766->xclk);
	return ret;
}

static int imx766_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx766 *imx766 = to_imx766(sd);
	int i;

	/* stock: the power-up list in reverse, everything low / off */
	gpiod_set_value_cansleep(imx766->reset_gpio, 1);
	gpiod_set_value_cansleep(imx766->powerdown_gpio, 1);
	usleep_range(1000, 1100);

	for (i = IMX766_NUM_SUPPLIES - 1; i >= 0; i--) {
		regulator_disable(imx766->supplies[i].consumer);
		usleep_range(1000, 1100);
	}

	clk_disable_unprepare(imx766->xclk);

	return 0;
}

static int imx766_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx766 *imx766 = container_of(ctrl->handler, struct imx766,
					     ctrls);
	const struct imx766_mode *mode = &imx766_mode;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = mode->height + ctrl->val -
				   IMX766_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(imx766->exposure,
					       imx766->exposure->minimum,
					       exposure_max,
					       imx766->exposure->step,
					       min_t(s64, mode->exposure_def,
						     exposure_max));
		if (ret)
			return ret;
	}

	/* applied when streaming starts if the sensor is powered off now */
	if (!pm_runtime_get_if_active(imx766->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx766->regmap, IMX766_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx766->regmap, IMX766_REG_ANALOGUE_GAIN, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx766->regmap, IMX766_REG_FRAME_LENGTH,
			  mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(imx766->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx766_ctrl_ops = {
	.s_ctrl = imx766_set_ctrl,
};

static int imx766_init_controls(struct imx766 *imx766)
{
	const struct imx766_mode *mode = &imx766_mode;
	struct v4l2_ctrl_handler *hdl = &imx766->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	u32 hblank, vblank_def;
	int ret;

	ret = v4l2_fwnode_device_parse(imx766->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);

	ctrl = v4l2_ctrl_new_int_menu(hdl, &imx766_ctrl_ops, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(imx766_link_freq_menu) - 1, 0,
				      imx766_link_freq_menu);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  IMX766_PIXEL_RATE, IMX766_PIXEL_RATE, 1,
			  IMX766_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	ctrl = v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_HBLANK,
				 hblank, hblank, 1, hblank);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = mode->vts_def - mode->height;
	v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_VBLANK, vblank_def,
			  IMX766_VTS_MAX - mode->height, IMX766_VTS_STEP,
			  vblank_def);

	imx766->exposure = v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX766_EXPOSURE_MIN,
					     mode->vts_def - IMX766_EXPOSURE_MARGIN,
					     IMX766_EXPOSURE_STEP,
					     mode->exposure_def);

	v4l2_ctrl_new_std(hdl, &imx766_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX766_ANA_GAIN_MIN, IMX766_ANA_GAIN_MAX,
			  IMX766_ANA_GAIN_STEP, IMX766_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_fwnode_properties(hdl, &imx766_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	imx766->sd.ctrl_handler = hdl;

	return 0;
}

static void imx766_update_fmt(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = imx766_mode.width;
	fmt->height = imx766_mode.height;
	fmt->code = IMX766_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx766_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx766 *imx766 = to_imx766(sd);
	const struct imx766_mode *mode = &imx766_mode;
	int ret;

	ret = pm_runtime_resume_and_get(imx766->dev);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(imx766->regmap, imx766_init_regs,
				  ARRAY_SIZE(imx766_init_regs), NULL);
	if (ret) {
		dev_err(imx766->dev, "failed to write init table: %d\n", ret);
		goto err_put;
	}

	/* vendor sensor_init(): orientation right after the init table */
	ret = cci_write(imx766->regmap, IMX766_REG_ORIENTATION,
			IMX766_ORIENTATION_STOCK, NULL);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(imx766->regmap, mode->regs, mode->num_regs,
				  NULL);
	if (ret) {
		dev_err(imx766->dev, "failed to write mode table: %d\n", ret);
		goto err_put;
	}

	ret = __v4l2_ctrl_handler_setup(imx766->sd.ctrl_handler);
	if (ret)
		goto err_put;

	ret = cci_write(imx766->regmap, IMX766_REG_MODE_SELECT,
			IMX766_MODE_STREAMING, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(imx766->dev);
	return ret;
}

static int imx766_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx766 *imx766 = to_imx766(sd);
	int ret;

	ret = cci_write(imx766->regmap, IMX766_REG_MODE_SELECT,
			IMX766_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(imx766->dev);

	return ret;
}

static int imx766_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = IMX766_MBUS_CODE;

	return 0;
}

static int imx766_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != IMX766_MBUS_CODE)
		return -EINVAL;

	fse->min_width = imx766_mode.width;
	fse->max_width = imx766_mode.width;
	fse->min_height = imx766_mode.height;
	fse->max_height = imx766_mode.height;

	return 0;
}

static int imx766_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* one mode: whatever is asked for, the mode's format is returned */
	imx766_update_fmt(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int imx766_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX766_NATIVE_WIDTH;
		sel->r.height = IMX766_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx766_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	imx766_update_fmt(v4l2_subdev_state_get_format(state, 0));
	*v4l2_subdev_state_get_crop(state, 0) = imx766_mode.crop;

	return 0;
}

static const struct v4l2_subdev_video_ops imx766_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx766_pad_ops = {
	.enum_mbus_code = imx766_enum_mbus_code,
	.enum_frame_size = imx766_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx766_set_fmt,
	.get_selection = imx766_get_selection,
	.enable_streams = imx766_enable_streams,
	.disable_streams = imx766_disable_streams,
};

static const struct v4l2_subdev_ops imx766_subdev_ops = {
	.video = &imx766_video_ops,
	.pad = &imx766_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx766_internal_ops = {
	.init_state = imx766_init_state,
};

static const struct media_entity_operations imx766_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int imx766_identify(struct imx766 *imx766)
{
	u64 id;
	int ret;

	ret = cci_read(imx766->regmap, IMX766_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(imx766->dev, ret,
				     "failed to read chip id\n");

	if (id != IMX766_CHIP_ID)
		return dev_err_probe(imx766->dev, -ENODEV,
				     "chip id mismatch: %#llx != %#x\n", id,
				     IMX766_CHIP_ID);

	return 0;
}

static int imx766_check_hwcfg(struct imx766 *imx766)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct device *dev = imx766->dev;
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0, 0);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to parse endpoint (C-PHY expected)\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX766_DATA_LANES) {
		ret = dev_err_probe(dev, -EINVAL,
				    "%u data lanes not supported (only %u trios)\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    IMX766_DATA_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx766_link_freq_menu,
				       ARRAY_SIZE(imx766_link_freq_menu),
				       &freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int imx766_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx766 *imx766;
	unsigned long rate;
	unsigned int i;
	int ret;

	imx766 = devm_kzalloc(dev, sizeof(*imx766), GFP_KERNEL);
	if (!imx766)
		return -ENOMEM;

	imx766->dev = dev;
	v4l2_i2c_subdev_init(&imx766->sd, client, &imx766_subdev_ops);

	ret = imx766_check_hwcfg(imx766);
	if (ret)
		return ret;

	imx766->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx766->regmap))
		return dev_err_probe(dev, PTR_ERR(imx766->regmap),
				     "failed to init CCI\n");

	imx766->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx766->xclk))
		return dev_err_probe(dev, PTR_ERR(imx766->xclk),
				     "failed to get xclk\n");

	rate = clk_get_rate(imx766->xclk);
	if (rate != IMX766_XCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "xclk %lu Hz not supported (%lu Hz)\n",
				     rate, IMX766_XCLK_FREQ);

	for (i = 0; i < IMX766_NUM_SUPPLIES; i++)
		imx766->supplies[i].supply = imx766_supply_names[i];
	ret = devm_regulator_bulk_get(dev, IMX766_NUM_SUPPLIES,
				      imx766->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	imx766->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx766->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx766->reset_gpio),
				     "failed to get reset gpio\n");

	imx766->powerdown_gpio = devm_gpiod_get_optional(dev, "powerdown",
							 GPIOD_OUT_HIGH);
	if (IS_ERR(imx766->powerdown_gpio))
		return dev_err_probe(dev, PTR_ERR(imx766->powerdown_gpio),
				     "failed to get powerdown gpio\n");

	ret = imx766_power_on(dev);
	if (ret)
		return ret;

	ret = imx766_identify(imx766);
	if (ret)
		goto err_power_off;

	ret = imx766_init_controls(imx766);
	if (ret)
		goto err_power_off;

	imx766->sd.internal_ops = &imx766_internal_ops;
	imx766->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx766->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx766->sd.entity.ops = &imx766_entity_ops;
	imx766->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx766->sd.entity, 1, &imx766->pad);
	if (ret)
		goto err_ctrls;

	imx766->sd.state_lock = imx766->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&imx766->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx766->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_pm;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&imx766->sd);
err_entity:
	media_entity_cleanup(&imx766->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx766->ctrls);
err_power_off:
	imx766_power_off(dev);
	return ret;
}

static void imx766_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx766 *imx766 = to_imx766(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx766->ctrls);

	pm_runtime_disable(imx766->dev);
	if (!pm_runtime_status_suspended(imx766->dev))
		imx766_power_off(imx766->dev);
	pm_runtime_set_suspended(imx766->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx766_pm_ops, imx766_power_off,
				 imx766_power_on, NULL);

static const struct of_device_id imx766_of_match[] = {
	{ .compatible = "sony,imx766" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx766_of_match);

static struct i2c_driver imx766_driver = {
	.driver = {
		.name = "imx766",
		.of_match_table = imx766_of_match,
		.pm = pm_ptr(&imx766_pm_ops),
	},
	.probe = imx766_probe,
	.remove = imx766_remove,
};
module_i2c_driver(imx766_driver);

MODULE_DESCRIPTION("Sony IMX766 image sensor driver");
MODULE_LICENSE("GPL");
