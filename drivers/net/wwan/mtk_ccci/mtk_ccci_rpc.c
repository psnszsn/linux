// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 CCCI modem: board services
 *
 * The modem asks the AP over RPC for board data it cannot see itself:
 * the SoC pins of its SIM and band detection functions, the board
 * identification ADC, the selection of its RF calibration (DRDI) and the
 * mapping of its data queues.
 *
 * Copyright (c) 2026 Vlad Panazan <git@praznet.com>
 */

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/unaligned.h>

#include "mtk_ccci.h"
#include "mtk_ccci_dpmaif.h"

#define RPC_MAX_ARGS		6
#define RPC_MAX_LEN		2048
#define RPC_RESPONSE		0xffff0000

/* Status codes of the vendor RPC protocol */
#define RPC_NO_OP		(-1)
#define RPC_FAILED		(-1)
#define RPC_PARAM_ERROR		(-2)
#define RPC_GPIO_ERROR		(-5)
#define RPC_EINT_NAME_ERROR	(-11)
#define RPC_EINT_TYPE_ERROR	(-12)

/* Requests */
#define RPC_GET_GPIO_NUM	0x4002
#define RPC_GET_EINT_ATTR	0x4005
#define RPC_GET_GPIO_VAL	0x4006
#define RPC_GET_ADC_VAL		0x4007
#define RPC_GET_GPIO_ADC	0x4009
#define RPC_LHIF_MAPPING	0x400d
#define RPC_GET_DTS_VAL		0x400e
#define RPC_GET_SAR_TABLE	0x4010
#define RPC_DRDI		0x4014
#define RPC_RF_ECID		0x4016

/* GPIO_ADC request: 10 GPIO names of 34 bytes, 10 pins, ADC samples */
#define GPIO_ADC_REQ_LEN	425
#define GPIO_ADC_NAMES		10
#define GPIO_ADC_NAME_LEN	34
#define GPIO_ADC_PINS		344
#define GPIO_ADC_SAMPLES	421
#define GPIO_ADC_GET_NUM	BIT(0)
#define GPIO_ADC_GET_VAL	BIT(1)
#define GPIO_ADC_GET_ADC_CH	BIT(4)
#define GPIO_ADC_GET_ADC_VAL	BIT(5)
#define MD_ADC_MAX_SAMPLES	1024

/* DTS request: type byte, flag, 64-byte property name */
#define DTS_REQ_LEN		66
#define DTS_REPLY_LEN		68
/* Value of properties this board does not have */
#define DTS_UNAVAILABLE		0x0f

/* RF ECID telemetry: 44-byte header, then up to ten 40-byte records */
#define RF_ECID_LEN		444
#define RF_ECID_COUNT		40
#define RF_ECID_MAX		10

/* DRDI v3: select ranges of the DRDI image, then copy them */
#define DRDI_REQ_LEN		188
#define DRDI_INIT		1
#define DRDI_COPY		2
#define DRDI_VERSION		3
#define DRDI_MAX_RANGES		15
#define DRDI_REPLY_LEN		8

#define SIM_HOT_PLUG_DEBOUNCE_MS	10

static const char * const ccci_band_gpio_names[] = {
	"GPIO_FDD_Band_Support_Detection_1",
	"GPIO_FDD_Band_Support_Detection_2",
};

static const char * const ccci_sim_pin_names[] = {
	"HOT_PLUG", "SCLK", "SRST", "SIO",
};

struct rpc_arg {
	const u8 *data;
	u32 len;
};

/* Band detection straps, the only pins whose level the modem may read */
static int ccci_rpc_gpio_value(struct mtk_ccci *ccci, u32 pin, u32 *value)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ccci->num_band_gpios; i++) {
		if (ccci->band_pin[i] != pin)
			continue;
		ret = gpiod_get_raw_value_cansleep(ccci->band_gpio[i]);
		if (ret < 0)
			return ret;
		*value = ret;
		return 0;
	}

	return -EINVAL;
}

static int ccci_rpc_gpio_by_name(struct mtk_ccci *ccci, const char *name,
				 u32 *pin, u32 *value)
{
	unsigned int i;

	if (!memchr(name, 0, GPIO_ADC_NAME_LEN))
		return -EINVAL;

	for (i = 0; i < ccci->num_band_gpios; i++) {
		if (!strcmp(name, ccci_band_gpio_names[i])) {
			*pin = ccci->band_pin[i];
			return ccci_rpc_gpio_value(ccci, *pin, value);
		}
	}

	return -ENOENT;
}

static u32 ccci_rpc_gpio_adc(struct mtk_ccci *ccci, const struct rpc_arg *arg,
			     __le32 *resp)
{
	u16 req = get_unaligned_le16(arg->data);
	u16 mask = get_unaligned_le16(arg->data + 2);
	unsigned int i;

	resp[1] = cpu_to_le32(2);
	resp[3] = 0;
	resp[4] = cpu_to_le32(88);
	memset(&resp[5], DTS_UNAVAILABLE, 88);

	for (i = 0; i < GPIO_ADC_NAMES; i++) {
		u32 pin, value;
		int ret;

		if (!(mask & BIT(i)) || !(req & (GPIO_ADC_GET_NUM | GPIO_ADC_GET_VAL)))
			continue;

		if (req & GPIO_ADC_GET_NUM) {
			ret = ccci_rpc_gpio_by_name(ccci, (const char *)arg->data +
						    4 + i * GPIO_ADC_NAME_LEN,
						    &pin, &value);
		} else {
			pin = get_unaligned_le32(arg->data + GPIO_ADC_PINS + 4 * i);
			ret = ccci_rpc_gpio_value(ccci, pin, &value);
		}
		if (ret)
			continue;

		if (req & GPIO_ADC_GET_NUM)
			resp[5 + i] = cpu_to_le32(pin);
		if (req & GPIO_ADC_GET_VAL)
			resp[15 + i] = cpu_to_le32(value);
	}

	if (req & (GPIO_ADC_GET_ADC_CH | GPIO_ADC_GET_ADC_VAL)) {
		u32 samples = get_unaligned_le32(arg->data + GPIO_ADC_SAMPLES);

		if (ccci->adc_raw >= 0 && samples <= MD_ADC_MAX_SAMPLES) {
			if (req & GPIO_ADC_GET_ADC_CH)
				resp[25] = cpu_to_le32(ccci->board->adc_channel);
			if (req & GPIO_ADC_GET_ADC_VAL)
				resp[26] = cpu_to_le32(ccci->adc_raw * samples);
		}
	}

	return 108;
}

static int ccci_rpc_sim_pin(struct mtk_ccci *ccci, const char *name)
{
	unsigned int sim, i;
	char buf[32];

	for (sim = 0; sim < ccci->num_sims; sim++) {
		for (i = 0; i < ARRAY_SIZE(ccci_sim_pin_names); i++) {
			snprintf(buf, sizeof(buf), "GPIO_SIM%u_%s", sim + 1,
				 ccci_sim_pin_names[i]);
			if (!strcmp(name, buf))
				return ccci->sim_pins[sim][i];
		}
	}

	return RPC_GPIO_ERROR;
}

/* Attributes of the SIM hot plug interrupt of the modem */
static int ccci_rpc_sim_eint(struct mtk_ccci *ccci, const char *name, u32 type,
			     s32 *value)
{
	unsigned int sim;
	char buf[32];

	for (sim = 0; sim < ccci->num_sims; sim++) {
		/* number, debounce, polarity, sensitivity, socket, dedicated, source */
		const s32 attrs[] = {
			sim, SIM_HOT_PLUG_DEBOUNCE_MS, 0, 0, 0, 0, sim + 1,
		};

		snprintf(buf, sizeof(buf), "MD1_SIM%u_HOT_PLUG_EINT", sim + 1);
		if (strcmp(name, buf))
			continue;
		if (type >= ARRAY_SIZE(attrs))
			return RPC_EINT_TYPE_ERROR;
		*value = attrs[type];
		return 0;
	}

	return RPC_EINT_NAME_ERROR;
}

/*
 * DRDI selects the RF calibration of this board out of the DRDI image.
 * Returns an RPC status.
 */
static s32 ccci_rpc_drdi(struct mtk_ccci *ccci, const u8 *req, u32 len,
			 u8 *reply)
{
	const struct ccci_smem_region *r = &ccci->layout.rgn[SMEM_USER_MD_DRDI];
	const struct firmware *fw = ccci->drdi_fw;
	void __iomem *dst;
	unsigned int i;

	memset(reply, 0, DRDI_REPLY_LEN);
	reply[0] = 0xff;
	if (len != DRDI_REQ_LEN)
		return RPC_PARAM_ERROR;

	reply[1] = req[1];
	if (!fw || !r->valid || r->size != SZ_64K || r->nomap)
		return RPC_FAILED;

	if (req[0] == DRDI_INIT) {
		unsigned int count = req[5];

		reply[4] = DRDI_VERSION;
		reply[6] = 0xff;
		if (req[4] != DRDI_VERSION || count > DRDI_MAX_RANGES)
			return RPC_PARAM_ERROR;

		for (i = 0; i < count; i++) {
			u32 off = get_unaligned_le32(req + 8 + i * 8);
			u32 n = get_unaligned_le32(req + 12 + i * 8);

			if (off > fw->size || n > fw->size - off)
				return RPC_PARAM_ERROR;
		}

		ccci->drdi_ranges = count;
		ccci->drdi_ready = true;
		reply[0] = 0;
		reply[6] = 0;
		return 0;
	}

	if (req[0] != DRDI_COPY || !ccci->drdi_ready)
		return RPC_PARAM_ERROR;

	for (i = 0; i < ccci->drdi_ranges; i++) {
		u32 src = get_unaligned_le32(req + 8 + i * 12);
		u32 off = get_unaligned_le32(req + 12 + i * 12);
		u32 n = get_unaligned_le32(req + 16 + i * 12);

		if (src > fw->size || n > fw->size - src ||
		    off > r->size || n > r->size - off)
			return RPC_PARAM_ERROR;
	}

	dst = ccci_smem_map(ccci, SMEM_USER_MD_DRDI);
	if (!dst)
		return RPC_FAILED;

	for (i = 0; i < ccci->drdi_ranges; i++) {
		u32 src = get_unaligned_le32(req + 8 + i * 12);
		u32 off = get_unaligned_le32(req + 12 + i * 12);
		u32 n = get_unaligned_le32(req + 16 + i * 12);

		if (n)
			memcpy_toio(dst + off, fw->data + src, n);
	}
	wmb();	/* copied before the reply */
	iounmap(dst);

	reply[0] = 0;
	reply[4] = req[4] == 1 ? 0 : 0xff;

	return 0;
}

/*
 * Answer an RPC request. Returns false to keep it in its ring when the
 * reply does not fit yet. Called with ring_lock held.
 */
bool ccci_rpc_rx(struct mtk_ccci *ccci, const struct ccci_header *request,
		 const u8 *body, u32 len)
{
	struct ccci_header h = *request;
	struct rpc_arg args[RPC_MAX_ARGS];
	u32 op, count, off = 8, i, used;
	__le32 resp[32] = {};
	s32 status;
	int ret;

	if (len < 8 || len > RPC_MAX_LEN || le32_to_cpu(request->reserved) > 2)
		return true;

	op = get_unaligned_le32(body);
	count = get_unaligned_le32(body + 4);
	if (count > RPC_MAX_ARGS || op & RPC_RESPONSE)
		return true;

	for (i = 0; i < count; i++) {
		u32 n;

		if (off > len - 4)
			return true;
		n = get_unaligned_le32(body + off);
		off += 4;
		if (ALIGN(n, 4) > len - off || n > len - off)
			return true;
		args[i].data = body + off;
		args[i].len = n;
		off += ALIGN(n, 4);
	}
	if (off != len)
		return true;

	/* One status argument unless the request is known */
	resp[0] = cpu_to_le32(op | RPC_RESPONSE);
	resp[1] = cpu_to_le32(1);
	resp[2] = cpu_to_le32(4);
	resp[3] = cpu_to_le32(RPC_NO_OP);
	used = 16;

	switch (op) {
	case RPC_GET_GPIO_ADC:
		if (count == 1 && args[0].len == GPIO_ADC_REQ_LEN) {
			used = ccci_rpc_gpio_adc(ccci, &args[0], resp);
			break;
		}
		status = RPC_PARAM_ERROR;
		goto status_reply;

	case RPC_GET_GPIO_VAL:
	case RPC_GET_ADC_VAL:
		status = RPC_PARAM_ERROR;
		if (count == 1 && args[0].len == 4) {
			u32 value;

			if (op == RPC_GET_ADC_VAL)
				status = ccci->adc_raw;
			else if (ccci_rpc_gpio_value(ccci,
						     get_unaligned_le32(args[0].data),
						     &value))
				status = RPC_GPIO_ERROR;
			else
				status = value;
		}
		goto status_reply;

	case RPC_GET_GPIO_NUM:
	case RPC_GET_EINT_ATTR: {
		char name[64] = {};

		status = RPC_PARAM_ERROR;
		if (count < 2 || !args[0].len || args[0].len >= sizeof(name))
			goto status_reply;
		memcpy(name, args[0].data, args[0].len);

		if (op == RPC_GET_GPIO_NUM) {
			status = ccci_rpc_sim_pin(ccci, name);
		} else {
			u32 type = count == 3 && args[2].len == 4 ?
				   get_unaligned_le32(args[2].data) : ~0U;
			s32 value;

			ret = ccci_rpc_sim_eint(ccci, name, type, &value);
			resp[1] = cpu_to_le32(2);
			resp[3] = cpu_to_le32(ret);
			resp[4] = cpu_to_le32(4);
			resp[5] = cpu_to_le32(ret ? ret : value);
			used = 24;
			break;
		}
		goto status_reply;
	}

	case RPC_GET_DTS_VAL:
		if (count == 1 && args[0].len == DTS_REQ_LEN &&
		    memchr(args[0].data + 2, 0, DTS_REQ_LEN - 2)) {
			resp[1] = cpu_to_le32(2);
			resp[3] = 0;
			resp[4] = cpu_to_le32(DTS_REPLY_LEN);
			memset(&resp[5], DTS_UNAVAILABLE, DTS_REPLY_LEN);
			used = 88;
			break;
		}
		status = RPC_PARAM_ERROR;
		goto status_reply;

	case RPC_GET_SAR_TABLE:
		status = ccci->board->sar_table;
		goto status_reply;

	case RPC_DRDI:
		resp[1] = cpu_to_le32(2);
		resp[4] = cpu_to_le32(DRDI_REPLY_LEN);
		resp[3] = cpu_to_le32(count == 1 ?
				      ccci_rpc_drdi(ccci, args[0].data,
						    args[0].len, (u8 *)&resp[5]) :
				      RPC_PARAM_ERROR);
		used = 28;
		break;

	case RPC_LHIF_MAPPING:
		/* Uplink queue of a data session, applied before its link exists */
		status = RPC_PARAM_ERROR;
		if (count == 1 && args[0].len == 8) {
			ret = ccci_dpmaif_remap(ccci->dpmaif,
						get_unaligned_le32(args[0].data),
						get_unaligned_le32(args[0].data + 4));
			status = ret == -EINVAL ? RPC_PARAM_ERROR :
				 ret ? RPC_FAILED : 0;
		}
		goto status_reply;

	case RPC_RF_ECID:
		/* Telemetry: checked, then dropped */
		status = count == 1 && args[0].len == RF_ECID_LEN &&
			 get_unaligned_le32(args[0].data + RF_ECID_COUNT) <= RF_ECID_MAX ?
			 0 : RPC_PARAM_ERROR;
		goto status_reply;
	}
	goto send;

status_reply:
	/* Status twice: as the return value and as the result argument */
	resp[1] = cpu_to_le32(2);
	resp[3] = cpu_to_le32(status);
	resp[4] = cpu_to_le32(4);
	resp[5] = cpu_to_le32(status);
	used = 24;

send:
	h.channel = cpu_to_le16(CCCI_RPC_TX);
	h.data[1] = cpu_to_le32(CCCI_HEADER_LEN + used);
	ret = ccci_ring_tx(ccci, CCCI_TXQ_RPC, &h, resp, used);
	if (ret == -EAGAIN) {
		mod_delayed_work(ccci->wq, &ccci->rpc_retry,
				 msecs_to_jiffies(CCCI_TX_RETRY_MS));
		return false;
	}
	if (ret)
		dev_warn_ratelimited(ccci->dev, "RPC %#x reply failed: %d\n", op, ret);

	return true;
}

/*
 * The settings of the Unihertz Titan 2 Elite, the only MT6878 board
 * supported. They cannot be chosen by the machine compatible: the boot
 * loader overlays the device tree and replaces the root compatible.
 */
static const struct ccci_board ccci_titan2elite = {
	.sbp_id = 0,
	.rat_mask = 0x7d,	/* NR, C2K, LTE FDD/TDD, WCDMA, GSM */
	.swtp_mode = 1,
	.sar_table = 0,
	.adc_channel = 19,
};

/* Board data: from the device tree, and per board */
int ccci_rpc_init(struct mtk_ccci *ccci)
{
	struct device *dev = ccci->dev;
	struct device_node *np = dev->of_node;
	int i, n, ret;

	ccci->board = &ccci_titan2elite;

	ccci->adc = devm_iio_channel_get(dev, "md");
	if (IS_ERR(ccci->adc))
		return dev_err_probe(dev, PTR_ERR(ccci->adc),
				     "failed to get the board ID ADC\n");

	ret = of_property_read_string(np, "firmware-name", &ccci->drdi_name);
	if (ret)
		return dev_err_probe(dev, ret, "no DRDI firmware name\n");

	n = gpiod_count(dev, "band-detect");
	if (n > 0) {
		if (n > ARRAY_SIZE(ccci->band_gpio))
			return dev_err_probe(dev, -EINVAL,
					     "too many band detection GPIOs\n");

		for (i = 0; i < n; i++) {
			struct of_phandle_args args;

			ccci->band_gpio[i] = devm_gpiod_get_index(dev, "band-detect",
								  i, GPIOD_ASIS);
			if (IS_ERR(ccci->band_gpio[i]))
				return dev_err_probe(dev, PTR_ERR(ccci->band_gpio[i]),
						     "failed to get band detection GPIO\n");

			/* The modem knows the strap by its SoC pin number */
			ret = of_parse_phandle_with_args(np, "band-detect-gpios",
							 "#gpio-cells", i, &args);
			if (ret)
				return ret;
			of_node_put(args.np);
			ccci->band_pin[i] = args.args[0];
		}
		ccci->num_band_gpios = n;
	}

	n = of_property_count_u32_elems(np, "mediatek,sim-pins");
	if (n > 0) {
		if (n % 4 || n > 4 * ARRAY_SIZE(ccci->sim_pins))
			return dev_err_probe(dev, -EINVAL, "invalid SIM pins\n");

		ret = of_property_read_u32_array(np, "mediatek,sim-pins",
						 &ccci->sim_pins[0][0], n);
		if (ret)
			return ret;
		ccci->num_sims = n / 4;
	}

	return 0;
}

int ccci_rpc_start(struct mtk_ccci *ccci)
{
	int ret, raw;

	ccci->drdi_ready = false;
	ccci->drdi_ranges = 0;

	ret = iio_read_channel_raw(ccci->adc, &raw);
	if (ret < 0) {
		dev_err(ccci->dev, "failed to read the board ID: %d\n", ret);
		return ret;
	}
	ccci->adc_raw = raw;

	ret = request_firmware(&ccci->drdi_fw, ccci->drdi_name, ccci->dev);
	if (ret) {
		dev_err(ccci->dev, "failed to load %s: %d\n", ccci->drdi_name, ret);
		return ret;
	}

	return 0;
}

void ccci_rpc_stop(struct mtk_ccci *ccci)
{
	release_firmware(ccci->drdi_fw);
	ccci->drdi_fw = NULL;
}
