// SPDX-License-Identifier: GPL-2.0-only
/*
 * Visionox VTDR6130A 1080x1200 command-mode AMOLED panel with DSC, as used
 * in the Unihertz Titan 2 Elite.
 *
 * Structure based on panel-visionox-vtdr6130.c. The init sequence, power
 * sequence, mode and DSC parameters follow the vendor panel driver; the
 * bootloader runs the same sequence.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

#define VTDR6130A_BL_MAX		0x7ff
#define VTDR6130A_BL_DEFAULT		819

struct vtdr6130a {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vddio_gpio;
	struct gpio_desc *vci_gpio;
	struct gpio_desc *dvdd_gpio;
	bool powered;
};

static inline struct vtdr6130a *to_vtdr6130a(struct drm_panel *panel)
{
	return container_of(panel, struct vtdr6130a, panel);
}

/*
 * The panel takes the first 94 bytes of the DSC picture parameter set (up
 * to and including the RC range parameters and six zero bytes).
 */
#define VTDR6130A_PPS_LEN	94

/*
 * The waits are minimums from the vendor sequence; fsleep() keeps the short
 * ones from rounding up to whole scheduler ticks.
 */
static void vtdr6130a_power_on(struct vtdr6130a *ctx)
{
	fsleep(1000);
	gpiod_set_value_cansleep(ctx->vddio_gpio, 1);
	fsleep(5000);
	gpiod_set_value_cansleep(ctx->vci_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(ctx->dvdd_gpio, 1);
	fsleep(5000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	fsleep(5000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	fsleep(30000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	fsleep(30000);
	ctx->powered = true;
}

static void vtdr6130a_power_off(struct vtdr6130a *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	fsleep(1000);
	gpiod_set_value_cansleep(ctx->dvdd_gpio, 0);
	fsleep(1000);
	gpiod_set_value_cansleep(ctx->vci_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(ctx->vddio_gpio, 0);
	fsleep(2000);
	ctx->powered = false;
}

/*
 * Commands below 0xb0 are sent as DCS writes and the manufacturer commands
 * above as generic writes, like the vendor driver does.
 */
static int vtdr6130a_on(struct vtdr6130a *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;
	u8 pps_cmd[1 + VTDR6130A_PPS_LEN];

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_TEAR_ON, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x09);
	/* refresh rate: 0x00 = 120 Hz, 0x01 = 90 Hz, 0x02 = 60 Hz */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);

	/* PPS, sent as a single DCS long write of command 0x70 */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	pps_cmd[0] = 0x70;
	memcpy(&pps_cmd[1], &pps, VTDR6130A_PPS_LEN);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, pps_cmd, sizeof(pps_cmd));

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf9, 0xa8);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0e);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf9, 0xa1);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x06);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x87);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x09);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x0a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf8, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x03);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x93, 0x93);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x03);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x05);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0xa0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0xaa, 0x00);

	/*
	 * The vendor driver waits 120 ms here and 50 ms after display on. The
	 * panel shows correct frames after 20 ms and none, which halves the
	 * time to turn the screen on; keep twice that margin here.
	 */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 40000, 41000);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static void vtdr6130a_off(struct vtdr6130a *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
}

static int vtdr6130a_prepare(struct drm_panel *panel)
{
	struct vtdr6130a *ctx = to_vtdr6130a(panel);
	int ret;

	/*
	 * The bootloader hands over with the panel powered. Running the init
	 * sequence on a live panel leaves its TE output off, and TE paces
	 * every frame, so start that panel from a full power cycle.
	 */
	if (ctx->powered) {
		vtdr6130a_power_off(ctx);
		msleep(20);
	}
	vtdr6130a_power_on(ctx);

	ret = vtdr6130a_on(ctx);
	if (ret < 0) {
		dev_err(panel->dev, "Failed to initialize panel: %d\n", ret);
		vtdr6130a_power_off(ctx);
		return ret;
	}

	return 0;
}

static int vtdr6130a_unprepare(struct drm_panel *panel)
{
	struct vtdr6130a *ctx = to_vtdr6130a(panel);

	vtdr6130a_off(ctx);
	vtdr6130a_power_off(ctx);

	return 0;
}

/*
 * 120 Hz mode. The panel runs in command mode: the DSI host only uses the
 * active area and the pixel clock, the blanking values are nominal.
 */
static const struct drm_display_mode vtdr6130a_mode = {
	.clock = 197222,
	.hdisplay = 1080,
	.hsync_start = 1180,
	.hsync_end = 1188,
	.htotal = 1280,
	.vdisplay = 1200,
	.vsync_start = 1272,
	.vsync_end = 1276,
	.vtotal = 1284,
	.width_mm = 65,
	.height_mm = 79,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int vtdr6130a_get_modes(struct drm_panel *panel,
			       struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &vtdr6130a_mode);
}

static const struct drm_panel_funcs vtdr6130a_panel_funcs = {
	.prepare = vtdr6130a_prepare,
	.unprepare = vtdr6130a_unprepare,
	.get_modes = vtdr6130a_get_modes,
};

static int vtdr6130a_bl_update_status(struct backlight_device *bl)
{
	struct vtdr6130a *ctx = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);

	/*
	 * The brightness can be written (e.g. restored at boot) long before
	 * the display pipeline is up; a DCS write with the host down only
	 * times out.
	 */
	if (!ctx->panel.enabled)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness);
}

static const struct backlight_ops vtdr6130a_bl_ops = {
	.update_status = vtdr6130a_bl_update_status,
};

static struct backlight_device *vtdr6130a_create_backlight(struct vtdr6130a *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = VTDR6130A_BL_DEFAULT,
		.max_brightness = VTDR6130A_BL_MAX,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					      &vtdr6130a_bl_ops, &props);
}

/* DSC configuration of the panel, also sent to it in the PPS */
static void vtdr6130a_dsc_init(struct drm_dsc_config *dsc)
{
	static const u16 buf_thresh[DSC_NUM_BUF_RANGES - 1] = {
		896, 1792, 2688, 3584, 4480, 5376, 6272, 6720, 7168, 7616, 7744,
		7872, 8000, 8064,
	};
	static const u8 range_min_qp[DSC_NUM_BUF_RANGES] = {
		0, 0, 1, 1, 3, 3, 3, 3, 3, 3, 5, 5, 5, 9, 12,
	};
	static const u8 range_max_qp[DSC_NUM_BUF_RANGES] = {
		4, 4, 5, 6, 7, 7, 7, 8, 9, 10, 10, 11, 11, 12, 13,
	};
	static const s8 range_bpg_ofs[DSC_NUM_BUF_RANGES] = {
		2, 0, 0, -2, -4, -6, -8, -8, -8, -10, -10, -12, -12, -12, -12,
	};
	int i;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 1;
	dsc->pic_width = 1080;
	dsc->pic_height = 1200;
	dsc->slice_width = 540;
	dsc->slice_height = 20;
	dsc->slice_count = 2;
	dsc->slice_chunk_size = 540;
	dsc->bits_per_component = 8;
	dsc->bits_per_pixel = 8 << 4;
	dsc->line_buf_depth = 9;
	dsc->block_pred_enable = true;
	dsc->convert_rgb = true;
	dsc->mux_word_size = 48;
	dsc->initial_xmit_delay = 512;
	dsc->initial_dec_delay = 549;
	dsc->initial_scale_value = 32;
	dsc->scale_increment_interval = 469;
	dsc->scale_decrement_interval = 7;
	dsc->first_line_bpg_offset = 13;
	dsc->nfl_bpg_offset = 1402;
	dsc->slice_bpg_offset = 1302;
	dsc->initial_offset = 6144;
	dsc->final_offset = 4336;
	dsc->flatness_min_qp = 3;
	dsc->flatness_max_qp = 12;
	dsc->rc_model_size = 8192;
	dsc->rc_edge_factor = 6;
	/* as carried by the PPS sent to the panel */
	dsc->rc_quant_incr_limit0 = 11;
	dsc->rc_quant_incr_limit1 = 11;
	dsc->rc_tgt_offset_high = 3;
	dsc->rc_tgt_offset_low = 3;

	for (i = 0; i < DSC_NUM_BUF_RANGES - 1; i++)
		dsc->rc_buf_thresh[i] = buf_thresh[i] >> 6;
	for (i = 0; i < DSC_NUM_BUF_RANGES; i++) {
		dsc->rc_range_params[i].range_min_qp = range_min_qp[i];
		dsc->rc_range_params[i].range_max_qp = range_max_qp[i];
		dsc->rc_range_params[i].range_bpg_offset = range_bpg_ofs[i] & 0x3f;
	}
}

static int vtdr6130a_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct vtdr6130a *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct vtdr6130a, panel,
				   &vtdr6130a_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	/*
	 * The bootloader leaves the panel powered and lit; keep the rails
	 * as they are until the first prepare power-cycles the panel.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");
	ctx->vddio_gpio = devm_gpiod_get(dev, "vddio", GPIOD_ASIS);
	if (IS_ERR(ctx->vddio_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio_gpio),
				     "Failed to get vddio-gpios\n");
	ctx->vci_gpio = devm_gpiod_get(dev, "vci", GPIOD_ASIS);
	if (IS_ERR(ctx->vci_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vci_gpio),
				     "Failed to get vci-gpios\n");
	ctx->dvdd_gpio = devm_gpiod_get(dev, "dvdd", GPIOD_ASIS);
	if (IS_ERR(ctx->dvdd_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->dvdd_gpio),
				     "Failed to get dvdd-gpios\n");

	ctx->dsi = dsi;
	/* Left on by the bootloader */
	ctx->powered = true;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_NO_EOT_PACKET;

	vtdr6130a_dsc_init(&ctx->dsc);
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = vtdr6130a_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void vtdr6130a_remove(struct mipi_dsi_device *dsi)
{
	struct vtdr6130a *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id vtdr6130a_of_match[] = {
	{ .compatible = "visionox,vtdr6130a-titan2" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, vtdr6130a_of_match);

static struct mipi_dsi_driver vtdr6130a_driver = {
	.probe = vtdr6130a_probe,
	.remove = vtdr6130a_remove,
	.driver = {
		.name = "panel-visionox-vtdr6130a",
		.of_match_table = vtdr6130a_of_match,
	},
};
module_mipi_dsi_driver(vtdr6130a_driver);

MODULE_AUTHOR("Vlad Panazan <git@praznet.com>");
MODULE_DESCRIPTION("Visionox VTDR6130A DSI panel driver");
MODULE_LICENSE("GPL");
