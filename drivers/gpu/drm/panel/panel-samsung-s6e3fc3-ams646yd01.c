// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS646YD01 AMOLED panel with the S6E3FC3 display driver IC, as used
 * in the Samsung Galaxy A52 5G. Command mode, 1080x2400, 120/60 Hz, DSC 1.1.
 *
 * The command sequences come from the GPL kernel that Samsung released for
 * SM-A526B. They are those of panel revision I (id 0x80000a).
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#define AMS646YD01_MAX_BRIGHTNESS	1023

struct ams646yd01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset_gpio;
	bool enabled;
	bool gamma_set;
};

static inline struct ams646yd01 *to_ams646yd01(struct drm_panel *panel)
{
	return container_of(panel, struct ams646yd01, panel);
}

static bool ams646yd01_is_60hz(struct ams646yd01 *ctx)
{
	struct drm_connector *connector = ctx->connector;
	struct drm_crtc *crtc = NULL;

	if (connector && connector->state)
		crtc = connector->state->crtc;

	return crtc && crtc->state &&
		drm_mode_vrefresh(&crtc->state->mode) <= 60;
}

static void ams646yd01_reset(struct ams646yd01 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int ams646yd01_on(struct ams646yd01 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct drm_dsc_picture_parameter_set pps;
	bool hz60 = ams646yd01_is_60hz(ctx);
	int ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_exit_sleep_mode(dsi);
	if (ret < 0) {
		dev_err(&dsi->dev, "failed to exit sleep mode: %d\n", ret);
		return ret;
	}
	msleep(30);

	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	if (hz60)
		mipi_dsi_dcs_write_seq(dsi, 0xf2,
				       0x00, 0x05, 0x0e, 0x58, 0x54, 0x01, 0x0c, 0x00,
				       0x04, 0x26, 0xe4, 0x2f, 0xb0, 0x0c, 0x09, 0x74,
				       0x26, 0xe4, 0x0c, 0x00, 0x04, 0x10, 0x00, 0x10,
				       0x26, 0xa8, 0x10, 0x00, 0x10, 0x10, 0x3c, 0x10,
				       0x00, 0x40, 0x30, 0xc8, 0x00, 0xc8, 0x00, 0x00,
				       0xce);
	else
		mipi_dsi_dcs_write_seq(dsi, 0xf2,
				       0x00, 0x05, 0x0e, 0x58, 0x54, 0x01, 0x0c, 0x00,
				       0x04, 0x26, 0xe4, 0x2f, 0xb0, 0x0c, 0x09, 0x74,
				       0x26, 0xe4, 0x0c, 0x00, 0x04, 0x10, 0x00, 0x10,
				       0x26, 0xa8, 0x10, 0x00, 0x10, 0x10, 0x34, 0x10,
				       0x00, 0x40, 0x30, 0xc8, 0x00, 0xc8, 0x00, 0x00,
				       0xce);

	ret = mipi_dsi_dcs_set_tear_on(dsi, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	if (ret < 0)
		return ret;
	ret = mipi_dsi_dcs_set_column_address(dsi, 0, 1080 - 1);
	if (ret < 0)
		return ret;
	ret = mipi_dsi_dcs_set_page_address(dsi, 0, 2400 - 1);
	if (ret < 0)
		return ret;

	mipi_dsi_dcs_write_seq(dsi, 0xe5, 0x15);
	mipi_dsi_dcs_write_seq(dsi, 0xed, 0x44, 0x4c, 0x20);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x04, 0xf2);
	mipi_dsi_dcs_write_seq(dsi, 0xf2, 0x54);
	mipi_dsi_dcs_write_seq(dsi, 0xcc, 0x5c, 0x51);

	ret = mipi_dsi_compression_mode(dsi, true);
	if (ret < 0) {
		dev_err(&dsi->dev, "failed to enable compression: %d\n", ret);
		return ret;
	}

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	print_hex_dump_debug("pps ", DUMP_PREFIX_OFFSET, 32, 1, &pps, sizeof(pps), false);
	ret = mipi_dsi_picture_parameter_set(dsi, &pps);
	if (ret < 0) {
		dev_err(&dsi->dev, "failed to send the PPS: %d\n", ret);
		return ret;
	}

	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq(dsi, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x2e, 0xf2);
	mipi_dsi_dcs_write_seq(dsi, 0xf2, 0x55);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x92, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0x04);

	/* Refresh rate */
	if (hz60)
		mipi_dsi_dcs_write_seq(dsi, 0x60, 0x00, 0x00);
	else
		mipi_dsi_dcs_write_seq(dsi, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x28, 0x68);
	if (hz60)
		mipi_dsi_dcs_write_seq(dsi, 0x68, 0x22);
	else
		mipi_dsi_dcs_write_seq(dsi, 0x68, 0x02);

	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);
	msleep(90);

	return 0;
}

static int ams646yd01_prepare(struct drm_panel *panel)
{
	struct ams646yd01 *ctx = to_ams646yd01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	ams646yd01_reset(ctx);
	ctx->gamma_set = false;

	ret = ams646yd01_on(ctx);
	if (ret < 0) {
		dev_err(dev, "failed to initialize the panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		return ret;
	}

	return 0;
}

static int ams646yd01_enable(struct drm_panel *panel)
{
	struct ams646yd01 *ctx = to_ams646yd01(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	mipi_dsi_dcs_write_seq(dsi, 0x9f, 0xa5, 0xa5);
	ret = mipi_dsi_dcs_set_display_on(dsi);
	if (ret < 0) {
		dev_err(&dsi->dev, "failed to turn the display on: %d\n", ret);
		return ret;
	}
	mipi_dsi_dcs_write_seq(dsi, 0x9f, 0x5a, 0x5a);

	ctx->enabled = true;

	return 0;
}

static int ams646yd01_disable(struct drm_panel *panel)
{
	struct ams646yd01 *ctx = to_ams646yd01(panel);
	int ret;

	ctx->enabled = false;

	ret = mipi_dsi_dcs_set_display_off(ctx->dsi);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "failed to turn the display off: %d\n", ret);
	msleep(20);

	return 0;
}

static int ams646yd01_unprepare(struct drm_panel *panel)
{
	struct ams646yd01 *ctx = to_ams646yd01(panel);
	int ret;

	ret = mipi_dsi_dcs_enter_sleep_mode(ctx->dsi);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "failed to enter sleep mode: %d\n", ret);
	msleep(120);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);

	return 0;
}

/*
 * In command mode the porches are not sent. They only set the speed of the
 * link, which is 1108 Mbit/s per lane at both refresh rates: the panel
 * derives its own clock from it.
 */
static const struct drm_display_mode ams646yd01_modes[] = {
	{
		.clock = (1080 + 104 + 84 + 88) * (2400 + 15 + 2 + 2) * 120 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 104,
		.hsync_end = 1080 + 104 + 84,
		.htotal = 1080 + 104 + 84 + 88,
		.vdisplay = 2400,
		.vsync_start = 2400 + 15,
		.vsync_end = 2400 + 15 + 2,
		.vtotal = 2400 + 15 + 2 + 2,
		.width_mm = 67,
		.height_mm = 150,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	}, {
		.clock = (1080 + 740 + 84 + 88) * (2400 + 16 + 2 + 2) * 60 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 740,
		.hsync_end = 1080 + 740 + 84,
		.htotal = 1080 + 740 + 84 + 88,
		.vdisplay = 2400,
		.vsync_start = 2400 + 16,
		.vsync_end = 2400 + 16 + 2,
		.vtotal = 2400 + 16 + 2 + 2,
		.width_mm = 67,
		.height_mm = 150,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int ams646yd01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct ams646yd01 *ctx = to_ams646yd01(panel);
	struct drm_display_mode *mode;
	int i, count = 0;

	for (i = 0; i < ARRAY_SIZE(ams646yd01_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &ams646yd01_modes[i]);
		if (!mode)
			continue;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	ctx->connector = connector;
	connector->display_info.width_mm = ams646yd01_modes[0].width_mm;
	connector->display_info.height_mm = ams646yd01_modes[0].height_mm;
	connector->display_info.bpc = 8;

	return count;
}

static const struct drm_panel_funcs ams646yd01_panel_funcs = {
	.prepare = ams646yd01_prepare,
	.enable = ams646yd01_enable,
	.disable = ams646yd01_disable,
	.unprepare = ams646yd01_unprepare,
	.get_modes = ams646yd01_get_modes,
};

static int ams646yd01_write_brightness(struct ams646yd01 *ctx, u16 level)
{
	const u8 dbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level >> 8, level & 0xff };
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* Only the level changes once the gamma mode is set up */
	if (ctx->gamma_set) {
		ret = mipi_dsi_dcs_write_buffer(dsi, dbv, sizeof(dbv));
		return ret < 0 ? ret : 0;
	}

	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x91, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0x60);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0xf1, 0x07);
	mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x28);
	ret = mipi_dsi_dcs_write_buffer(dsi, dbv, sizeof(dbv));
	if (ret < 0)
		return ret;
	mipi_dsi_dcs_write_seq(dsi, 0xb5, 0x14);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0xf0, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x76, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0x00, 0x00, 0x18);
	mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);
	ctx->gamma_set = true;

	return 0;
}

static int ams646yd01_bl_update_status(struct backlight_device *bl)
{
	struct ams646yd01 *ctx = bl_get_data(bl);

	if (!ctx->enabled)
		return 0;

	return ams646yd01_write_brightness(ctx, backlight_get_brightness(bl));
}

static const struct backlight_ops ams646yd01_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ams646yd01_bl_update_status,
};

static const struct backlight_properties ams646yd01_bl_props = {
	.type = BACKLIGHT_RAW,
	.scale = BACKLIGHT_SCALE_NON_LINEAR,
	.brightness = 300,
	.max_brightness = AMS646YD01_MAX_BRIGHTNESS,
};

static int ams646yd01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ams646yd01 *ctx;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->supplies[0].supply = "vci";
	ctx->supplies[1].supply = "vddi";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	/* Leave the picture of the bootloader alone until the first modeset */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get the reset gpio\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	/* The remaining parameters follow from these */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 40;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 1080 / 540;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	drm_panel_init(&ctx->panel, dev, &ams646yd01_panel_funcs,
		       DRM_MODE_CONNECTOR_DSI);
	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = devm_backlight_device_register(dev, "panel0-backlight",
							      dev, ctx,
							      &ams646yd01_bl_ops,
							      &ams646yd01_bl_props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register the backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to the DSI host\n");
	}

	return 0;
}

static void ams646yd01_remove(struct mipi_dsi_device *dsi)
{
	struct ams646yd01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from the DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ams646yd01_of_match[] = {
	{ .compatible = "samsung,s6e3fc3-ams646yd01" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ams646yd01_of_match);

static struct mipi_dsi_driver ams646yd01_driver = {
	.probe = ams646yd01_probe,
	.remove = ams646yd01_remove,
	.driver = {
		.name = "panel-samsung-s6e3fc3-ams646yd01",
		.of_match_table = ams646yd01_of_match,
	},
};
module_mipi_dsi_driver(ams646yd01_driver);

MODULE_DESCRIPTION("Samsung S6E3FC3 AMS646YD01 AMOLED panel driver");
MODULE_LICENSE("GPL");
