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
#include <linux/kstrtox.h>
#include <linux/lcd.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/* Level 0 to 255 of Android to what the panel wants, 2 to 420 nits */
static const u16 ams646yd01_dbv[] = {
	2, 3, 4, 5, 7, 8, 10, 12, 13, 15, 17, 19,
	21, 24, 26, 28, 30, 32, 35, 37, 40, 42, 45, 47,
	50, 52, 55, 58, 60, 63, 66, 69, 71, 74, 77, 80,
	83, 86, 89, 92, 95, 98, 101, 104, 107, 110, 113, 116,
	119, 123, 126, 129, 132, 136, 139, 142, 146, 149, 152, 156,
	159, 162, 166, 169, 173, 176, 180, 183, 187, 190, 194, 197,
	201, 205, 208, 212, 215, 219, 223, 227, 230, 234, 238, 241,
	245, 249, 253, 257, 260, 264, 268, 272, 276, 280, 283, 287,
	291, 295, 299, 303, 307, 311, 315, 319, 323, 327, 331, 335,
	339, 343, 347, 351, 355, 360, 364, 368, 372, 376, 380, 384,
	389, 393, 397, 401, 405, 410, 414, 418, 422, 427, 431, 435,
	440, 444, 448, 453, 457, 461, 465, 470, 474, 478, 483, 487,
	491, 496, 500, 504, 509, 513, 518, 522, 526, 531, 535, 540,
	544, 549, 553, 558, 562, 567, 571, 576, 580, 585, 589, 594,
	598, 603, 608, 612, 617, 621, 626, 631, 635, 640, 644, 649,
	654, 658, 663, 668, 672, 677, 682, 686, 691, 696, 701, 705,
	710, 715, 720, 724, 729, 734, 739, 744, 748, 753, 758, 763,
	768, 772, 777, 782, 787, 792, 797, 802, 807, 811, 816, 821,
	826, 831, 836, 841, 846, 851, 856, 861, 866, 871, 876, 881,
	886, 891, 896, 901, 906, 911, 916, 921, 926, 931, 936, 941,
	946, 951, 956, 961, 967, 972, 977, 982, 987, 992, 997, 1002,
	1008, 1013, 1018, 1023,
};
#define AMS646YD01_MAX_BRIGHTNESS	(ARRAY_SIZE(ams646yd01_dbv) - 1)

/*
 * High brightness mode, 425 to 800 nits. Samsung's user space counts these
 * levels from 256 on.
 */
#define AMS646YD01_HBM_FIRST		256
static const u16 ams646yd01_hbm_dbv[] = {
	0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22,
	24, 26, 28, 30, 32, 34, 36, 37, 38, 39, 40, 41,
	42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53,
	54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65,
	66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77,
	78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89,
	90, 91, 92, 93, 95, 97, 99, 101, 103, 105, 107, 109,
	111, 113, 115, 117, 119, 121, 123, 125, 127, 129, 131, 133,
	135, 137, 139, 141, 143, 145, 147, 149, 151, 154, 157, 160,
	163, 166, 168, 171, 174, 177, 180, 183, 186, 189, 192, 195,
	198, 201, 204, 207, 210, 213, 216, 219, 222, 225, 228, 231,
	234, 237, 240, 243, 246, 249, 252, 255, 258, 261, 264, 267,
	270, 273, 276, 279, 282, 285, 288, 291, 294, 297, 300, 303,
	306, 309, 312, 315, 318, 321, 324, 327, 330, 333, 336, 339,
	342, 345, 348, 351, 354, 357, 360, 363, 366, 369, 372, 375,
	378, 381, 384, 387, 390, 393, 396, 399, 402, 405, 408, 411,
	414, 417, 420, 423, 426, 429, 432, 435, 438, 441, 444, 447,
	450, 453, 456, 459, 462, 465, 468, 471, 474, 477, 480, 483,
	486, 489, 492, 495, 498, 501, 504, 507, 510, 513, 516, 519,
	522, 525, 528,
};

struct ams646yd01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset_gpio;
	struct lcd_device *lcd;
	/* serializes the command lists of the brightness and the finger mask */
	struct mutex lock;
	unsigned int mask_level;
	bool enabled;
	bool gamma_set;
	bool mask_on;
	bool low_power;
	/* the level of the always-on display follows when the light is steady */
	struct delayed_work level_work;
	u8 level;
	/* the always-on display stays lit while the system sleeps */
	struct notifier_block pm_nb;
	bool suspending;
	bool kept_on;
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

	/* still lit from before the system went to sleep */
	if (ctx->kept_on)
		return 0;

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

	mutex_lock(&ctx->lock);
	if (ctx->kept_on) {
		ctx->kept_on = false;
		ctx->enabled = true;
		mutex_unlock(&ctx->lock);
		return 0;
	}
	mutex_unlock(&ctx->lock);

	mipi_dsi_dcs_write_seq(dsi, 0x9f, 0xa5, 0xa5);
	ret = mipi_dsi_dcs_set_display_on(dsi);
	if (ret < 0) {
		dev_err(&dsi->dev, "failed to turn the display on: %d\n", ret);
		return ret;
	}
	mipi_dsi_dcs_write_seq(dsi, 0x9f, 0x5a, 0x5a);

	mutex_lock(&ctx->lock);
	ctx->enabled = true;
	mutex_unlock(&ctx->lock);

	return 0;
}

static int ams646yd01_disable(struct drm_panel *panel)
{
	struct ams646yd01 *ctx = to_ams646yd01(panel);
	int ret;

	mutex_lock(&ctx->lock);
	ctx->kept_on = ctx->suspending && ctx->enabled && ctx->low_power && !ctx->mask_on;
	ctx->enabled = false;
	if (ctx->kept_on) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ctx->low_power = false;
	ctx->mask_on = false;
	mutex_unlock(&ctx->lock);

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

	/* the panel shows its own memory, it does not need the link */
	if (ctx->kept_on)
		return 0;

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

static int ams646yd01_write_brightness(struct ams646yd01 *ctx, unsigned int step, bool leave_mask)
{
	const u16 level = ams646yd01_dbv[min_t(unsigned int, step, AMS646YD01_MAX_BRIGHTNESS)];
	const u8 dbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level >> 8, level & 0xff };
	/* No smooth dimming while the finger mask goes away */
	const u8 dimming[] = { 0x63, leave_mask ? 0x20 : 0x60 };
	const u8 control[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY, leave_mask ? 0x20 : 0x28 };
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
	ret = mipi_dsi_dcs_write_buffer(dsi, dimming, sizeof(dimming));
	if (ret < 0)
		return ret;
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0xf1, 0x07);
	ret = mipi_dsi_dcs_write_buffer(dsi, control, sizeof(control));
	if (ret < 0)
		return ret;
	ret = mipi_dsi_dcs_write_buffer(dsi, dbv, sizeof(dbv));
	if (ret < 0)
		return ret;
	mipi_dsi_dcs_write_seq(dsi, 0xb5, 0x14);
	if (leave_mask)
		usleep_range(9000, 9500);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0xf0, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x76, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0x00, 0x00, 0x18);
	mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);
	/* The next level brings the smooth dimming back */
	ctx->gamma_set = !leave_mask;

	return 0;
}

static int ams646yd01_write_hbm(struct ams646yd01 *ctx, unsigned int index)
{
	const u16 level = ams646yd01_hbm_dbv[index];
	const u8 dbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level >> 8, level & 0xff };
	/* part of the frame in which the pixels are off */
	const u16 off = index < 75 ? 400 - 5 * index : 24;
	const u8 aor[] = { 0x63, 0x01, off >> 8, off & 0xff };
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ctx->gamma_set = false;

	/* One frame without smooth dimming comes first */
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x91, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0x20);
	mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	if (ams646yd01_is_60hz(ctx))
		usleep_range(17000, 17500);
	else
		usleep_range(9000, 9500);
	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x0f);

	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x91, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0x20);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0xf1, 0x00);
	mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0xe0);
	ret = mipi_dsi_dcs_write_buffer(dsi, dbv, sizeof(dbv));
	if (ret < 0)
		return ret;
	mipi_dsi_dcs_write_seq(dsi, 0xb5, 0x14);
	usleep_range(9000, 9500);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_seq(dsi, 0x63, 0xf0, 0x07);
	mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x76, 0x63);
	ret = mipi_dsi_dcs_write_buffer(dsi, aor, sizeof(aor));
	if (ret < 0)
		return ret;
	mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);

	return 0;
}

/*
 * Always-on display: the panel refreshes itself slowly and has four levels of
 * its own, 2, 10, 30 and 60 nit.
 */
static u8 ams646yd01_low_power_level(struct ams646yd01 *ctx)
{
	int level = backlight_get_brightness(ctx->panel.backlight);

	if (level < 11)
		return 0x27;
	if (level < 31)
		return 0x26;
	if (level < 54)
		return 0x25;

	return 0x24;
}

static int ams646yd01_write_low_power(struct ams646yd01 *ctx, bool on)
{
	const u8 level = ams646yd01_low_power_level(ctx);
	const u8 control[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY, level };
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0x5a, 0x5a);
	if (on) {
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x04, 0xf4);
		mipi_dsi_dcs_write_seq(dsi, 0xf4, 0x28);
		mipi_dsi_dcs_write_seq(dsi, 0x91, 0x01, 0x01);
		ret = mipi_dsi_dcs_write_buffer(dsi, control, sizeof(control));
		if (ret < 0)
			return ret;
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x01, 0x88, 0xcb);
		mipi_dsi_dcs_write_seq(dsi, 0xcb, 0x40, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x40);
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x01, 0xc0, 0xcb);
		mipi_dsi_dcs_write_seq(dsi, 0xcb, 0x38, 0x00, 0x00, 0x00, 0x18, 0x03, 0x38);
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x10, 0xf2);
		mipi_dsi_dcs_write_seq(dsi, 0xf2, 0x24, 0xa4);
	} else {
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x07, 0xb5);
		mipi_dsi_dcs_write_seq(dsi, 0xb5, 0x00, 0x00, 0x00);
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x01, 0x88, 0xcb);
		mipi_dsi_dcs_write_seq(dsi, 0xcb, 0x45, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x45);
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x01, 0xc0, 0xcb);
		mipi_dsi_dcs_write_seq(dsi, 0xcb, 0x3d, 0x00, 0x00, 0x00, 0x18, 0x03, 0x3d);
		mipi_dsi_dcs_write_seq(dsi, 0xb0, 0x00, 0x10, 0xf2);
		mipi_dsi_dcs_write_seq(dsi, 0xf2, 0x26, 0xf0);
		mipi_dsi_dcs_write_seq(dsi, 0x91, 0x02, 0x01);
		mipi_dsi_dcs_write_seq(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	}
	mipi_dsi_dcs_write_seq(dsi, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq(dsi, 0xf0, 0xa5, 0xa5);
	ctx->gamma_set = false;
	ctx->level = level;

	return 0;
}

static void ams646yd01_level_work(struct work_struct *work)
{
	struct ams646yd01 *ctx = container_of(to_delayed_work(work),
					      struct ams646yd01, level_work);

	mutex_lock(&ctx->lock);
	if (ctx->enabled && ctx->low_power && !ctx->mask_on && !ctx->suspending) {
		const u8 control[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY,
				       ams646yd01_low_power_level(ctx) };

		if (control[1] != ctx->level &&
		    mipi_dsi_dcs_write_buffer(ctx->dsi, control, sizeof(control)) >= 0)
			ctx->level = control[1];
	}
	mutex_unlock(&ctx->lock);
}

static int ams646yd01_set_low_power(struct ams646yd01 *ctx, bool on)
{
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (!ctx->enabled) {
		ret = on ? -ENODEV : 0;
	} else if (ctx->mask_on) {
		/* the panel follows when the finger mask goes away */
		ctx->low_power = on;
	} else if (on != ctx->low_power) {
		ret = ams646yd01_write_low_power(ctx, on);
		if (!ret) {
			ctx->low_power = on;
			if (!on)
				ret = ams646yd01_write_brightness(ctx,
								  backlight_get_brightness(ctx->panel.backlight),
								  true);
		}
	}
	mutex_unlock(&ctx->lock);

	return ret;
}

static int ams646yd01_bl_update_status(struct backlight_device *bl)
{
	struct ams646yd01 *ctx = bl_get_data(bl);
	int ret = 0;

	mutex_lock(&ctx->lock);
	/* the DRM core turns the backlight off before a panel that stays lit */
	if (ctx->suspending && ctx->low_power)
		goto unlock;
	/* the level of the moment is written when the finger mask goes away */
	if (ctx->enabled && !ctx->mask_on && ctx->low_power) {
		/*
		 * Android fades in small steps, but there are only four levels
		 * here. Skip the ones in between, they look like a flicker.
		 */
		mod_delayed_work(system_freezable_wq, &ctx->level_work,
				 msecs_to_jiffies(2000));
	} else if (ctx->enabled && !ctx->mask_on) {
		ret = ams646yd01_write_brightness(ctx, backlight_get_brightness(bl), false);
	}
unlock:
	mutex_unlock(&ctx->lock);

	return ret;
}

/*
 * The optical fingerprint sensor needs the panel at a high brightness as long
 * as the finger is on it. User space draws the light spot and darkens the
 * rest.
 */
static int ams646yd01_set_mask(struct ams646yd01 *ctx, bool on)
{
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (!ctx->enabled) {
		ret = -ENODEV;
	} else if (on != ctx->mask_on) {
		/* the sensor needs the full refresh rate too */
		if (on && ctx->low_power)
			ret = ams646yd01_write_low_power(ctx, false);
		if (on)
			ret = ams646yd01_write_hbm(ctx, ctx->mask_level - AMS646YD01_HBM_FIRST);
		else if (ctx->low_power)
			ret = ams646yd01_write_low_power(ctx, true);
		else
			ret = ams646yd01_write_brightness(ctx,
							  backlight_get_brightness(ctx->panel.backlight),
							  true);
		/* it shows from the next frame on */
		if (ams646yd01_is_60hz(ctx))
			usleep_range(17000, 17500);
		else
			usleep_range(9000, 9500);
		ctx->mask_on = on;
	}
	mutex_unlock(&ctx->lock);

	sysfs_notify(&ctx->lcd->dev.kobj, NULL, "actual_mask_brightness");

	return ret;
}

static ssize_t mask_brightness_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));

	return sysfs_emit(buf, "%u\n", ctx->mask_level);
}

static ssize_t mask_brightness_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->mask_level = clamp_t(unsigned int, level, AMS646YD01_HBM_FIRST,
				  AMS646YD01_HBM_FIRST + ARRAY_SIZE(ams646yd01_hbm_dbv) - 1);
	mutex_unlock(&ctx->lock);

	return count;
}
static DEVICE_ATTR_RW(mask_brightness);

static ssize_t actual_mask_brightness_show(struct device *dev, struct device_attribute *attr,
					   char *buf)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->mask_on) ? ctx->mask_level : 0);
}
static DEVICE_ATTR_RO(actual_mask_brightness);

static ssize_t finger_mask_force_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->mask_on));
}

static ssize_t finger_mask_force_store(struct device *dev, struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	ret = ams646yd01_set_mask(ctx, on);

	return ret ?: count;
}
static DEVICE_ATTR_RW(finger_mask_force);

static ssize_t low_power_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->low_power));
}

static ssize_t low_power_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ams646yd01 *ctx = lcd_get_data(to_lcd_device(dev));
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	ret = ams646yd01_set_low_power(ctx, on);

	return ret ?: count;
}
static DEVICE_ATTR_RW(low_power);

static struct attribute *ams646yd01_lcd_attrs[] = {
	&dev_attr_low_power.attr,
	&dev_attr_mask_brightness.attr,
	&dev_attr_actual_mask_brightness.attr,
	&dev_attr_finger_mask_force.attr,
	NULL
};
ATTRIBUTE_GROUPS(ams646yd01_lcd);

/* only for the name /sys/class/lcd/panel that Samsung's user space knows */
static struct lcd_ops ams646yd01_lcd_ops = {
};

static const struct backlight_ops ams646yd01_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ams646yd01_bl_update_status,
};

static const struct backlight_properties ams646yd01_bl_props = {
	.type = BACKLIGHT_RAW,
	.scale = BACKLIGHT_SCALE_LINEAR,
	.brightness = 95,
	.max_brightness = AMS646YD01_MAX_BRIGHTNESS,
};

/*
 * DRM turns the whole display off when the system goes to sleep. In the low
 * power mode the panel refreshes itself, so it can go on showing the always-on
 * display. These calls come before and after those of DRM.
 */
static int ams646yd01_pm_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct ams646yd01 *ctx = container_of(nb, struct ams646yd01, pm_nb);
	bool off = false;

	mutex_lock(&ctx->lock);
	if (event == PM_SUSPEND_PREPARE) {
		ctx->suspending = true;
	} else if (event == PM_POST_SUSPEND) {
		ctx->suspending = false;
		/* DRM did not turn the display on again */
		off = ctx->kept_on;
		ctx->kept_on = false;
		if (off)
			ctx->low_power = false;
		/* a new level may have been waiting while the system slept */
		if (ctx->low_power)
			mod_delayed_work(system_freezable_wq, &ctx->level_work, 0);
	}
	mutex_unlock(&ctx->lock);

	if (off) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	}

	return NOTIFY_DONE;
}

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
	mutex_init(&ctx->lock);
	INIT_DELAYED_WORK(&ctx->level_work, ams646yd01_level_work);
	ctx->mask_level = AMS646YD01_HBM_FIRST + ARRAY_SIZE(ams646yd01_hbm_dbv) - 1;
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

	ctx->lcd = devm_lcd_device_register(dev, "panel", dev, ctx, &ams646yd01_lcd_ops);
	if (IS_ERR(ctx->lcd))
		return dev_err_probe(dev, PTR_ERR(ctx->lcd), "failed to register the lcd device\n");
	ret = device_add_groups(&ctx->lcd->dev, ams646yd01_lcd_groups);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to add the finger mask files\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to the DSI host\n");
	}

	ctx->pm_nb.notifier_call = ams646yd01_pm_notify;
	ret = register_pm_notifier(&ctx->pm_nb);
	if (ret)
		dev_warn(dev, "the always-on display will go off during sleep: %d\n", ret);

	return 0;
}

static void ams646yd01_remove(struct mipi_dsi_device *dsi)
{
	struct ams646yd01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	unregister_pm_notifier(&ctx->pm_nb);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from the DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
	cancel_delayed_work_sync(&ctx->level_work);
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
