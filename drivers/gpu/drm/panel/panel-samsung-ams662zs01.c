// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS662ZS01 FHD+ DSC command mode panel (realme GT Neo 3T).
 *
 * Sequences come from the vendor dsi-panel-oplus21623-samsung-ams662zs01
 * device tree (Copyright (C) 2018-2020 Oplus). The DSI/DSC host setup
 * follows the OnePlus 8T AMB655X driver, which uses the same PPS.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kobject.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <linux/ft3658u_notify.h>
#include <linux/goodix_fp_notify.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define AMS662ZS01_DEFAULT_BRIGHTNESS	400
#define AMS662ZS01_MAX_BRIGHTNESS	2047

struct ams662zs01 {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vout_gpio;
	struct mutex lock;
	struct delayed_work bl_restore_work;
	bool prepared;
	bool bl_ready;
	bool hbm_user;
	bool hbm_fp;
	bool hbm_hw;
	u16 saved_brightness;
	int seed_mode;
	struct kobject *oplus_kobj;
};

/*
 * SEED colour modes (stock qcom,mdss-dsi-seed-{0,1,2}-command). The panel
 * keeps its reset colour (CRC off, native gamut) until a mode is chosen.
 */
#define AMS662ZS01_SEED_UNSET	(-2)
#define AMS662ZS01_SEED_OFF	(-1)
#define AMS662ZS01_SEED_CRC_LEN	21

struct ams662zs01_seed {
	u8 reg_8f;
	u8 reg_68_last;
	u8 crc[AMS662ZS01_SEED_CRC_LEN];
};

static const struct ams662zs01_seed ams662zs01_seeds[] = {
	/* 0: wide gamut */
	{ 0x05, 0x90, { 0xe5, 0x02, 0x00, 0x1e, 0xf2, 0x04, 0x0b, 0x06, 0xe5,
			0x28, 0xf3, 0xf7, 0xf8, 0x08, 0xff, 0xea, 0xf4, 0x02,
			0xff, 0xff, 0xff } },
	/* 1: sRGB */
	{ 0x25, 0x00, { 0xd3, 0x01, 0x00, 0x19, 0xfd, 0x00, 0x0b, 0x04, 0xe2,
			0x21, 0xe5, 0xe4, 0xde, 0x06, 0xec, 0xfa, 0xfd, 0x01,
			0xff, 0xff, 0xff } },
	/* 2: native gamut, identity matrix */
	{ 0x05, 0x00, { 0xff, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0xff,
			0x00, 0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00,
			0xff, 0xff, 0xff } },
};

static struct ams662zs01 *g_ams662zs01_ctx;

/* Stock enable order: VDDIO 1.8 V, VCI 3.0 V, VOUT 1.152 V */
static const struct regulator_bulk_data ams662zs01_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vci" },
	{ .supply = "vout" },
};

static inline struct ams662zs01 *to_ams662zs01(struct drm_panel *panel)
{
	return container_of_const(panel, struct ams662zs01, panel);
}

static int ams662zs01_get_current_vrefresh(struct ams662zs01 *ctx)
{
	struct drm_connector *connector = ctx->connector;
	struct drm_crtc_state *crtc_state;

	if (!connector || !connector->state || !connector->state->crtc)
		return -ENODEV;

	crtc_state = connector->state->crtc->state;
	if (!crtc_state)
		return -ENODEV;

	return drm_mode_vrefresh(&crtc_state->mode);
}

static void ams662zs01_reset(struct ams662zs01 *ctx)
{
	/* reset-gpios is active low: stock sequence high 10 ms, low 2 ms, high 5 ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
}

static int ams662zs01_on(struct ams662zs01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int vrefresh = ams662zs01_get_current_vrefresh(ctx);

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* DSC setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9e,
				     0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09,
				     0x60, 0x04, 0x38, 0x00, 0x1e, 0x02, 0x1c,
				     0x02, 0x1c, 0x02, 0x00, 0x02, 0x0e, 0x00,
				     0x20, 0x02, 0xe3, 0x00, 0x07, 0x00, 0x0c,
				     0x03, 0x50, 0x03, 0x64, 0x18, 0x00, 0x10,
				     0xf0, 0x03, 0x0c, 0x20, 0x00, 0x06, 0x0b,
				     0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46,
				     0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
				     0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09,
				     0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa,
				     0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a,
				     0xb6, 0x2a, 0xf6, 0x2b, 0x34, 0x2b, 0x74,
				     0x3b, 0x74, 0x6b, 0xf4, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);

	/* Sleep out */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 121);

	/* TE on */
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	/* CASET/PASET */
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 2400 - 1);

	/* FQ CON setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Frequency setting: 0x60 0x08 = 120 Hz, 0x60 0x00 = 60 Hz */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (vrefresh == 60)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00, 0x00);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Backlight control on, pixels at 0 nits until the first frame lands */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x00, 0x00);

	return dsi_ctx.accum_err;
}

static int ams662zs01_off(struct ams662zs01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* AOD off */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 11);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 121);

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static int ams662zs01_apply_brightness_locked(struct ams662zs01 *ctx,
					      u16 brightness)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	if (!ctx->prepared)
		return 0;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return ret < 0 ? ret : 0;
}

static int ams662zs01_apply_hbm_locked(struct ams662zs01 *ctx, bool enable)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	if (!ctx->prepared || ctx->hbm_hw == enable)
		return 0;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (enable) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x07, 0xff);
		mipi_dsi_msleep(&dsi_ctx, 10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x02, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0x90);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x1c);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0xe0);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x0f, 0xff);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x20);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x07, 0xff);
		mipi_dsi_msleep(&dsi_ctx, 10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x02, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0x90);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x18);
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	ctx->hbm_hw = enable;
	if (!enable)
		return ams662zs01_apply_brightness_locked(ctx,
							  ctx->saved_brightness);

	return 0;
}

static int ams662zs01_apply_seed_locked(struct ams662zs01 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	const struct ams662zs01_seed *seed;
	u8 reg_68[] = { 0x68, 0xe2, 0x1a, 0x1a, 0x1a, 0x82, 0x04, 0xf0, 0x80,
			0x00, 0x00, 0x00, 0x00, 0xff, 0x00 };
	u8 crc[1 + AMS662ZS01_SEED_CRC_LEN];

	if (!ctx->prepared || ctx->seed_mode == AMS662ZS01_SEED_UNSET)
		return 0;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (ctx->seed_mode == AMS662ZS01_SEED_OFF) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0x01);
		goto out;
	}

	seed = &ams662zs01_seeds[ctx->seed_mode];
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03, 0x8f);
	if (seed->reg_8f == 0x25)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x25);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xce);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0x18, 0x68);
	reg_68[ARRAY_SIZE(reg_68) - 1] = seed->reg_68_last;
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, reg_68, sizeof(reg_68));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xc6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* SEED CRC */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x2c, 0x21, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0x62);
	crc[0] = 0x62;
	memcpy(&crc[1], seed->crc, AMS662ZS01_SEED_CRC_LEN);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, crc, sizeof(crc));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x2c, 0x01, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 24);
out:
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static void ams662zs01_bl_restore_work(struct work_struct *work)
{
	struct ams662zs01 *ctx = container_of(to_delayed_work(work),
					      struct ams662zs01,
					      bl_restore_work);

	mutex_lock(&ctx->lock);
	if (ctx->prepared) {
		ctx->bl_ready = true;
		ams662zs01_apply_seed_locked(ctx);
		if (ctx->hbm_user || ctx->hbm_fp)
			ams662zs01_apply_hbm_locked(ctx, true);
		else if (ctx->saved_brightness > 0)
			ams662zs01_apply_brightness_locked(ctx,
							   ctx->saved_brightness);
	}
	mutex_unlock(&ctx->lock);
}

static int ams662zs01_prepare(struct drm_panel *panel)
{
	struct ams662zs01 *ctx = to_ams662zs01(panel);
	struct device *dev = &ctx->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ams662zs01_supplies),
				    ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	gpiod_set_value_cansleep(ctx->vout_gpio, 1);

	ams662zs01_reset(ctx);

	ret = ams662zs01_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		goto err_power_off;
	}

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);

	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret < 0) {
		dev_err(dev, "Failed to transmit PPS: %d\n", ret);
		goto err_power_off;
	}

	mutex_lock(&ctx->lock);
	ctx->prepared = true;
	ctx->bl_ready = false;
	ctx->hbm_hw = false;
	mutex_unlock(&ctx->lock);

	return 0;

err_power_off:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->vout_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(ams662zs01_supplies), ctx->supplies);
	return ret;
}

static int ams662zs01_enable(struct drm_panel *panel)
{
	struct ams662zs01 *ctx = to_ams662zs01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	/*
	 * Let DPU push the first clean frame into GRAM before raising the
	 * brightness from 0, so the reset contents of GRAM are never shown.
	 */
	schedule_delayed_work(&ctx->bl_restore_work, msecs_to_jiffies(25));
	gf_notify_screen_state(true);
	ft3658u_notify_screen_state(true);

	return 0;
}

static int ams662zs01_unprepare(struct drm_panel *panel)
{
	struct ams662zs01 *ctx = to_ams662zs01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	cancel_delayed_work_sync(&ctx->bl_restore_work);

	mutex_lock(&ctx->lock);
	ctx->prepared = false;
	ctx->bl_ready = false;
	ctx->hbm_fp = false;
	ctx->hbm_hw = false;
	mutex_unlock(&ctx->lock);

	gf_notify_screen_state(false);
	ft3658u_notify_screen_state(false);

	ret = ams662zs01_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->vout_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(ams662zs01_supplies), ctx->supplies);

	return 0;
}

/* Stock timing@0 (120 Hz) and timing@1 (60 Hz) */
static const struct drm_display_mode ams662zs01_120_mode = {
	.clock = (1080 + 50 + 10 + 40) * (2400 + 21 + 2 + 9) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 50,
	.hsync_end = 1080 + 50 + 10,
	.htotal = 1080 + 50 + 10 + 40,
	.vdisplay = 2400,
	.vsync_start = 2400 + 21,
	.vsync_end = 2400 + 21 + 2,
	.vtotal = 2400 + 21 + 2 + 9,
	.width_mm = 70,
	.height_mm = 153,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct drm_display_mode ams662zs01_60_mode = {
	.clock = (1080 + 540 + 10 + 40) * (2400 + 21 + 2 + 9) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 540,
	.hsync_end = 1080 + 540 + 10,
	.htotal = 1080 + 540 + 10 + 40,
	.vdisplay = 2400,
	.vsync_start = 2400 + 21,
	.vsync_end = 2400 + 21 + 2,
	.vtotal = 2400 + 21 + 2 + 9,
	.width_mm = 70,
	.height_mm = 153,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int ams662zs01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct ams662zs01 *ctx = to_ams662zs01(panel);
	int count = 0;

	/* ams662zs01_on() picks the panel's 60/120 Hz setting from this */
	ctx->connector = connector;

	count += drm_connector_helper_get_modes_fixed(connector,
						      &ams662zs01_120_mode);
	count += drm_connector_helper_get_modes_fixed(connector,
						      &ams662zs01_60_mode);

	return count;
}

static const struct drm_panel_funcs ams662zs01_panel_funcs = {
	.prepare = ams662zs01_prepare,
	.enable = ams662zs01_enable,
	.unprepare = ams662zs01_unprepare,
	.get_modes = ams662zs01_get_modes,
};

static int ams662zs01_set_hbm_source(struct ams662zs01 *ctx, bool is_fp,
				     bool enable)
{
	int ret;

	mutex_lock(&ctx->lock);
	if (is_fp)
		ctx->hbm_fp = enable;
	else
		ctx->hbm_user = enable;
	ret = 0;
	if (ctx->bl_ready)
		ret = ams662zs01_apply_hbm_locked(ctx,
						  ctx->hbm_user || ctx->hbm_fp);
	mutex_unlock(&ctx->lock);

	return ret;
}

/*
 * /sys/kernel/oplus_display/{hbm,notify_fppress}: same interface as the
 * 8T panel, used by the fingerprint HAL for UDFPS illumination.
 */
static ssize_t hbm_show(struct kobject *kobj, struct kobj_attribute *attr,
			char *buf)
{
	struct ams662zs01 *ctx = g_ams662zs01_ctx;

	return sysfs_emit(buf, "%d\n", ctx && ctx->hbm_user ? 1 : 0);
}

static ssize_t hbm_store(struct kobject *kobj, struct kobj_attribute *attr,
			 const char *buf, size_t count)
{
	struct ams662zs01 *ctx = g_ams662zs01_ctx;
	unsigned int val;
	int ret;

	if (!ctx)
		return -ENODEV;
	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	ret = ams662zs01_set_hbm_source(ctx, false, val != 0);
	return ret ? ret : count;
}

static ssize_t notify_fppress_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	struct ams662zs01 *ctx = g_ams662zs01_ctx;

	return sysfs_emit(buf, "%d\n", ctx && ctx->hbm_fp ? 1 : 0);
}

static ssize_t notify_fppress_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	struct ams662zs01 *ctx = g_ams662zs01_ctx;
	unsigned int val;
	int ret;

	if (!ctx)
		return -ENODEV;
	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (val) {
		ret = ams662zs01_set_hbm_source(ctx, true, true);
		if (ret)
			return ret;
		gf_notify_ui_ready(true);
	} else {
		gf_notify_ui_ready(false);
		ret = ams662zs01_set_hbm_source(ctx, true, false);
		if (ret)
			return ret;
	}
	return count;
}

/*
 * /sys/kernel/oplus_display/seed: panel colour mode, 0 (wide gamut),
 * 1 (sRGB), 2 (native) or -1 (colour correction off). Reapplied on every
 * panel power on. Reads -2 until a mode has been set.
 */
static ssize_t seed_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	struct ams662zs01 *ctx = g_ams662zs01_ctx;

	return sysfs_emit(buf, "%d\n",
			  ctx ? ctx->seed_mode : AMS662ZS01_SEED_UNSET);
}

static ssize_t seed_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	struct ams662zs01 *ctx = g_ams662zs01_ctx;
	int val, ret;

	if (!ctx)
		return -ENODEV;
	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;
	if (val < AMS662ZS01_SEED_OFF ||
	    val >= (int)ARRAY_SIZE(ams662zs01_seeds))
		return -EINVAL;

	mutex_lock(&ctx->lock);
	ctx->seed_mode = val;
	ret = 0;
	if (ctx->bl_ready)
		ret = ams662zs01_apply_seed_locked(ctx);
	mutex_unlock(&ctx->lock);

	return ret ? ret : count;
}

static struct kobj_attribute ams662zs01_hbm_attr = __ATTR_RW(hbm);
static struct kobj_attribute ams662zs01_seed_attr = __ATTR_RW(seed);
static struct kobj_attribute ams662zs01_fppress_attr =
	__ATTR_RW(notify_fppress);

static struct attribute *ams662zs01_oplus_attrs[] = {
	&ams662zs01_hbm_attr.attr,
	&ams662zs01_fppress_attr.attr,
	&ams662zs01_seed_attr.attr,
	NULL,
};

static const struct attribute_group ams662zs01_oplus_attr_group = {
	.attrs = ams662zs01_oplus_attrs,
};

static int ams662zs01_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct ams662zs01 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret = 0;

	mutex_lock(&ctx->lock);
	ctx->saved_brightness = brightness;
	if (ctx->bl_ready && !ctx->hbm_hw)
		ret = ams662zs01_apply_brightness_locked(ctx, brightness);
	mutex_unlock(&ctx->lock);

	return ret;
}

static int ams662zs01_bl_get_brightness(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct ams662zs01 *ctx = mipi_dsi_get_drvdata(dsi);
	int brightness;

	mutex_lock(&ctx->lock);
	brightness = ctx->saved_brightness;
	mutex_unlock(&ctx->lock);

	return brightness;
}

static const struct backlight_ops ams662zs01_bl_ops = {
	.update_status = ams662zs01_bl_update_status,
	.get_brightness = ams662zs01_bl_get_brightness,
};

static struct backlight_device *
ams662zs01_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_LINEAR,
		.brightness = AMS662ZS01_DEFAULT_BRIGHTNESS,
		.max_brightness = AMS662ZS01_MAX_BRIGHTNESS,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &ams662zs01_bl_ops, &props);
}

static int ams662zs01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ams662zs01 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ams662zs01, panel,
				   &ams662zs01_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(ams662zs01_supplies),
					    ams662zs01_supplies,
					    &ctx->supplies);
	if (ret < 0)
		return ret;

	/* The bootloader leaves the panel on: keep it out of reset */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->vout_gpio = devm_gpiod_get_optional(dev, "vout", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vout_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vout_gpio),
				     "Failed to get vout-gpios\n");

	ctx->dsi = dsi;
	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&ctx->bl_restore_work, ams662zs01_bl_restore_work);
	ctx->saved_brightness = AMS662ZS01_DEFAULT_BRIGHTNESS;
	ctx->seed_mode = AMS662ZS01_SEED_UNSET;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* Command mode: no MIPI_DSI_MODE_VIDEO, frames are paced by TE */
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = ams662zs01_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	/* This panel only supports DSC */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	/* TODO: stock sends 2 slices per packet */
	ctx->dsc.slice_height = 30;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 1080 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	g_ams662zs01_ctx = ctx;
	ctx->oplus_kobj = kobject_create_and_add("oplus_display", kernel_kobj);
	if (ctx->oplus_kobj &&
	    sysfs_create_group(ctx->oplus_kobj, &ams662zs01_oplus_attr_group))
		dev_warn(dev, "Failed to create oplus_display sysfs group\n");

	return 0;
}

static void ams662zs01_remove(struct mipi_dsi_device *dsi)
{
	struct ams662zs01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	if (ctx->oplus_kobj) {
		sysfs_remove_group(ctx->oplus_kobj,
				   &ams662zs01_oplus_attr_group);
		kobject_put(ctx->oplus_kobj);
		ctx->oplus_kobj = NULL;
	}
	if (g_ams662zs01_ctx == ctx)
		g_ams662zs01_ctx = NULL;

	cancel_delayed_work_sync(&ctx->bl_restore_work);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ams662zs01_of_match[] = {
	{ .compatible = "samsung,ams662zs01" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ams662zs01_of_match);

static struct mipi_dsi_driver ams662zs01_driver = {
	.probe = ams662zs01_probe,
	.remove = ams662zs01_remove,
	.driver = {
		.name = "panel-samsung-ams662zs01",
		.of_match_table = ams662zs01_of_match,
	},
};
module_mipi_dsi_driver(ams662zs01_driver);

MODULE_DESCRIPTION("DRM driver for Samsung AMS662ZS01 FHD+ DSC cmd mode panel");
MODULE_LICENSE("GPL");
