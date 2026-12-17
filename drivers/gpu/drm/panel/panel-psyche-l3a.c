// SPDX-License-Identifier: GPL-2.0-only
// Generated with linux-mdss-dsi-panel-driver-generator from vendor device tree:
//   Copyright (c) 2013, The Linux Foundation. All rights reserved.

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kstrtox.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <video/mipi_display.h>

#include "../msm/msm_drv.h"
#include "psyche_l3a_lhbm_alpha.h"

static bool vendor_dcs_packets = true;
module_param_named(vendor_dcs_packets, vendor_dcs_packets, bool, 0400);
MODULE_PARM_DESC(vendor_dcs_packets, "Preserve the vendor packet types for L3A initialization");

static bool read_power_mode;
module_param_named(read_power_mode, read_power_mode, bool, 0400);
MODULE_PARM_DESC(read_power_mode, "Read back the L3A panel power mode after initialization");

static bool vendor_compression_enable = true;
module_param_named(vendor_compression_enable, vendor_compression_enable, bool, 0400);
MODULE_PARM_DESC(vendor_compression_enable,
		 "Use the L3A DCS compression enable without a second MIPI command");

static bool vendor_health_read;
module_param_named(vendor_health_read, vendor_health_read, bool, 0400);
MODULE_PARM_DESC(vendor_health_read, "Run the L3A vendor health read after the initial scanout");

static bool cont_splash = true;
module_param_named(cont_splash, cont_splash, bool, 0444);
MODULE_PARM_DESC(cont_splash, "Adopt live bootloader L3A panel state on first boot");

struct l3a_mp_42_02_0a_dsc {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	struct delayed_work health_work;
	/* LiveDisplay & FOD LHBM compat state (cached, DCS only on change while prepared) */
	struct platform_device *compat_pdev;
	struct device *disp_param_dev;
	struct mutex lock;
	u32 current_fps;
	u32 last_disp_param;
	unsigned int lhbm_mode;
	bool fod_ui;
	bool prepared;
	bool hbm_enabled;
	bool dc_enabled;
	bool cont_splash_done;
};

static struct l3a_mp_42_02_0a_dsc *g_psyche_panel_ctx;

#if IS_ENABLED(CONFIG_DRM_MSM)
extern void psyche_register_seamless_fps_ops(bool (*is_prepared)(void),
					     int (*set_fps)(u32 fps));
#else
static inline void psyche_register_seamless_fps_ops(bool (*is_prepared)(void),
						    int (*set_fps)(u32 fps))
{
}
#endif

static const struct regulator_bulk_data l3a_mp_42_02_0a_dsc_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "dvdd" },
	{ .supply = "vci" },
};

static inline
struct l3a_mp_42_02_0a_dsc *to_l3a_mp_42_02_0a_dsc(struct drm_panel *panel)
{
	return container_of_const(panel, struct l3a_mp_42_02_0a_dsc, panel);
}

static void l3a_mp_42_02_0a_dsc_reset(struct l3a_mp_42_02_0a_dsc *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

/* These two-byte writes use long packets in the vendor command table. */
static void psyche_dcs_vendor_write2(struct mipi_dsi_multi_context *ctx,
				    u8 cmd, u8 value)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	const u8 payload[] = { cmd, value };
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.flags = (dsi->mode_flags & MIPI_DSI_MODE_LPM) ? MIPI_DSI_MSG_USE_LPM : 0,
		.tx_buf = payload,
		.tx_len = sizeof(payload),
	};
	ssize_t ret;

	if (ctx->accum_err)
		return;

	if (!vendor_dcs_packets) {
		mipi_dsi_dcs_write_buffer_multi(ctx, payload, sizeof(payload));
		return;
	}

	if (dsi->mode_flags & MIPI_DSI_MODE_LPM)
		msg.flags |= MIPI_DSI_MSG_USE_LPM;

	ret = dsi->host->ops->transfer(dsi->host, &msg);
	if (ret < 0) {
		dev_err(&dsi->dev, "vendor DCS command %#x failed: %zd\n", cmd, ret);
		ctx->accum_err = ret;
	}
}

static int psyche_l3a_apply_hbm_locked(struct l3a_mp_42_02_0a_dsc *ctx, bool enable)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->prepared)
		return 0;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x28);
	if (enable) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51,
					     0x0f, 0xff, 0x00, 0x00);
	} else {
		u16 bl = ctx->panel.backlight ?
			 clamp_t(u16, ctx->panel.backlight->props.brightness, 0, 0x07ff) :
			 0x07ff;
		const u8 payload[] = {
			0x51, (bl >> 8) & 0xff, bl & 0xff, 0x00, 0x00,
		};

		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, payload, sizeof(payload));
	}

	return dsi_ctx.accum_err;
}

static int psyche_l3a_apply_dc_locked(struct l3a_mp_42_02_0a_dsc *ctx, bool enable)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->prepared)
		return 0;

	if (enable) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
					     0x55, 0xaa, 0x52, 0x08, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x98);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x0f);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2,
					     0x00, 0x00, 0x01, 0x47);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3,
					     0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					     0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					     0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					     0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					     0x01, 0x47, 0x03, 0x33, 0x03, 0x33,
					     0x07, 0xff, 0x07, 0xff, 0x0f, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0xac);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2,
					     0x00, 0x00, 0x02, 0xfd, 0x04, 0x47,
					     0x05, 0x40, 0x06, 0x03, 0x06, 0xad,
					     0x07, 0x4a, 0x07, 0xd3, 0x08, 0x57,
					     0x08, 0xcd, 0x09, 0x41, 0x09, 0xa9,
					     0x0a, 0x11, 0x0a, 0x71, 0x0a, 0xd0,
					     0x0b, 0x27, 0x0b, 0x7f, 0x0b, 0xd1,
					     0x0c, 0x20, 0x0c, 0x70, 0x0c, 0xba,
					     0x0d, 0x06, 0x0d, 0x4c, 0x0d, 0x94,
					     0x0d, 0xd7, 0x0e, 0x1c, 0x0e, 0x5c,
					     0x0e, 0x9d, 0x0e, 0xdb, 0x0f, 0x1a,
					     0x0f, 0x55, 0x0f, 0x92, 0x0f, 0xcb,
					     0x0f, 0xe2, 0x0f, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x52);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3,
					     0x00, 0x08, 0x00, 0x12, 0x00, 0x1c,
					     0x00, 0x26, 0x00, 0x30, 0x00, 0x3a,
					     0x00, 0x44, 0x00, 0x4e, 0x00, 0x58,
					     0x00, 0x62, 0x00, 0x6c, 0x00, 0x76,
					     0x00, 0x80, 0x00, 0x8a, 0x00, 0x94,
					     0x00, 0x9e, 0x00, 0xa8, 0x00, 0xb2,
					     0x00, 0xbc, 0x00, 0xc6, 0x00, 0xd0,
					     0x00, 0xda, 0x00, 0xe4, 0x00, 0xee,
					     0x00, 0xf8, 0x01, 0x02, 0x01, 0x0c,
					     0x01, 0x16, 0x01, 0x20, 0x01, 0x2a,
					     0x01, 0x34, 0x01, 0x3e, 0x01, 0x42,
					     0x01, 0x47);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
					     0x55, 0xaa, 0x52, 0x08, 0x04);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2,
					     0x0d, 0x0d, 0x0d, 0x0d, 0x0a,
					     0x14, 0x14, 0x14, 0x14, 0x0a,
					     0x18, 0x18, 0x18, 0x18, 0x16,
					     0x20, 0x20, 0x20, 0x20, 0x1d,
					     0x22, 0x22, 0x22, 0x22, 0x20,
					     0x16, 0x16, 0x16, 0x16, 0x12,
					     0x1d, 0x1d, 0x1d, 0x1d, 0x0f,
					     0x22, 0x22, 0x22, 0x22, 0x20,
					     0x2a, 0x2a, 0x2a, 0x2a, 0x28,
					     0x2b, 0x2b, 0x2b, 0x2b, 0x2a,
					     0x08, 0x08, 0x08, 0x08, 0x0f,
					     0x1d, 0x1d, 0x1d, 0x1d, 0x14,
					     0x2a, 0x2a, 0x2a, 0x2a, 0x18,
					     0x32, 0x32, 0x32, 0x32, 0x30,
					     0x34, 0x34, 0x34, 0x34, 0x32);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4,
					     0x0d, 0x0d, 0x0d, 0x0d, 0x0a,
					     0x14, 0x14, 0x14, 0x14, 0x0a,
					     0x18, 0x18, 0x18, 0x18, 0x16,
					     0x20, 0x20, 0x20, 0x20, 0x1d,
					     0x22, 0x22, 0x22, 0x22, 0x20,
					     0x16, 0x16, 0x16, 0x16, 0x12,
					     0x1d, 0x1d, 0x1d, 0x1d, 0x0f,
					     0x22, 0x22, 0x22, 0x22, 0x20,
					     0x2a, 0x2a, 0x2a, 0x2a, 0x28,
					     0x2b, 0x2b, 0x2b, 0x2b, 0x2a,
					     0x08, 0x08, 0x08, 0x08, 0x0f,
					     0x1d, 0x1d, 0x1d, 0x1d, 0x14,
					     0x2a, 0x2a, 0x2a, 0x2a, 0x18,
					     0x32, 0x32, 0x32, 0x32, 0x30,
					     0x34, 0x34, 0x34, 0x34, 0x32);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
					     0x55, 0xaa, 0x52, 0x08, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x18);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x0f);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2,
					     0x30, 0x20, 0x81, 0x47);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3,
					     0x00, 0x08, 0x00, 0x18, 0x00, 0x18,
					     0x00, 0x31, 0x00, 0x31, 0x00, 0x62,
					     0x00, 0x62, 0x00, 0xc0, 0x00, 0xc0,
					     0x01, 0x46, 0x01, 0x46, 0x01, 0x47,
					     0x01, 0x47, 0x03, 0x33, 0x03, 0x33,
					     0x07, 0xff, 0x07, 0xff, 0x0f, 0xff);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
					     0x55, 0xaa, 0x52, 0x08, 0x04);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2,
					     0x20, 0x1e, 0x0e, 0x0d, 0x0a,
					     0x22, 0x20, 0x18, 0x14, 0x0a,
					     0x24, 0x22, 0x20, 0x18, 0x16,
					     0x26, 0x24, 0x22, 0x20, 0x1d,
					     0x2f, 0x28, 0x26, 0x22, 0x20,
					     0x80, 0x24, 0x20, 0x16, 0x12,
					     0x70, 0x26, 0x24, 0x1d, 0x0f,
					     0x64, 0x28, 0x26, 0x22, 0x20,
					     0x5f, 0x2a, 0x28, 0x2a, 0x28,
					     0x30, 0x2d, 0x2c, 0x2b, 0x2a,
					     0x2f, 0x2f, 0x20, 0x08, 0x0f,
					     0x30, 0x32, 0x2c, 0x1d, 0x14,
					     0x3d, 0x34, 0x2e, 0x2a, 0x18,
					     0x48, 0x36, 0x2f, 0x32, 0x30,
					     0x5f, 0x38, 0x36, 0x34, 0x32);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4,
					     0x20, 0x1e, 0x0e, 0x0d, 0x0a,
					     0x22, 0x20, 0x18, 0x14, 0x0a,
					     0x24, 0x22, 0x20, 0x18, 0x16,
					     0x26, 0x24, 0x22, 0x20, 0x1d,
					     0x2f, 0x28, 0x26, 0x22, 0x20,
					     0x80, 0x24, 0x20, 0x16, 0x12,
					     0x70, 0x26, 0x24, 0x1d, 0x0f,
					     0x64, 0x28, 0x26, 0x22, 0x20,
					     0x5f, 0x2a, 0x28, 0x2a, 0x28,
					     0x30, 0x2d, 0x2c, 0x2b, 0x2a,
					     0x2f, 0x2f, 0x20, 0x08, 0x0f,
					     0x30, 0x32, 0x2c, 0x1d, 0x14,
					     0x3d, 0x34, 0x2e, 0x2a, 0x18,
					     0x48, 0x36, 0x2f, 0x32, 0x30,
					     0x5f, 0x38, 0x36, 0x34, 0x32);
	}

	return dsi_ctx.accum_err;
}

static int psyche_l3a_parse_bool(const char *buf, bool *enable)
{
	unsigned int val;

	if (!kstrtobool(buf, enable))
		return 0;

	if (!kstrtouint(buf, 0, &val)) {
		*enable = !!val;
		return 0;
	}

	return -EINVAL;
}

static ssize_t hbm_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	bool enabled;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	enabled = ctx->hbm_enabled;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", enabled ? 1U : 0U);
}

static ssize_t hbm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	bool enable;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = psyche_l3a_parse_bool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	if (ctx->hbm_enabled == enable) {
		mutex_unlock(&ctx->lock);
		return count;
	}
	ctx->hbm_enabled = enable;
	ret = psyche_l3a_apply_hbm_locked(ctx, enable);
	mutex_unlock(&ctx->lock);

	if (ret)
		dev_warn(dev, "L3A HBM=%u DCS write failed: %d\n", enable, ret);

	return count;
}
static DEVICE_ATTR_RW(hbm);

static ssize_t dc_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	bool enabled;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	enabled = ctx->dc_enabled;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", enabled ? 1U : 0U);
}

static ssize_t dc_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	bool enable;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = psyche_l3a_parse_bool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	if (ctx->dc_enabled == enable) {
		mutex_unlock(&ctx->lock);
		return count;
	}
	ctx->dc_enabled = enable;
	ret = psyche_l3a_apply_dc_locked(ctx, enable);
	mutex_unlock(&ctx->lock);

	if (ret)
		dev_warn(dev, "L3A DC=%u DCS write failed: %d\n", enable, ret);

	return count;
}
static DEVICE_ATTR_RW(dc);

static int psyche_l3a_apply_lhbm_locked(struct l3a_mp_42_02_0a_dsc *ctx,
					unsigned int mode)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->prepared)
		return 0;

	if (mode == 0) {
		u16 bl = ctx->panel.backlight ?
			 clamp_t(u16, ctx->panel.backlight->props.brightness, 0, 4095) :
			 0;

		/* mi,mdss-dsi-fod-lhbm-off-command */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x04);
		if (!dsi_ctx.accum_err && bl == 0) {
			unsigned long saved_flags = ctx->dsi->mode_flags;

			ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
			mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, 0);
			ctx->dsi->mode_flags = saved_flags;
		}
		if (!dsi_ctx.accum_err && ctx->dc_enabled)
			return psyche_l3a_apply_dc_locked(ctx, true);
		return dsi_ctx.accum_err;
	}

	/*
	 * Stock psyche-4.19-merged.dts mi,mdss-dsi-fod-lhbm-white-{1000,110}nit-command
	 * with stock mi_dsi_update_lhbm_cmd_b2reg (DC state) and mi_dsi_update_lhbm_cmd_87reg
	 * (per-backlight 0x87 background alpha table so non-FOD screen brightness never shifts).
	 * Hardware LHBM circle center: 0x88 0x02 0x1c 0x08 0x73 -> (540, 2163) on 1080x2400.
	 */
	{
		u16 bl = ctx->panel.backlight ?
			 clamp_t(u16, ctx->panel.backlight->props.brightness, 0, 4095) :
			 0x133;
		u16 alpha = psyche_l3a_lhbm_alpha[bl];
		const u8 reg_b2[] = { 0xb2, ctx->dc_enabled ? 0x98 : 0x18 };
		const u8 reg_87[] = { 0x87, (alpha >> 8) & 0x0f, alpha & 0xff };

		if (bl == 0) {
			/*
			 * During screen-off blind unlock (blockScreenOn), SDM leaves DBV (0x51) at 0.
			 * Raise DBV to 1 so OLED emission PWM is active while reg 0x87=0x000 keeps
			 * the non-LHBM background completely black and the 1000-nit FOD circle lit.
			 */
			unsigned long saved_flags = ctx->dsi->mode_flags;

			ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
			mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, 1);
			ctx->dsi->mode_flags = saved_flags;
		}

		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
					     0x55, 0xaa, 0x52, 0x08, 0x00);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, reg_b2, sizeof(reg_b2));
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
					     0x55, 0xaa, 0x52, 0x08, 0x02);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x08);
		if (mode == 2) {
			/* 110nit white LHBM (low ambient light) */
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0,
						     0x07, 0x13, 0x06, 0x49, 0x07, 0xa4);
		} else {
			/* 1000nit white LHBM (default optical FOD illumination) */
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0,
						     0x0b, 0x00, 0x09, 0x92, 0x0b, 0x0e);
		}
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x02, 0x1c, 0x08, 0x73);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, reg_87, sizeof(reg_87));
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x05);
		mipi_dsi_msleep(&dsi_ctx, ctx->current_fps >= 120 ? 25 :
				(ctx->current_fps >= 90 ? 34 : 50));
	}

	return dsi_ctx.accum_err;
}

static void psyche_l3a_send_group(struct mipi_dsi_multi_context *ctx,
				  const struct mipi_dsi_msg *msgs, size_t count, bool batch)
{
	size_t i;

	if (ctx->accum_err)
		return;

	if (IS_BUILTIN(CONFIG_DRM_MSM) && IS_ENABLED(CONFIG_DRM_MSM_DSI) && batch) {
		ctx->accum_err = msm_dsi_host_cmd_tx_batch(ctx->dsi->host, msgs, count);
		return;
	}

	for (i = 0; i < count && !ctx->accum_err; i++) {
		const u8 *buf = msgs[i].tx_buf;

		if (msgs[i].tx_len == 2)
			psyche_dcs_vendor_write2(ctx, buf[0], buf[1]);
		else
			mipi_dsi_dcs_write_buffer_multi(ctx, buf, msgs[i].tx_len);
	}
}

static void psyche_l3a_high_fps(struct mipi_dsi_multi_context *ctx, bool hz120,
				bool seamless)
{
	const u8 payload[][6] = {
		{ 0x2f, hz120 ? 0x02 : 0x03 },
		{ 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00 },
		{ 0x6f, hz120 ? 0x09 : 0x0a },
		{ 0xc0, hz120 ? 0x20 : 0x01 },
		{ 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x02 },
		{ 0xcc, 0x30 },
		{ 0xce, 0x01 },
		{ 0xcc, 0x00 },
	};
	struct mipi_dsi_msg msgs[ARRAY_SIZE(payload)] = {};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(payload); i++) {
		msgs[i].channel = ctx->dsi->channel;
		msgs[i].type = MIPI_DSI_DCS_LONG_WRITE;
		msgs[i].flags = MIPI_DSI_MSG_USE_LPM;
		msgs[i].tx_buf = payload[i];
		msgs[i].tx_len = payload[i][0] == 0xf0 ? 6 : 2;
	}

	/* In the stock table only 2F, CE and the final CC carry LAST. */
	psyche_l3a_send_group(ctx, msgs, 1, seamless);
	if (ctx->accum_err)
		return;
	psyche_l3a_send_group(ctx, msgs + 1, 6, seamless);
	if (ctx->accum_err)
		return;

	usleep_range(10000, 10100);
	psyche_l3a_send_group(ctx, msgs + 7, 1, seamless);
}

static int psyche_l3a_apply_fps_locked(struct l3a_mp_42_02_0a_dsc *ctx, u32 fps,
				       bool seamless)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long saved_flags;

	if (!ctx->prepared)
		return 0;

	saved_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	if (fps >= 90) {
		psyche_l3a_high_fps(&dsi_ctx, fps >= 120, seamless);
		if (!dsi_ctx.accum_err)
			ctx->current_fps = fps >= 120 ? 120 : 90;
	} else {
		/* Stock timing@0 (60Hz) qcom,mdss-dsi-timing-switch-command */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x01);
		if (!dsi_ctx.accum_err)
			ctx->current_fps = 60;
	}

	if (dsi_ctx.accum_err)
		ctx->current_fps = 0;

	ctx->dsi->mode_flags = saved_flags;
	return dsi_ctx.accum_err;
}

static bool psyche_l3a_is_prepared_cb(void)
{
	struct l3a_mp_42_02_0a_dsc *ctx = READ_ONCE(g_psyche_panel_ctx);

	return ctx && READ_ONCE(ctx->prepared);
}

static int psyche_l3a_seamless_set_fps_cb(u32 fps)
{
	struct l3a_mp_42_02_0a_dsc *ctx = READ_ONCE(g_psyche_panel_ctx);
	int ret;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	if (!ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return -ENODEV;
	}
	if (ctx->current_fps == fps) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	ret = psyche_l3a_apply_fps_locked(ctx, fps, true);
	mutex_unlock(&ctx->lock);

	if (ret)
		dev_warn(&ctx->dsi->dev, "L3A seamless %uHz switch failed: %d\n",
			 fps, ret);
	return ret;
}

static u32 psyche_l3a_target_fps(struct l3a_mp_42_02_0a_dsc *ctx)
{
	struct drm_connector *conn = READ_ONCE(ctx->connector);
	struct drm_crtc *crtc;
	int vrefresh;

	if (!conn || !conn->state)
		return 60;
	crtc = conn->state->crtc;
	if (!crtc || !crtc->state)
		return 60;
	vrefresh = drm_mode_vrefresh(&crtc->state->mode);
	if (vrefresh >= 115)
		return 120;
	if (vrefresh >= 85)
		return 90;
	return 60;
}

static int psyche_l3a_set_lhbm_mode(struct l3a_mp_42_02_0a_dsc *ctx,
				    unsigned int mode)
{
	bool new_fod_ui = (mode != 0);
	bool notify_fod_ui = false;
	int ret = 0;

	if (!ctx || mode > 2)
		return -EINVAL;

	mutex_lock(&ctx->lock);
	if (ctx->lhbm_mode != mode) {
		ctx->lhbm_mode = mode;
		ret = psyche_l3a_apply_lhbm_locked(ctx, mode);
	}
	/*
	 * Defer fod_ui=1 until the OLED is actually powered on (ctx->prepared) so
	 * Goodix does not capture a dark frame during screen-off FOD wake; once
	 * l3a_mp_42_02_0a_dsc_prepare() applies pending ctx->lhbm_mode, it notifies fod_ui=1.
	 */
	if (!ctx->prepared || ret)
		new_fod_ui = false;
	if (ctx->fod_ui != new_fod_ui) {
		ctx->fod_ui = new_fod_ui;
		notify_fod_ui = true;
	}
	mutex_unlock(&ctx->lock);

	if (ret)
		dev_warn(&ctx->dsi->dev, "L3A LHBM=%u DCS write failed: %d\n",
			 mode, ret);
	if (notify_fod_ui && ctx->compat_pdev)
		sysfs_notify(&ctx->compat_pdev->dev.kobj, NULL, "fod_ui");

	return ret;
}

static ssize_t lhbm_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	unsigned int mode;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	mode = ctx->lhbm_mode;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", mode);
}

static ssize_t lhbm_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	unsigned int mode;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = kstrtouint(buf, 0, &mode);
	if (ret || mode > 2)
		return -EINVAL;

	psyche_l3a_set_lhbm_mode(ctx, mode);
	return count;
}
static DEVICE_ATTR_RW(lhbm);

static ssize_t fod_ui_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	bool active;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	active = ctx->fod_ui;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", active ? 1 : 0);
}
static DEVICE_ATTR_RO(fod_ui);

static ssize_t disp_param_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct l3a_mp_42_02_0a_dsc *ctx = READ_ONCE(g_psyche_panel_ctx);
	u32 val;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	val = ctx->last_disp_param;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "0x%x\n", val);
}

static ssize_t disp_param_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct l3a_mp_42_02_0a_dsc *ctx = READ_ONCE(g_psyche_panel_ctx);
	unsigned int val;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->last_disp_param = val;
	mutex_unlock(&ctx->lock);

	/*
	 * Xiaomi SM8250 (psyche) disp_param FOD LHBM opcodes:
	 *   0x20000 / 0x20001 / 0x1000000: 1000-nit white LHBM ON + fod_ui=1
	 *   0x20002:                       110-nit white LHBM ON + fod_ui=1
	 *   0xF0000 / 0x2000000 / 0xF00 / 0: LHBM OFF + fod_ui=0
	 */
	switch (val) {
	case 0x20000:
	case 0x20001:
	case 0x1000000:
		psyche_l3a_set_lhbm_mode(ctx, 1);
		break;
	case 0x20002:
		psyche_l3a_set_lhbm_mode(ctx, 2);
		break;
	case 0xF0000:
	case 0x2000000:
	case 0xF00:
	case 0:
		psyche_l3a_set_lhbm_mode(ctx, 0);
		break;
	default:
		break;
	}

	return count;
}
static DEVICE_ATTR_RW(disp_param);

static ssize_t fps_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct l3a_mp_42_02_0a_dsc *ctx = dev_get_drvdata(dev);
	u32 fps;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	fps = ctx->current_fps ? ctx->current_fps : 60;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", fps);
}
static DEVICE_ATTR_RO(fps);

static struct attribute *psyche_l3a_attrs[] = {
	&dev_attr_hbm.attr,
	&dev_attr_dc.attr,
	&dev_attr_lhbm.attr,
	&dev_attr_fod_ui.attr,
	&dev_attr_fps.attr,
	NULL,
};

static const struct attribute_group psyche_l3a_attr_group = {
	.attrs = psyche_l3a_attrs,
};

static const struct attribute_group *psyche_l3a_attr_groups[] = {
	&psyche_l3a_attr_group,
	NULL,
};

static void psyche_l3a_unregister_compat_pdev(void *data)
{
	struct platform_device *pdev = data;

	platform_device_unregister(pdev);
}

/*
 * Expose /sys/devices/platform/soc/soc:qcom,dsi-display-primary/{dc,hbm}
 * so ColorOS / LiveDisplay AntiFlicker and HBM HALs work without crashing.
 */
static void psyche_l3a_register_compat_sysfs(struct l3a_mp_42_02_0a_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	struct device_node *soc_np;
	struct platform_device *soc_pdev = NULL;
	struct platform_device *compat_pdev;
	int ret;

	compat_pdev = platform_device_alloc("soc:qcom,dsi-display-primary",
					    PLATFORM_DEVID_NONE);
	if (!compat_pdev) {
		dev_warn(dev, "Failed to allocate LiveDisplay compat platform device\n");
		return;
	}

	soc_np = of_find_node_by_path("/soc");
	if (soc_np) {
		soc_pdev = of_find_device_by_node(soc_np);
		of_node_put(soc_np);
		if (soc_pdev)
			compat_pdev->dev.parent = &soc_pdev->dev;
	}

	compat_pdev->dev.groups = psyche_l3a_attr_groups;
	platform_set_drvdata(compat_pdev, ctx);

	ret = platform_device_add(compat_pdev);
	if (soc_pdev)
		put_device(&soc_pdev->dev);
	if (ret) {
		dev_warn(dev, "Failed to add LiveDisplay compat platform device: %d\n", ret);
		platform_device_put(compat_pdev);
		return;
	}

	ctx->compat_pdev = compat_pdev;
	ret = devm_add_action_or_reset(dev, psyche_l3a_unregister_compat_pdev, compat_pdev);
	if (ret)
		ctx->compat_pdev = NULL;
}

static int l3a_mp_42_02_0a_dsc_on(struct l3a_mp_42_02_0a_dsc *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x07, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x07, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x1f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x00, 0x50);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc9,
				     0x21, 0x00, 0x27, 0xd9, 0x27, 0xd9, 0x00,
				     0x00, 0x3f, 0xe0, 0x8e, 0xc6, 0x3f, 0xe0,
				     0x8e, 0xc6, 0x80, 0x06, 0x33, 0xd5, 0xf1,
				     0x00, 0x16, 0x13, 0x00, 0x7b, 0x78, 0x33,
				     0xd0, 0x27, 0xd9, 0x0f, 0x9b, 0x9b, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca,
				     0x27, 0x00, 0x27, 0xd9, 0x27, 0xd9, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xe0,
				     0x8e, 0xc6, 0x80, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x7c, 0x13, 0x00, 0xe1, 0x78, 0x33,
				     0xd0, 0x00, 0x00, 0x03, 0x65, 0x9b, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb,
				     0x2d, 0x00, 0x27, 0xd9, 0x27, 0xd9, 0x00,
				     0x00, 0x3f, 0xe0, 0x8e, 0xc6, 0x80, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x16, 0x79, 0x00, 0x7b, 0xde, 0x33,
				     0x70, 0x00, 0x00, 0x0c, 0x9b, 0x65, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcc,
				     0x2b, 0x00, 0x27, 0xd9, 0x27, 0xd9, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00,
				     0x00, 0x00, 0x7f, 0xf9, 0xcc, 0x2a, 0x0f,
				     0x00, 0x7c, 0x79, 0x00, 0xe1, 0xde, 0x33,
				     0x7f, 0xd8, 0x27, 0x00, 0x65, 0x65, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xcd, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xce, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xcf, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xd0, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc1, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc2, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc3, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc4, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc5, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc6, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc7, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc8, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x05, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91,
				     0xab, 0x28, 0x00, 0x0c, 0xc2, 0x00, 0x03,
				     0x1c, 0x01, 0x7e, 0x00, 0x0f, 0x08, 0xbb,
				     0x04, 0x3d, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0x5f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3,
				     0x9b, 0x01, 0x94, 0xd0, 0x22, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x61);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xf3, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc0, 0x46);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x08);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xb5, 0x32);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x33, 0x23, 0x2b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x01);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x00, 0x00, 0x11);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x06);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xd2, 0x05);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x0f);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xd2, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x00, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xce, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x05);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xca, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb, 0x22, 0x22, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0,
				     0x55, 0xaa, 0x52, 0x08, 0x00);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x01);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xc0, 0xb3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	psyche_dcs_vendor_write2(&dsi_ctx, 0x6f, 0x2e);
	psyche_dcs_vendor_write2(&dsi_ctx, 0xfb, 0xd1);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int l3a_mp_42_02_0a_dsc_off(struct l3a_mp_42_02_0a_dsc *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

/* Power delays are in milliseconds, from dsi_panel_pwr_supply_vci_l3a. */
static void psyche_l3a_power_off(struct l3a_mp_42_02_0a_dsc *ctx, int enabled)
{
	static const unsigned int pre_off[] = { 2, 0, 1 };
	static const unsigned int post_off[] = { 2, 0, 2 };
	int ret;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	while (enabled--) {
		if (pre_off[enabled])
			usleep_range(pre_off[enabled] * 1000, pre_off[enabled] * 1000 + 500);
		ret = regulator_disable(ctx->supplies[enabled].consumer);
		if (ret)
			dev_warn(&ctx->dsi->dev, "Could not disable %s: %d\n",
				 ctx->supplies[enabled].supply, ret);
		if (post_off[enabled])
			usleep_range(post_off[enabled] * 1000, post_off[enabled] * 1000 + 500);
	}
}

static int psyche_l3a_power_on(struct l3a_mp_42_02_0a_dsc *ctx)
{
	static const unsigned int post_on[] = { 3, 3, 10 };
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(post_on); i++) {
		ret = regulator_enable(ctx->supplies[i].consumer);
		if (ret) {
			psyche_l3a_power_off(ctx, i);
			return ret;
		}
		usleep_range(post_on[i] * 1000, post_on[i] * 1000 + 500);
	}
	return 0;
}

static void psyche_l3a_health_work(struct work_struct *work)
{
	struct l3a_mp_42_02_0a_dsc *ctx =
		container_of(to_delayed_work(work), struct l3a_mp_42_02_0a_dsc, health_work);
	static const u8 page[] = { 0xff, 0xaa, 0x55, 0xa5, 0x81 };
	static const u8 offset[] = { 0x6f, 0x0f };
	static const u8 expected[] = {
		0xab, 0x28, 0x00, 0x0c, 0xc2, 0x00, 0x03, 0x1c, 0x01,
		0x7e, 0x00, 0x0f, 0x08, 0xbb, 0x04, 0x3d, 0x10, 0xf0,
	};
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 fa = 0, status[sizeof(expected)] = {};
	ssize_t ret;

	dev_info(dev, "L3A vendor health read starting\n");
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, page, sizeof(page));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, offset, sizeof(offset));
	if (dsi_ctx.accum_err) {
		dev_warn(dev, "L3A health offset write failed: %d\n", dsi_ctx.accum_err);
		return;
	}

	ret = mipi_dsi_dcs_read(dsi, 0xfa, &fa, sizeof(fa));
	if (ret != sizeof(fa)) {
		dev_warn(dev, "L3A health read 0xfa failed: %zd\n", ret);
		return;
	}
	dev_info(dev, "L3A health read 0xfa: %#x expected 0x00\n", fa);

	ret = mipi_dsi_dcs_read(dsi, 0x91, status, sizeof(status));
	if (ret != sizeof(status)) {
		dev_warn(dev, "L3A health read 0x91 incomplete: %zd\n", ret);
		return;
	}
	dev_info(dev, "L3A health read 0x91: %*phN matches vendor table=%d\n",
		 (int)sizeof(status), status, !fa && !memcmp(status, expected, sizeof(status)));
}

static void psyche_l3a_cancel_health(void *data)
{
	struct l3a_mp_42_02_0a_dsc *ctx = data;

	cancel_delayed_work_sync(&ctx->health_work);
}

static int l3a_mp_42_02_0a_dsc_prepare(struct drm_panel *panel)
{
	struct l3a_mp_42_02_0a_dsc *ctx = to_l3a_mp_42_02_0a_dsc(panel);
	struct device *dev = &ctx->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	bool adopted_splash = false;
	int ret;

	ret = psyche_l3a_power_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	if (!ctx->cont_splash_done) {
		ctx->cont_splash_done = true;
		if (cont_splash) {
			u8 mode = 0;
			u8 bl[2] = {};
			int pm_ret;

			pm_ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
			if (pm_ret) {
				usleep_range(2000, 3000);
				pm_ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
			}
			if (!pm_ret && mode == 0x9c) {
				ssize_t bl_ret = mipi_dsi_dcs_read(ctx->dsi,
								   MIPI_DCS_GET_DISPLAY_BRIGHTNESS,
								   bl, sizeof(bl));
				u16 abl_bl = (bl_ret == sizeof(bl)) ?
					     (((u16)bl[0] << 8) | bl[1]) : 0;

				if (abl_bl > 0 && abl_bl <= 4095 && ctx->panel.backlight)
					ctx->panel.backlight->props.brightness = abl_bl;
				dev_info(dev,
					 "L3A cont_splash handoff: panel already awake (0x0a=%#x, 0x52=%zd:[%02x %02x], bl=%u), skipping reset & init\n",
					 mode, bl_ret, bl[0], bl[1],
					 ctx->panel.backlight ? ctx->panel.backlight->props.brightness : 0);
				adopted_splash = true;
			} else {
				dev_info(dev,
					 "L3A cont_splash fallback: 0x0a read rc=%d mode=%#x, running full init\n",
					 pm_ret, mode);
				/*
				 * If the panel is still in Sleep-Out (bit 4 set), exit cleanly via
				 * Display Off + Sleep In + 120 ms before HW reset so we never violate
				 * the MIPI 120 ms Sleep-Out reset recovery window.
				 */
				if (!pm_ret && (mode & 0x10))
					l3a_mp_42_02_0a_dsc_off(ctx);
			}
		}
	}

	if (!adopted_splash) {
		l3a_mp_42_02_0a_dsc_reset(ctx);

		ret = l3a_mp_42_02_0a_dsc_on(ctx);
		if (ret < 0) {
			dev_err(dev, "Failed to initialize panel: %d\n", ret);
			goto power_off;
		}

		drm_dsc_pps_payload_pack(&pps, &ctx->dsc);

		ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
		if (ret < 0) {
			dev_err(panel->dev, "failed to transmit PPS: %d\n", ret);
			goto power_off;
		}

		/* The vendor sequence enables compression through DCS 0x90. */
		if (!vendor_compression_enable) {
			ret = mipi_dsi_compression_mode(ctx->dsi, true);
			if (ret < 0) {
				dev_err(dev, "failed to enable compression mode: %d\n", ret);
				goto power_off;
			}
		}

		if (read_power_mode) {
			u8 mode;

			ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
			if (ret < 0)
				dev_warn(dev, "panel power mode read failed: %d\n", ret);
			else
				dev_info(dev, "panel power mode readback %#x\n", mode);
		}
	}

	{
		bool notify_fod_ui = false;

		mutex_lock(&ctx->lock);
		ctx->prepared = true;
		ctx->current_fps = 60;
		{
			u32 want_fps = psyche_l3a_target_fps(ctx);

			if (want_fps != 60 && psyche_l3a_apply_fps_locked(ctx, want_fps, false))
				dev_warn(dev, "L3A %uHz switch failed\n", want_fps);
		}
		if (ctx->dc_enabled && psyche_l3a_apply_dc_locked(ctx, true))
			dev_warn(dev, "L3A DC restore failed\n");
		if (ctx->hbm_enabled && psyche_l3a_apply_hbm_locked(ctx, true))
			dev_warn(dev, "L3A HBM restore failed\n");
		if (ctx->lhbm_mode) {
			if (psyche_l3a_apply_lhbm_locked(ctx, ctx->lhbm_mode))
				dev_warn(dev, "L3A LHBM restore failed\n");
			else if (!ctx->fod_ui) {
				ctx->fod_ui = true;
				notify_fod_ui = true;
			}
		}
		mutex_unlock(&ctx->lock);

		if (notify_fod_ui && ctx->compat_pdev)
			sysfs_notify(&ctx->compat_pdev->dev.kobj, NULL, "fod_ui");
	}

	if (vendor_health_read)
		schedule_delayed_work(&ctx->health_work, msecs_to_jiffies(3000));

	return 0;

power_off:
	psyche_l3a_power_off(ctx, ARRAY_SIZE(l3a_mp_42_02_0a_dsc_supplies));
	return ret;
}

static void psyche_l3a_attach_disp_param(struct l3a_mp_42_02_0a_dsc *ctx,
					 struct drm_connector *connector)
{
	struct device *kdev;
	int ret;

	if (!ctx || !connector)
		return;

	kdev = READ_ONCE(connector->kdev);
	if (!kdev)
		return;

	mutex_lock(&ctx->lock);
	if (ctx->disp_param_dev) {
		mutex_unlock(&ctx->lock);
		return;
	}
	ctx->disp_param_dev = kdev;
	mutex_unlock(&ctx->lock);

	ret = device_create_file(kdev, &dev_attr_disp_param);
	if (ret && ret != -EEXIST) {
		dev_warn(&ctx->dsi->dev, "Failed to expose %s/disp_param: %d\n",
			 dev_name(kdev), ret);
		mutex_lock(&ctx->lock);
		ctx->disp_param_dev = NULL;
		mutex_unlock(&ctx->lock);
	} else {
		dev_info(&ctx->dsi->dev, "Exposed %s/disp_param for FOD LHBM\n",
			 dev_name(kdev));
	}
}

static int l3a_mp_42_02_0a_dsc_enable(struct drm_panel *panel)
{
	struct l3a_mp_42_02_0a_dsc *ctx = to_l3a_mp_42_02_0a_dsc(panel);
	u32 want_fps = psyche_l3a_target_fps(ctx);

	psyche_l3a_attach_disp_param(ctx, READ_ONCE(ctx->connector));

	mutex_lock(&ctx->lock);
	if (ctx->prepared && want_fps != ctx->current_fps) {
		if (psyche_l3a_apply_fps_locked(ctx, want_fps, false))
			dev_warn(&ctx->dsi->dev, "L3A enable %uHz switch failed\n", want_fps);
	}
	mutex_unlock(&ctx->lock);

	return 0;
}

static int l3a_mp_42_02_0a_dsc_unprepare(struct drm_panel *panel)
{
	struct l3a_mp_42_02_0a_dsc *ctx = to_l3a_mp_42_02_0a_dsc(panel);
	struct device *dev = &ctx->dsi->dev;
	bool notify_fod_ui = false;
	int ret;

	mutex_lock(&ctx->lock);
	ctx->prepared = false;
	ctx->lhbm_mode = 0;
	if (ctx->fod_ui) {
		ctx->fod_ui = false;
		notify_fod_ui = true;
	}
	mutex_unlock(&ctx->lock);

	if (notify_fod_ui && ctx->compat_pdev)
		sysfs_notify(&ctx->compat_pdev->dev.kobj, NULL, "fod_ui");

	psyche_l3a_cancel_health(ctx);
	ret = l3a_mp_42_02_0a_dsc_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	psyche_l3a_power_off(ctx, ARRAY_SIZE(l3a_mp_42_02_0a_dsc_supplies));

	return 0;
}

static const struct drm_display_mode l3a_mp_42_02_0a_dsc_modes[] = {
	{
		/* timing@0: 60 Hz (PREFERRED boot mode matching stock bootloader handoff) */
		.clock = (1080 + 260 + 125 + 260) * (2400 + 260 + 121 + 260) * 60 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 260,
		.hsync_end = 1080 + 260 + 125,
		.htotal = 1080 + 260 + 125 + 260,
		.vdisplay = 2400,
		.vsync_start = 2400 + 260,
		.vsync_end = 2400 + 260 + 121,
		.vtotal = 2400 + 260 + 121 + 260,
		.width_mm = 65,
		.height_mm = 145,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{
		/* timing@1: 90 Hz */
		.clock = (1080 + 120 + 100 + 120) * (2400 + 200 + 110 + 200) * 90 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 120,
		.hsync_end = 1080 + 120 + 100,
		.htotal = 1080 + 120 + 100 + 120,
		.vdisplay = 2400,
		.vsync_start = 2400 + 200,
		.vsync_end = 2400 + 200 + 110,
		.vtotal = 2400 + 200 + 110 + 200,
		.width_mm = 65,
		.height_mm = 145,
		.type = DRM_MODE_TYPE_DRIVER,
	},
	{
		/* timing@2: 120 Hz */
		.clock = (1080 + 70 + 76 + 72) * (2400 + 82 + 80 + 82) * 120 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 70,
		.hsync_end = 1080 + 70 + 76,
		.htotal = 1080 + 70 + 76 + 72,
		.vdisplay = 2400,
		.vsync_start = 2400 + 82,
		.vsync_end = 2400 + 82 + 80,
		.vtotal = 2400 + 82 + 80 + 82,
		.width_mm = 65,
		.height_mm = 145,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int l3a_mp_42_02_0a_dsc_get_modes(struct drm_panel *panel,
					 struct drm_connector *connector)
{
	struct l3a_mp_42_02_0a_dsc *ctx = to_l3a_mp_42_02_0a_dsc(panel);
	int count = 0;
	size_t i;

	WRITE_ONCE(ctx->connector, connector);
	psyche_l3a_attach_disp_param(ctx, connector);

	for (i = 0; i < ARRAY_SIZE(l3a_mp_42_02_0a_dsc_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &l3a_mp_42_02_0a_dsc_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	connector->display_info.width_mm = l3a_mp_42_02_0a_dsc_modes[0].width_mm;
	connector->display_info.height_mm = l3a_mp_42_02_0a_dsc_modes[0].height_mm;

	return count;
}

static const struct drm_panel_funcs l3a_mp_42_02_0a_dsc_panel_funcs = {
	.prepare = l3a_mp_42_02_0a_dsc_prepare,
	.enable = l3a_mp_42_02_0a_dsc_enable,
	.unprepare = l3a_mp_42_02_0a_dsc_unprepare,
	.get_modes = l3a_mp_42_02_0a_dsc_get_modes,
};

static int l3a_mp_42_02_0a_dsc_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct l3a_mp_42_02_0a_dsc *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	if (ctx)
		mutex_lock(&ctx->lock);

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	if (!ret && ctx && ctx->lhbm_mode) {
		u16 clamped = clamp_t(u16, brightness, 0, 4095);
		u16 alpha = psyche_l3a_lhbm_alpha[clamped];
		const u8 reg_87[] = { 0x87, (alpha >> 8) & 0x0f, alpha & 0xff };
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, reg_87, sizeof(reg_87));
	}
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	if (ctx)
		mutex_unlock(&ctx->lock);

	return ret;
}

static const struct backlight_ops l3a_mp_42_02_0a_dsc_bl_ops = {
	.update_status = l3a_mp_42_02_0a_dsc_bl_update_status,
};

static struct backlight_device *
l3a_mp_42_02_0a_dsc_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 0x600,
		.max_brightness = 4095,
	};

	/* Native QCOM SDM HWC / Android Light HAL backlight device name */
	return devm_backlight_device_register(dev, "panel0-backlight", dev, dsi,
					      &l3a_mp_42_02_0a_dsc_bl_ops, &props);
}

static void psyche_l3a_remove_panel(void *panel)
{
	struct l3a_mp_42_02_0a_dsc *ctx = to_l3a_mp_42_02_0a_dsc(panel);

	if (ctx->disp_param_dev) {
		device_remove_file(ctx->disp_param_dev, &dev_attr_disp_param);
		ctx->disp_param_dev = NULL;
	}
	if (READ_ONCE(g_psyche_panel_ctx) == ctx) {
		psyche_register_seamless_fps_ops(NULL, NULL);
		WRITE_ONCE(g_psyche_panel_ctx, NULL);
	}
	drm_panel_remove(panel);
}

static int l3a_mp_42_02_0a_dsc_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct l3a_mp_42_02_0a_dsc *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct l3a_mp_42_02_0a_dsc, panel,
				   &l3a_mp_42_02_0a_dsc_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(l3a_mp_42_02_0a_dsc_supplies),
					    l3a_mp_42_02_0a_dsc_supplies,
					    &ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	INIT_DELAYED_WORK(&ctx->health_work, psyche_l3a_health_work);
	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;
	mipi_dsi_set_drvdata(dsi, ctx);
	WRITE_ONCE(g_psyche_panel_ctx, ctx);
	psyche_register_seamless_fps_ops(psyche_l3a_is_prepared_cb,
					 psyche_l3a_seamless_set_fps_cb);

	dsi->lanes = 4;
	/* SM8250 does not use a wide DSI bus. DSC remains 10 bpc. */
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = l3a_mp_42_02_0a_dsc_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);
	ret = devm_add_action_or_reset(dev, psyche_l3a_remove_panel, &ctx->panel);
	if (ret)
		return ret;

	/* This panel only supports DSC; unconditionally enable it */
	dsi->dsc = &ctx->dsc;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;

	/* One 1080-pixel slice covers the entire active line. */
	ctx->dsc.slice_height = 12;
	ctx->dsc.slice_width = 1080;
	ctx->dsc.slice_count = 1;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	ret = devm_device_add_group(dev, &psyche_l3a_attr_group);
	if (ret)
		dev_warn(dev, "Failed to expose panel hbm/dc sysfs attributes: %d\n", ret);

	psyche_l3a_register_compat_sysfs(ctx);

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, psyche_l3a_cancel_health, ctx);
}

static const struct of_device_id l3a_mp_42_02_0a_dsc_of_match[] = {
	{ .compatible = "xiaomi,psyche-l3a-42-02-0a" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, l3a_mp_42_02_0a_dsc_of_match);

static struct mipi_dsi_driver l3a_mp_42_02_0a_dsc_driver = {
	.probe = l3a_mp_42_02_0a_dsc_probe,
	.driver = {
		.name = "panel-l3a-mp-42-02-0a-dsc",
		.of_match_table = l3a_mp_42_02_0a_dsc_of_match,
	},
};
module_mipi_dsi_driver(l3a_mp_42_02_0a_dsc_driver);

MODULE_DESCRIPTION("DRM driver for xiaomi 42 02 0a cmd dsc dsi panel");
MODULE_LICENSE("GPL");
