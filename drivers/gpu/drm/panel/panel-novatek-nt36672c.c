// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36672C DSC video mode panels, as used in the
 * Xiaomi Mi 10T Lite 5G (gauguin).
 *
 * The init/off sequences, timings and DSC parameters come from the vendor
 * device tree (dsi-panel-j17-36-02-0a-dsc-video.dtsi), converted with
 * linux-mdss-dsi-panel-driver-generator and adjusted by hand.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

static const struct regulator_bulk_data nt36672c_supplies[] = {
	{ .supply = "vddio", .init_load_uA = 62000 },
	{ .supply = "vsp", .init_load_uA = 100000 },
	{ .supply = "vsn", .init_load_uA = 100000 },
};

struct nt36672c_panel_desc {
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	void (*on)(struct mipi_dsi_multi_context *dsi_ctx);
	void (*off)(struct mipi_dsi_multi_context *dsi_ctx);
};

struct nt36672c {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	const struct nt36672c_panel_desc *desc;
};

static inline struct nt36672c *to_nt36672c(struct drm_panel *panel)
{
	return container_of_const(panel, struct nt36672c, panel);
}

static void nt36672c_reset(struct nt36672c *ctx)
{
	/* vendor DT: qcom,mdss-dsi-reset-sequence = <1 5>, <0 1>, <1 10> */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static void tianma_j17_36_on(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x24);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4d, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4e, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4f, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x7a, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x7b, 0x8c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x7d, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x80, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x81, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa0, 0x0c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa2, 0x0c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa4, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa5, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc4, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc6, 0xc0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe9, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x25);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xda, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe0, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x2b);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb7, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x1a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xf0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x1c, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x33, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x01, 0x84);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x05, 0x2d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x06, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x07, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x09, 0x45);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x11, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x12, 0x95);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x15, 0x68);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x16, 0x0b);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x29, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x30, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x31, 0xfe);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x32, 0xfd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x33, 0xfb);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x34, 0xf8);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x35, 0xf5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x36, 0xf3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x37, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x38, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x39, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x3a, 0xef);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x3b, 0xec);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x3d, 0xe9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x3f, 0xe5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x40, 0xe5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x41, 0xe5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2a, 0x13);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x45, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x46, 0xf4);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x47, 0xe7);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x48, 0xda);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x49, 0xcd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4a, 0xc0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4b, 0xb3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4c, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4d, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4e, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x4f, 0x99);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x50, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x68);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x52, 0x66);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x66);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x54, 0x66);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2b, 0x0e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x58, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x59, 0xfb);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5a, 0xf7);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5b, 0xf3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5c, 0xef);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5d, 0xe3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5e, 0xda);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5f, 0xd8);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0xd8);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x61, 0xd8);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x62, 0xcb);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x63, 0xbf);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x64, 0xb3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x65, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x66, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x67, 0xb2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x40, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x03);
	/* brightness and CABC as left by the vendor sequence; WLED sets the level */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x0c, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x24);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_EXIT_SLEEP_MODE, 0x00);
	mipi_dsi_msleep(dsi_ctx, 70);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_DISPLAY_ON, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x3f, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x43, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x40, 0x25);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
}

/* vendor DT: qcom,mdss-dsi-post-off-command */
static void tianma_j17_36_off(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x3f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_DISPLAY_OFF, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_ENTER_SLEEP_MODE, 0x00);
	mipi_dsi_msleep(dsi_ctx, 70);
}

/*
 * The vendor DT lists 120, 90 and 60 Hz with "dfps_immediate_porch_mode_vfp":
 * the pixel clock stays the same and the vertical front porch is stretched,
 * vtotal = 2465 * 120 / fps (no panel commands are sent on a switch).
 */
#define TIANMA_J17_36_MODE(vfp, type_flags) {				\
	.clock = (1080 + 50 + 12 + 40) * (2400 + 33 + 2 + 30) * 120 / 1000,	\
	.hdisplay = 1080,						\
	.hsync_start = 1080 + 50,					\
	.hsync_end = 1080 + 50 + 12,					\
	.htotal = 1080 + 50 + 12 + 40,					\
	.vdisplay = 2400,						\
	.vsync_start = 2400 + (vfp),					\
	.vsync_end = 2400 + (vfp) + 2,					\
	.vtotal = 2400 + (vfp) + 2 + 30,				\
	.width_mm = 70,							\
	.height_mm = 155,						\
	.type = DRM_MODE_TYPE_DRIVER | (type_flags),			\
}

static const struct drm_display_mode tianma_j17_36_modes[] = {
	TIANMA_J17_36_MODE(33, DRM_MODE_TYPE_PREFERRED),	/* 120 Hz */
	TIANMA_J17_36_MODE(854, 0),				/* 90 Hz */
	TIANMA_J17_36_MODE(2498, 0),				/* 60 Hz */
};

static const struct nt36672c_panel_desc tianma_j17_36_desc = {
	.modes = tianma_j17_36_modes,
	.num_modes = ARRAY_SIZE(tianma_j17_36_modes),
	.on = tianma_j17_36_on,
	.off = tianma_j17_36_off,
};

static int nt36672c_prepare(struct drm_panel *panel)
{
	struct nt36672c *ctx = to_nt36672c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(nt36672c_supplies), ctx->supplies);
	if (ret < 0)
		return ret;
	usleep_range(10000, 11000);

	nt36672c_reset(ctx);

	ctx->desc->on(&dsi_ctx);
	if (dsi_ctx.accum_err)
		goto err;

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	mipi_dsi_compression_mode_ext_multi(&dsi_ctx, true, MIPI_DSI_COMPRESSION_DSC, 0);
	mipi_dsi_msleep(&dsi_ctx, 28);
	if (dsi_ctx.accum_err)
		goto err;

	return 0;

err:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(nt36672c_supplies), ctx->supplies);
	return dsi_ctx.accum_err;
}

static int nt36672c_unprepare(struct drm_panel *panel)
{
	struct nt36672c *ctx = to_nt36672c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->desc->off(&dsi_ctx);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "failed to power off panel: %d\n",
			dsi_ctx.accum_err);

	regulator_bulk_disable(ARRAY_SIZE(nt36672c_supplies), ctx->supplies);

	/*
	 * The in-cell touch controller shares the panel supplies and reset.
	 * While it watches for wakeup gestures it keeps the supplies enabled,
	 * and resetting the panel would stop it too, so only put the panel in
	 * reset once its supplies are really off (as the vendor driver does
	 * when double tap to wake is on).
	 */
	if (!regulator_is_enabled(ctx->supplies[1].consumer))
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

static int nt36672c_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	struct nt36672c *ctx = to_nt36672c(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ctx->desc->num_modes; i++) {
		mode = drm_mode_duplicate(connector->dev, &ctx->desc->modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = ctx->desc->modes[0].width_mm;
	connector->display_info.height_mm = ctx->desc->modes[0].height_mm;

	return ctx->desc->num_modes;
}

static const struct drm_panel_funcs nt36672c_panel_funcs = {
	.prepare = nt36672c_prepare,
	.unprepare = nt36672c_unprepare,
	.get_modes = nt36672c_get_modes,
};

static int nt36672c_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt36672c *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct nt36672c, panel,
				   &nt36672c_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = device_get_match_data(dev);
	if (!ctx->desc)
		return -ENODEV;

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(nt36672c_supplies),
					    nt36672c_supplies, &ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	/* vendor DT: qcom,mdss-dsi-lp11-init */
	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	/* DSC 1.1, 540x20 slices, 8 bpc, 8 bpp, block prediction */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 20;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = ctx->desc->modes[0].hdisplay / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;
	/*
	 * The vendor DT uses 2 slices per packet; msm DSI only supports 1.
	 * Try 1 first; the DSC stream itself is the same either way.
	 */
	dsi->dsc = &ctx->dsc;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void nt36672c_remove(struct mipi_dsi_device *dsi)
{
	struct nt36672c *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id nt36672c_of_match[] = {
	{ .compatible = "xiaomi,gauguin-nt36672c-tianma", .data = &tianma_j17_36_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt36672c_of_match);

static struct mipi_dsi_driver nt36672c_driver = {
	.probe = nt36672c_probe,
	.remove = nt36672c_remove,
	.driver = {
		.name = "panel-novatek-nt36672c",
		.of_match_table = nt36672c_of_match,
	},
};
module_mipi_dsi_driver(nt36672c_driver);

MODULE_DESCRIPTION("DRM driver for Novatek NT36672C DSC video mode panels");
MODULE_LICENSE("GPL");
