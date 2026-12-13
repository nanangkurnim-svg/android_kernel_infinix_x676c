// SPDX-License-Identifier: GPL-2.0-only
/* Infinix X676C EDO ILI7835, command mode. No fallback power sequence. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct ili7835 {
	struct drm_panel panel;
	struct drm_display_mode mode;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset, *bias;
	const u8 *on, *off;
	int on_len, off_len;
};

/* Records: opcode, delay in ms, payload length, payload.
 * 0 = DCS packet, 1 = reset level, 2 = bias level.
 * Validate both sequences before taking control of either GPIO.
 */
static int ili7835_sequence(struct ili7835 *ctx, const u8 *p, int len, bool run)
{
	if (!p || len <= 0)
		return -EINVAL;
	while (len) {
		ssize_t ret;
		int n;

		if (len < 3)
			return -EINVAL;
		n = p[2];
		if (!n || n > len - 3 || p[0] > 2 ||
		    (p[0] && (n != 1 || p[3] > 1)))
			return -EINVAL;
		if (run) {
			if (!p[0]) {
				ret = mipi_dsi_dcs_write_buffer(ctx->dsi, p + 3, n);
				if (ret < 0)
					return ret;
			} else {
				ret = gpiod_direction_output(p[0] == 1 ? ctx->reset :
							     ctx->bias, p[3]);
				if (ret)
					return ret;
			}
			if (p[1])
				msleep(p[1]);
		}
		len -= 3 + n;
		p += 3 + n;
	}
	return 0;
}

static int ili7835_prepare(struct drm_panel *panel)
{
	struct ili7835 *ctx = container_of(panel, struct ili7835, panel);
	int ret = ili7835_sequence(ctx, ctx->on, ctx->on_len, true);

	if (ret)
		ili7835_sequence(ctx, ctx->off, ctx->off_len, true);
	return ret;
}

static int ili7835_unprepare(struct drm_panel *panel)
{
	struct ili7835 *ctx = container_of(panel, struct ili7835, panel);

	return ili7835_sequence(ctx, ctx->off, ctx->off_len, true);
}

static int ili7835_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct ili7835 *ctx = container_of(panel, struct ili7835, panel);
	struct drm_display_mode *m = drm_mode_duplicate(connector->dev, &ctx->mode);

	if (!m)
		return -ENOMEM;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = m->width_mm;
	connector->display_info.height_mm = m->height_mm;
	drm_mode_probed_add(connector, m);
	return 1;
}

static const struct drm_panel_funcs ili7835_funcs = {
	.prepare = ili7835_prepare,
	.unprepare = ili7835_unprepare,
	.get_modes = ili7835_modes,
};

static int ili7835_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct device_node *np = dev->of_node;
	struct ili7835 *ctx;
	u32 lanes;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ili7835, panel, &ili7835_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	ctx->on = of_get_property(np, "infinix,on-sequence", &ctx->on_len);
	ctx->off = of_get_property(np, "infinix,off-sequence", &ctx->off_len);
	if (ili7835_sequence(ctx, ctx->on, ctx->on_len, false) ||
	    ili7835_sequence(ctx, ctx->off, ctx->off_len, false) ||
	    of_property_read_u32(np, "dsi-lanes", &lanes) || !lanes || lanes > 4)
		return dev_err_probe(dev, -EINVAL, "missing or invalid panel data\n");
	ret = of_get_drm_panel_display_mode(np, &ctx->mode, NULL);
	if (ret)
		return ret;
	if (ctx->mode.hdisplay != 1080 || ctx->mode.vdisplay != 2400 ||
	    drm_mode_vrefresh(&ctx->mode) != 60)
		return -EINVAL;
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return PTR_ERR(ctx->reset);
	ctx->bias = devm_gpiod_get(dev, "bias", GPIOD_ASIS);
	if (IS_ERR(ctx->bias))
		return PTR_ERR(ctx->bias);
	dsi->lanes = lanes;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM;
	mipi_dsi_set_drvdata(dsi, ctx);
	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void ili7835_remove(struct mipi_dsi_device *dsi)
{
	struct ili7835 *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_disable(&ctx->panel);
	drm_panel_unprepare(&ctx->panel);
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ili7835_match[] = {
	{ .compatible = "ili7835,fhdp,dsi,cmd,edo,edo,x676b" },
	{}
};
MODULE_DEVICE_TABLE(of, ili7835_match);

static struct mipi_dsi_driver ili7835_driver = {
	.probe = ili7835_probe,
	.remove = ili7835_remove,
	.driver = {
		.name = "panel-ili7835-x676c",
		.of_match_table = ili7835_match,
	},
};
module_mipi_dsi_driver(ili7835_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Infinix X676C ILI7835 EDO command-mode panel");
