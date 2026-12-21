// SPDX-License-Identifier: GPL-2.0-only
/* Xunlong 800 x 1280 DSI LCD accessory for Orange Pi Zero 3W. */

#include <linux/component.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct zero3w_lcd {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *power;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	bool prepared;
	bool powered;
};

struct zero3w_lcd_command {
	u8 length;
	u8 delay;
	u8 data[4];
};

#define ZERO3W_LCD_WRITE(reg, val)	{ 2, 16, { reg, val } }
#define ZERO3W_LCD_PAGE(page)		{ 4, 16, { 0xff, 0x98, 0x81, page } }

/* Xunlong sun60i-a733-orangepi-zero3w.dts, 2ac08e8c7cdc. */
static const struct zero3w_lcd_command zero3w_lcd_init[] = {
#include "panel-xunlong-zero3w-lcd-init.h"
};

static const struct drm_display_mode zero3w_lcd_mode = {
	.clock = 68215,
	.hdisplay = 800,
	.hsync_start = 820,
	.hsync_end = 840,
	.htotal = 860,
	.vdisplay = 1280,
	.vsync_start = 1310,
	.vsync_end = 1314,
	.vtotal = 1322,
};

static int zero3w_lcd_power_off(struct zero3w_lcd *lcd)
{
	int ret;

	gpiod_set_value_cansleep(lcd->reset, 1);
	gpiod_set_value_cansleep(lcd->enable, 0);
	if (!lcd->powered)
		return 0;

	ret = regulator_disable(lcd->power);
	if (!ret)
		lcd->powered = false;

	return ret;
}

static int zero3w_lcd_prepare(struct drm_panel *panel)
{
	struct zero3w_lcd *lcd = container_of(panel, struct zero3w_lcd, panel);
	unsigned int i;
	int ret;

	if (lcd->prepared)
		return 0;

	if (!lcd->powered) {
		ret = regulator_enable(lcd->power);
		if (ret)
			return ret;
		lcd->powered = true;
	}
	msleep(10);
	gpiod_set_value_cansleep(lcd->enable, 1);
	msleep(20);
	gpiod_set_value_cansleep(lcd->reset, 0);
	msleep(20);

	for (i = 0; i < ARRAY_SIZE(zero3w_lcd_init); i++) {
		const struct zero3w_lcd_command *command = &zero3w_lcd_init[i];

		ret = mipi_dsi_dcs_write_buffer(lcd->dsi, command->data, command->length);
		if (ret < 0) {
			dev_err(panel->dev, "LCD command %u failed: %d\n", i, ret);
			if (zero3w_lcd_power_off(lcd))
				dev_err(panel->dev, "Cannot release LCD power after failed startup\n");
			return ret;
		}
		msleep(command->delay);
	}

	lcd->prepared = true;
	return 0;
}

static int zero3w_lcd_unprepare(struct drm_panel *panel)
{
	struct zero3w_lcd *lcd = container_of(panel, struct zero3w_lcd, panel);
	int ret;

	if (lcd->prepared) {
		ret = mipi_dsi_dcs_set_display_off(lcd->dsi);
		if (ret < 0)
			dev_warn(panel->dev, "LCD display-off failed: %d\n", ret);
		ret = mipi_dsi_dcs_enter_sleep_mode(lcd->dsi);
		if (ret < 0)
			dev_warn(panel->dev, "LCD sleep-in failed: %d\n", ret);
		msleep(120);
		lcd->prepared = false;
	}

	return zero3w_lcd_power_off(lcd);
}

static int zero3w_lcd_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &zero3w_lcd_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);
	return 1;
}

static const struct drm_panel_funcs zero3w_lcd_funcs = {
	.prepare = zero3w_lcd_prepare,
	.unprepare = zero3w_lcd_unprepare,
	.get_modes = zero3w_lcd_get_modes,
};

static int zero3w_lcd_bind(struct device *dev, struct device *master, void *data)
{
	/* DSI attach has already published the panel to its host. */
	return 0;
}

static const struct component_ops zero3w_lcd_component_ops = {
	.bind = zero3w_lcd_bind,
};

static int zero3w_lcd_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct zero3w_lcd *lcd;
	int ret;

	lcd = devm_kzalloc(dev, sizeof(*lcd), GFP_KERNEL);
	if (!lcd)
		return -ENOMEM;

	lcd->power = devm_regulator_get(dev, "power");
	if (IS_ERR(lcd->power))
		return dev_err_probe(dev, PTR_ERR(lcd->power), "Cannot get LCD supply\n");
	lcd->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(lcd->enable))
		return dev_err_probe(dev, PTR_ERR(lcd->enable), "Cannot get LCD enable\n");
	lcd->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(lcd->reset))
		return dev_err_probe(dev, PTR_ERR(lcd->reset), "Cannot get LCD reset\n");

	lcd->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, lcd);
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO;

	drm_panel_init(&lcd->panel, dev, &zero3w_lcd_funcs, DRM_MODE_CONNECTOR_DSI);
	ret = drm_panel_of_backlight(&lcd->panel);
	if (ret)
		return ret;

	drm_panel_add(&lcd->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		goto remove_panel;

	ret = component_add(dev, &zero3w_lcd_component_ops);
	if (!ret)
		return 0;

	mipi_dsi_detach(dsi);
remove_panel:
	drm_panel_remove(&lcd->panel);
	return ret;
}

static void zero3w_lcd_remove(struct mipi_dsi_device *dsi)
{
	struct zero3w_lcd *lcd = mipi_dsi_get_drvdata(dsi);

	/* Shut down the DRM aggregate while the panel and DSI link still exist. */
	component_del(&dsi->dev, &zero3w_lcd_component_ops);
	if (dsi->attached)
		mipi_dsi_detach(dsi);
	drm_panel_remove(&lcd->panel);
	if (zero3w_lcd_power_off(lcd))
		dev_warn(&dsi->dev, "Cannot release LCD supply\n");
}

static const struct of_device_id zero3w_lcd_of_match[] = {
	{ .compatible = "xunlong,orangepi-zero3w-lcd" },
	{ }
};
MODULE_DEVICE_TABLE(of, zero3w_lcd_of_match);

static struct mipi_dsi_driver zero3w_lcd_driver = {
	.probe = zero3w_lcd_probe,
	.remove = zero3w_lcd_remove,
	.driver = {
		.name = "panel-xunlong-zero3w-lcd",
		.of_match_table = zero3w_lcd_of_match,
	},
};
module_mipi_dsi_driver(zero3w_lcd_driver);

MODULE_DESCRIPTION("Xunlong Orange Pi Zero 3W LCD panel");
MODULE_LICENSE("GPL");
