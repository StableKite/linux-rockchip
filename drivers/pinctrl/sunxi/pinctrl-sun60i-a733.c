// SPDX-License-Identifier: GPL-2.0
/*
 * Allwinner A733 PIO and R-PIO pin controllers.
 *
 * Copyright (C) 2025 Arm Ltd.
 */

#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/platform_device.h>

#include "pinctrl-sunxi.h"

struct a733_pinctrl_data {
	struct sunxi_pinctrl_desc desc;
	u8 pins[SUNXI_PINCTRL_MAX_BANKS];
	u8 irq_muxes[SUNXI_PINCTRL_MAX_BANKS];
};

static const unsigned int a733_irq_bank_map[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };

static const struct a733_pinctrl_data a733_pio = {
	.desc = {
		.irq_banks = ARRAY_SIZE(a733_irq_bank_map),
		.irq_bank_map = a733_irq_bank_map,
		.io_bias_cfg_variant = BIAS_VOLTAGE_PIO_POW_MODE_SEL_2BIT,
		.reg_layout = SUNXI_PINCTRL_REG_LAYOUT_NCAT3,
	},
	/* PA, PB, PC, PD, PE, PF, PG, PH, PI, PJ, PK */
	.pins = { 0, 11, 17, 24, 16, 7, 15, 20, 17, 28, 26 },
	.irq_muxes = { 0, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14 },
};

static const struct a733_pinctrl_data a733_r_pio = {
	.desc = {
		.pin_base = PL_BASE,
		.irq_banks = 2,
		.io_bias_cfg_variant = BIAS_VOLTAGE_PIO_POW_MODE_SEL_2BIT,
		.reg_layout = SUNXI_PINCTRL_REG_LAYOUT_NCAT2,
	},
	.pins = { 14, 6 },
	.irq_muxes = { 14, 14 },
};

static int a733_pinctrl_probe(struct platform_device *pdev)
{
	const struct a733_pinctrl_data *data = of_device_get_match_data(&pdev->dev);

	return sunxi_pinctrl_dt_table_init(pdev, data->pins, data->irq_muxes,
					 &data->desc);
}

static const struct of_device_id a733_pinctrl_match[] = {
	{ .compatible = "allwinner,sun60i-a733-pinctrl", .data = &a733_pio },
	{ .compatible = "allwinner,sun60i-a733-r-pinctrl", .data = &a733_r_pio },
	{ }
};
MODULE_DEVICE_TABLE(of, a733_pinctrl_match);

static struct platform_driver a733_pinctrl_driver = {
	.probe = a733_pinctrl_probe,
	.driver = {
		.name = "sun60i-a733-pinctrl",
		.of_match_table = a733_pinctrl_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(a733_pinctrl_driver);
