// SPDX-License-Identifier: GPL-2.0-only
/*
 * H616/H618 composite encoder, DAC0.
 * PAL/NTSC register programming derives from the Allwinner disp2 TVE driver.
 * Copyright (C) 2015 Allwinnertech, z.q <zengqi@allwinnertech.com>
 */

#include <asm/unaligned.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_of.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include "sun4i_crtc.h"
#include "sunxi_engine.h"

#define TVE_RATE		216000000
#define TVE_PIXEL_RATE_KHZ	27000
#define TVE_CTL			0x000
#define TVE_CTL_CLOCK		BIT(31)
#define TVE_CTL_ENABLE		BIT(0)
#define TVE_DAC_TYPES		0x008
#define TVE_DAC0_CVBS		0
#define TVE_DAC1_UNUSED		GENMASK(9, 7)
#define TVE_DAC2_UNUSED		GENMASK(12, 10)
#define TVE_DAC3_UNUSED		GENMASK(15, 13)

#define TVE_TOP_DAC0_MAP	0x020
#define TVE_TOP_DAC0_CFG0	0x028
#define TVE_TOP_DAC0_CFG1	0x02c
#define TVE_TOP_DAC0_CFG2	0x030
#define TVE_TOP_DAC0_CAL	GENMASK(25, 16)
#define TVE_TOP_DAC0_INVERT	BIT(31)
#define TVE_TOP_DAC0_ENABLE	BIT(0)
#define TVE_DAC_DEFAULT_CAL	625

struct sun50i_tve {
	struct drm_connector connector;
	struct drm_encoder encoder;
	struct regmap *top;
	struct regmap *encoder_regs;
	struct clk_bulk_data clocks[3];
	struct reset_control_bulk_data resets[2];
	u16 calibration;
};

/* TVE receives progressive pixel timings and generates the analog fields. */
static const struct reg_sequence sun50i_tve_pal[] = {
	{ 0x004, 0x07060001 },
	{ 0x00c, 0x02004000 },
	{ 0x010, 0x2a098acb },
	{ 0x014, 0x008a0018 },
	{ 0x018, 0x00000016 },
	{ 0x01c, 0x00160271 },
	{ 0x020, 0x00fc00fc },
	{ 0x100, 0x00000000 },
	{ 0x104, 0x00000001 },
	{ 0x108, 0x00000005 },
	{ 0x10c, 0x00002929 },
	{ 0x110, 0x00000000 },
	{ 0x114, 0x0016447e },
	{ 0x118, 0x0000a8a8 },
	{ 0x11c, 0x001000fc },
	{ 0x124, 0x000005a0 },
	{ 0x128, 0x00010000 },
	{ 0x12c, 0x00000101 },
	{ 0x130, 0x200f000c },
	{ 0x134, 0x00000000 },
	{ 0x138, 0x00000000 },
	{ 0x13c, 0x00000000 },
	{ 0x3a0, 0x00030001 },
	{ 0x0f8, 0x00000200 },
	{ 0x120, 0x01e80320 },
	{ 0x380, 0x00000000 },
	{ 0x004, 0x07070001 },
	{ 0x000, 0x00300000 },
	{ 0x130, 0x2005000a },
	{ 0x014, 0x00820020 },
	{ 0x130, 0x20050013 },
	{ 0x380, 0x00000300 },
};

static const struct reg_sequence sun50i_tve_ntsc[] = {
	{ 0x004, 0x07060000 },
	{ 0x00c, 0x02004000 },
	{ 0x010, 0x21f07c1f },
	{ 0x014, 0x00760020 },
	{ 0x018, 0x00000016 },
	{ 0x01c, 0x0016020d },
	{ 0x020, 0x00f000f0 },
	{ 0x100, 0x00000001 },
	{ 0x104, 0x00000000 },
	{ 0x108, 0x00000002 },
	{ 0x10c, 0x0000004f },
	{ 0x110, 0x00000000 },
	{ 0x114, 0x0016447e },
	{ 0x118, 0x0000a0a0 },
	{ 0x11c, 0x001000f0 },
	{ 0x124, 0x000005a0 },
	{ 0x128, 0x00000000 },
	{ 0x12c, 0x00000101 },
	{ 0x130, 0x200f000c },
	{ 0x134, 0x00000000 },
	{ 0x138, 0x00000000 },
	{ 0x13c, 0x00000001 },
	{ 0x0f8, 0x00000200 },
	{ 0x120, 0x01e80320 },
	{ 0x380, 0x00000000 },
	{ 0x004, 0x07070000 },
	{ 0x000, 0x00300000 },
	{ 0x130, 0x20050368 },
	{ 0x130, 0x20050364 },
	{ 0x380, 0x00000300 },
};

struct sun50i_tve_standard {
	struct drm_display_mode mode;
	const struct reg_sequence *seq;
	unsigned int count;
};

static const struct sun50i_tve_standard sun50i_tve_standards[] = {
	{
		.mode = {
			DRM_MODE("720x576", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
				 TVE_PIXEL_RATE_KHZ, 720, 732, 796, 864, 0,
				 576, 581, 586, 625, 0,
				 DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC),
		},
		.seq = sun50i_tve_pal,
		.count = ARRAY_SIZE(sun50i_tve_pal),
	}, {
		.mode = {
			DRM_MODE("720x480", DRM_MODE_TYPE_DRIVER,
				 TVE_PIXEL_RATE_KHZ, 720, 736, 798, 858, 0,
				 480, 489, 495, 525, 0,
				 DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC),
		},
		.seq = sun50i_tve_ntsc,
		.count = ARRAY_SIZE(sun50i_tve_ntsc),
	},
};

static const struct sun50i_tve_standard *
sun50i_tve_find_standard(const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sun50i_tve_standards); i++) {
		const struct sun50i_tve_standard *standard = &sun50i_tve_standards[i];

		if (drm_mode_match(mode, &standard->mode, DRM_MODE_MATCH_TIMINGS |
				   DRM_MODE_MATCH_CLOCK | DRM_MODE_MATCH_FLAGS))
			return standard;
	}

	return NULL;
}

static void sun50i_tve_disable_hw(void *data)
{
	struct sun50i_tve *tve = data;

	regmap_clear_bits(tve->top, TVE_TOP_DAC0_CFG0, TVE_TOP_DAC0_ENABLE);
	regmap_clear_bits(tve->encoder_regs, TVE_CTL, TVE_CTL_ENABLE);
	regmap_clear_bits(tve->encoder_regs, TVE_CTL, TVE_CTL_CLOCK);
}

static void sun50i_tve_disable(struct drm_encoder *encoder,
			       struct drm_atomic_state *state)
{
	struct sun4i_crtc *crtc = drm_crtc_to_sun4i_crtc(encoder->crtc);

	sun50i_tve_disable_hw(container_of(encoder, struct sun50i_tve, encoder));
	sunxi_engine_disable_color_correction(crtc->engine);
}

static void sun50i_tve_enable(struct drm_encoder *encoder,
			      struct drm_atomic_state *state)
{
	struct sun50i_tve *tve = container_of(encoder, struct sun50i_tve, encoder);
	struct sun4i_crtc *crtc = drm_crtc_to_sun4i_crtc(encoder->crtc);
	const struct drm_crtc_state *crtc_state;
	const struct sun50i_tve_standard *standard;
	u32 cal;

	crtc_state = drm_atomic_get_new_crtc_state(state, encoder->crtc);
	standard = sun50i_tve_find_standard(&crtc_state->adjusted_mode);
	if (WARN_ON(!standard))
		return;

	/* Keep the output off until both the clock and the standard are set. */
	sun50i_tve_disable_hw(tve);
	regmap_write(tve->top, TVE_TOP_DAC0_MAP, 1);
	regmap_write(tve->top, TVE_TOP_DAC0_CFG1, 0x023a);
	regmap_write(tve->top, TVE_TOP_DAC0_CFG2, 0x0010);
	cal = FIELD_PREP(TVE_TOP_DAC0_CAL, tve->calibration);
	regmap_write(tve->top, TVE_TOP_DAC0_CFG0, TVE_TOP_DAC0_INVERT |
		     cal | 0x4200);
	regmap_write(tve->encoder_regs, TVE_DAC_TYPES, TVE_DAC0_CVBS |
		     TVE_DAC1_UNUSED | TVE_DAC2_UNUSED | TVE_DAC3_UNUSED);
	regmap_multi_reg_write(tve->encoder_regs, standard->seq, standard->count);
	sunxi_engine_apply_color_correction(crtc->engine);
	regmap_set_bits(tve->top, TVE_TOP_DAC0_CFG0, TVE_TOP_DAC0_ENABLE);
	regmap_set_bits(tve->encoder_regs, TVE_CTL, TVE_CTL_CLOCK);
	regmap_set_bits(tve->encoder_regs, TVE_CTL, TVE_CTL_ENABLE);
}

static int sun50i_tve_atomic_check(struct drm_encoder *encoder,
				  struct drm_crtc_state *crtc_state,
				  struct drm_connector_state *connector_state)
{
	struct sun4i_crtc *crtc = drm_crtc_to_sun4i_crtc(crtc_state->crtc);

	if (!crtc->engine->ops->apply_color_correction)
		return -EINVAL;

	return sun50i_tve_find_standard(&crtc_state->adjusted_mode) ? 0 : -EINVAL;
}

static const struct drm_encoder_helper_funcs sun50i_tve_encoder_helpers = {
	.atomic_check = sun50i_tve_atomic_check,
	.atomic_enable = sun50i_tve_enable,
	.atomic_disable = sun50i_tve_disable,
};

static int sun50i_tve_get_modes(struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sun50i_tve_standards); i++) {
		mode = drm_mode_duplicate(connector->dev, &sun50i_tve_standards[i].mode);
		if (!mode)
			break;
		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_connector_helper_funcs sun50i_tve_connector_helpers = {
	.get_modes = sun50i_tve_get_modes,
};

static const struct drm_connector_funcs sun50i_tve_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct regmap_config sun50i_tve_encoder_map = {
	.name = "encoder",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x3a0,
};

static const struct regmap_config sun50i_tve_top_map = {
	.name = "top",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = TVE_TOP_DAC0_CFG2,
};

static int sun50i_tve_read_calibration(struct device *dev, u16 *calibration)
{
	struct nvmem_cell *cell;
	size_t len;
	u8 *buf;
	int ret = 0;

	cell = devm_nvmem_cell_get(dev, "calibration");
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len < sizeof(u32)) {
		ret = -EINVAL;
	} else {
		u16 val = get_unaligned_le16(buf + 2) & FIELD_MAX(TVE_TOP_DAC0_CAL);

		*calibration = val ? val : TVE_DAC_DEFAULT_CAL;
	}

	kfree(buf);
	return ret;
}

static void sun50i_tve_release_rate(void *data)
{
	clk_rate_exclusive_put(data);
}

static void sun50i_tve_disable_clocks(void *data)
{
	struct sun50i_tve *tve = data;

	clk_bulk_disable_unprepare(ARRAY_SIZE(tve->clocks), tve->clocks);
}

static void sun50i_tve_assert_resets(void *data)
{
	struct sun50i_tve *tve = data;

	reset_control_bulk_assert(ARRAY_SIZE(tve->resets), tve->resets);
}

static int sun50i_tve_bind(struct device *dev, struct device *master, void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm = data;
	struct sun50i_tve *tve;
	void __iomem *regs;
	u32 crtcs;
	int ret;

	crtcs = drm_of_find_possible_crtcs(drm, dev->of_node);
	if (!crtcs)
		return -EPROBE_DEFER;

	tve = drmm_kzalloc(drm, sizeof(*tve), GFP_KERNEL);
	if (!tve)
		return -ENOMEM;

	regs = devm_platform_ioremap_resource_byname(pdev, "top");
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	tve->top = devm_regmap_init_mmio(dev, regs, &sun50i_tve_top_map);
	if (IS_ERR(tve->top))
		return PTR_ERR(tve->top);

	regs = devm_platform_ioremap_resource_byname(pdev, "encoder");
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	tve->encoder_regs = devm_regmap_init_mmio(dev, regs, &sun50i_tve_encoder_map);
	if (IS_ERR(tve->encoder_regs))
		return PTR_ERR(tve->encoder_regs);

	ret = sun50i_tve_read_calibration(dev, &tve->calibration);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read CVBS DAC calibration\n");

	tve->clocks[0].id = "top";
	tve->clocks[1].id = "bus";
	tve->clocks[2].id = "mod";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(tve->clocks), tve->clocks);
	if (ret)
		return ret;

	tve->resets[0].id = "top";
	tve->resets[1].id = "encoder";
	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(tve->resets), tve->resets);
	if (ret)
		return ret;

	ret = clk_set_rate_exclusive(tve->clocks[2].clk, TVE_RATE);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot lock the TVE clock rate\n");
	ret = devm_add_action_or_reset(dev, sun50i_tve_release_rate, tve->clocks[2].clk);
	if (ret)
		return ret;
	if (clk_get_rate(tve->clocks[2].clk) != TVE_RATE)
		return dev_err_probe(dev, -EINVAL, "TVE requires a 216 MHz clock\n");

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(tve->clocks), tve->clocks);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, sun50i_tve_disable_clocks, tve);
	if (ret)
		return ret;

	ret = reset_control_bulk_deassert(ARRAY_SIZE(tve->resets), tve->resets);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, sun50i_tve_assert_resets, tve);
	if (ret)
		return ret;

	sun50i_tve_disable_hw(tve);
	ret = devm_add_action_or_reset(dev, sun50i_tve_disable_hw, tve);
	if (ret)
		return ret;

	ret = drm_simple_encoder_init(drm, &tve->encoder, DRM_MODE_ENCODER_TVDAC);
	if (ret)
		return ret;
	tve->encoder.possible_crtcs = crtcs;
	drm_encoder_helper_add(&tve->encoder, &sun50i_tve_encoder_helpers);

	ret = drm_connector_init(drm, &tve->connector, &sun50i_tve_connector_funcs,
				 DRM_MODE_CONNECTOR_Composite);
	if (ret)
		return ret;
	drm_connector_helper_add(&tve->connector, &sun50i_tve_connector_helpers);
	return drm_connector_attach_encoder(&tve->connector, &tve->encoder);
}

/* The DRM master releases the KMS objects, and component devres shuts down TVE. */
static const struct component_ops sun50i_tve_ops = {
	.bind = sun50i_tve_bind,
};

static int sun50i_tve_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &sun50i_tve_ops);
}

static int sun50i_tve_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &sun50i_tve_ops);
	return 0;
}

static const struct of_device_id sun50i_tve_match[] = {
	{ .compatible = "allwinner,sun50i-h616-tv-encoder" },
	{ }
};
MODULE_DEVICE_TABLE(of, sun50i_tve_match);

static struct platform_driver sun50i_tve_driver = {
	.probe = sun50i_tve_probe,
	.remove = sun50i_tve_remove,
	.driver = {
		.name = "sun50i-h616-tve",
		.of_match_table = sun50i_tve_match,
	},
};
module_platform_driver(sun50i_tve_driver);

MODULE_DESCRIPTION("Allwinner H616/H618 composite TV encoder");
MODULE_LICENSE("GPL");
