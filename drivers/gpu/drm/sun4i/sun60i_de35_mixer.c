// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Allwinner A733 DE3.5 mixer and scanout channels.
 * Register topology based on the A733 DE3.5 RFC and Allwinner BSP.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/of_address.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_managed.h>

#include "sun4i_drv.h"
#include "sun60i_de35_mixer.h"
#include "sun60i_de35_rcq.h"
#include "sun8i_mixer.h"
#include "sun8i_ui_layer.h"
#include "sun8i_vi_layer.h"

#define DE35_TOP_OFFSET		0x8000
#define DE35_DISPLAY_OFFSET	0x280000
#define DE35_PLANES_OFFSET	0x100000

#define DE35_TOP_RESET		0x000
#define DE35_TOP_CLOCK		0x004
#define DE35_TOP_MBUS_CLOCK	0x008
#define DE35_TOP_DE2TCON_MUX	0x010
#define DE35_TOP_VCH2CORE_MUX	0x028
#define DE35_TOP_UCH2CORE_MUX	0x02c
#define DE35_TOP_PORT2CHN_MUX	0x030
#define DE35_TOP_BUF_DEPTH	0x050
#define DE35_TOP_GLB_CTL	0x100
#define DE35_TOP_OUT_SIZE	0x108
#define DE35_TOP_AUTO_CLK	0x10c

#define DE35_BLEND		0x1000
#define DE35_MAX_DIMENSION	8192
#define DE35_VI_TOP_HADDR(base)	((base) + 0xd0)

struct de35_channel {
	u32 offset;
	u8 mux;
	bool video;
};

static const struct de35_channel de35_channels[] = {
	{ 0x001000,  0, true },
	{ 0x0c1000,  8, false },
	{ 0x0e1000,  9, false },
	{ 0x021000,  1, true },
	{ 0x041000,  2, true },
	{ 0x101000, 10, false },
};

struct sun60i_de35;

struct de35_plane {
	struct drm_plane base;
	struct sun60i_de35 *de;
	unsigned int index;
};

struct de35_scanout {
	struct drm_framebuffer *staged;
	u32 blend_size;
	u32 blend_coord;
	u8 zpos;
	bool premultiplied;
};

struct sun60i_de35 {
	struct sunxi_engine engine;
	struct device *dev;
	struct drm_device *drm;
	resource_size_t dma_base;
	struct regmap *top;
	struct regmap *channels;
	struct reset_control *resets[2];
	struct clk_bulk_data clocks[4];
	struct sun60i_de35_rcq_queue *queue;
	struct de35_scanout scanout[ARRAY_SIZE(de35_channels)];
	struct drm_framebuffer *active[ARRAY_SIZE(de35_channels)];
	struct drm_framebuffer *queued[ARRAY_SIZE(de35_channels)];
	u32 out_size;
	bool set_out_size;
	bool has_queued;
	bool stopped;
};

static const struct sun60i_de35_rcq_block_desc de35_display_blocks[] = {
	{ 0x1000, 0x60 },
	{ 0x1080, 0x80 },
};

static const struct sun60i_de35_rcq_block_desc de35_plane_blocks[] = {
	{ 0x001000, 0x100 }, { 0x001800, 0x80 },
	{ 0x021000, 0x100 }, { 0x021800, 0x80 },
	{ 0x041000, 0x100 }, { 0x041800, 0x80 },
	{ 0x0c1000, 0x90 },
	{ 0x0e1000, 0x90 },
	{ 0x101000, 0x90 },
};

static const u32 de35_formats[] = {
	DRM_FORMAT_ARGB8888, DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XRGB8888, DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGB565, DRM_FORMAT_BGR565,
	DRM_FORMAT_ARGB2101010, DRM_FORMAT_ABGR2101010,
};

static const u64 de35_modifiers[] = { DRM_FORMAT_MOD_LINEAR, DRM_FORMAT_MOD_INVALID };

static inline struct sun60i_de35 *engine_to_de35(struct sunxi_engine *engine)
{
	return container_of(engine, struct sun60i_de35, engine);
}

static inline struct de35_plane *to_de35_plane(struct drm_plane *plane)
{
	return container_of(plane, struct de35_plane, base);
}

static void de35_set_framebuffer(struct drm_framebuffer **slot, struct drm_framebuffer *fb)
{
	if (fb == *slot)
		return;
	if (fb)
		drm_framebuffer_get(fb);
	if (*slot)
		drm_framebuffer_put(*slot);
	*slot = fb;
}

static int de35_plane_check(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct drm_plane_state *next = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	struct drm_gem_dma_object *gem;
	u64 first, last;
	unsigned int width, height, cpp;
	u32 format;
	int ret;

	if (!next->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, next->crtc);
	if (!crtc_state)
		return -EINVAL;
	ret = drm_atomic_helper_check_plane_state(next, crtc_state, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, true, true);
	if (ret || !next->visible)
		return ret;

	if ((next->src.x1 | next->src.y1 | next->src.x2 | next->src.y2) & 0xffff)
		return -EINVAL;

	width = drm_rect_width(&next->src) >> 16;
	height = drm_rect_height(&next->src) >> 16;
	if (!width || !height || width > DE35_MAX_DIMENSION || height > DE35_MAX_DIMENSION)
		return -EINVAL;

	ret = sun8i_mixer_drm_format_to_hw(next->fb->format->format, &format);
	if (ret)
		return ret;

	gem = drm_fb_dma_get_gem_obj(next->fb, 0);
	if (!gem)
		return -EINVAL;

	cpp = next->fb->format->cpp[0];
	first = (u64)next->fb->offsets[0] + (u64)(next->src.y1 >> 16) * next->fb->pitches[0] +
		(u64)(next->src.x1 >> 16) * cpp;
	last = first + (u64)(height - 1) * next->fb->pitches[0] + (u64)width * cpp - 1;
	if (last >= gem->base.size || gem->dma_addr > DMA_BIT_MASK(40) ||
	    last > DMA_BIT_MASK(40) - gem->dma_addr)
		return -ERANGE;

	return 0;
}

static void de35_program_plane(struct de35_plane *plane, struct drm_plane_state *state)
{
	struct sun60i_de35 *de = plane->de;
	unsigned int index = plane->index;
	struct de35_scanout *scanout = &de->scanout[index];
	const struct de35_channel *channel = &de35_channels[index];
	struct regmap *regs = de->channels;
	struct drm_framebuffer *fb = state->fb;
	u32 offset = channel->offset;
	u32 format, color, size, pitch, high;
	dma_addr_t addr;

	if (WARN_ON_ONCE(sun8i_mixer_drm_format_to_hw(fb->format->format, &format)))
		return;
	color = (format << SUN8I_MIXER_CHAN_UI_LAYER_ATTR_FBFMT_OFFSET) |
		SUN8I_MIXER_CHAN_UI_LAYER_ATTR_ALPHA(state->alpha >> 8) |
		SUN8I_MIXER_CHAN_UI_LAYER_ATTR_EN;
	color |= (state->alpha == DRM_BLEND_ALPHA_OPAQUE) ?
		 SUN8I_MIXER_CHAN_UI_LAYER_ATTR_ALPHA_MODE_PIXEL :
		 SUN8I_MIXER_CHAN_UI_LAYER_ATTR_ALPHA_MODE_COMBINED;

	size = SUN8I_MIXER_SIZE(drm_rect_width(&state->src) >> 16,
			       drm_rect_height(&state->src) >> 16);
	pitch = fb->pitches[0];
	addr = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0] +
	       (u64)(state->src.y1 >> 16) * pitch + (u64)(state->src.x1 >> 16) * fb->format->cpp[0];
	high = upper_32_bits(addr);

	if (channel->video) {
		regmap_write(regs, SUN8I_MIXER_CHAN_VI_LAYER_ATTR(offset, 0),
			     color | SUN8I_MIXER_CHAN_VI_LAYER_ATTR_RGB_MODE);
		regmap_write(regs, SUN8I_MIXER_CHAN_VI_LAYER_SIZE(offset, 0), size);
		regmap_write(regs, SUN8I_MIXER_CHAN_VI_OVL_SIZE(offset), size);
		regmap_write(regs, SUN8I_MIXER_CHAN_VI_LAYER_PITCH(offset, 0, 0), pitch);
		regmap_write(regs, SUN8I_MIXER_CHAN_VI_LAYER_TOP_LADDR(offset, 0, 0), lower_32_bits(addr));
		regmap_write(regs, DE35_VI_TOP_HADDR(offset), high);
	} else {
		regmap_write(regs, SUN8I_MIXER_CHAN_UI_LAYER_ATTR(offset, 0), color);
		regmap_write(regs, SUN8I_MIXER_CHAN_UI_LAYER_SIZE(offset, 0), size);
		regmap_write(regs, SUN8I_MIXER_CHAN_UI_OVL_SIZE(offset), size);
		regmap_write(regs, SUN8I_MIXER_CHAN_UI_LAYER_PITCH(offset, 0), pitch);
		regmap_write(regs, SUN8I_MIXER_CHAN_UI_LAYER_TOP_LADDR(offset, 0), lower_32_bits(addr));
		regmap_write(regs, SUN8I_MIXER_CHAN_UI_TOP_HADDR(offset), high);
	}

	scanout->blend_size = SUN8I_MIXER_SIZE(drm_rect_width(&state->dst), drm_rect_height(&state->dst));
	scanout->blend_coord = SUN8I_MIXER_COORD(state->dst.x1, state->dst.y1);
	scanout->zpos = state->normalized_zpos;
	scanout->premultiplied = state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI;
	de35_set_framebuffer(&scanout->staged, fb);
}

static void de35_disable_plane(struct de35_plane *plane)
{
	struct sun60i_de35 *de = plane->de;
	const struct de35_channel *channel = &de35_channels[plane->index];
	u32 offset = channel->offset;
	u32 attr = channel->video ? SUN8I_MIXER_CHAN_VI_LAYER_ATTR(offset, 0) :
				      SUN8I_MIXER_CHAN_UI_LAYER_ATTR(offset, 0);

	regmap_write(de->channels, attr, 0);
	de35_set_framebuffer(&de->scanout[plane->index].staged, NULL);
}

static void de35_plane_update(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct de35_plane *layer = to_de35_plane(plane);
	struct drm_plane_state *next = drm_atomic_get_new_plane_state(state, plane);

	if (next->visible)
		de35_program_plane(layer, next);
	else
		de35_disable_plane(layer);
}

static void de35_plane_disable(struct drm_plane *plane, struct drm_atomic_state *state)
{
	de35_disable_plane(to_de35_plane(plane));
}

static void de35_plane_destroy(struct drm_plane *plane)
{
	drm_plane_cleanup(plane);
	kfree(to_de35_plane(plane));
}

static const struct drm_plane_helper_funcs de35_plane_helpers = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = de35_plane_check,
	.atomic_disable = de35_plane_disable,
	.atomic_update = de35_plane_update,
};

static const struct drm_plane_funcs de35_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = de35_plane_destroy,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static struct drm_plane **de35_layers_init(struct drm_device *drm, struct sunxi_engine *engine)
{
	struct sun60i_de35 *de = engine_to_de35(engine);
	struct drm_plane **planes;
	unsigned int i;
	int ret;

	planes = devm_kcalloc(de->dev, ARRAY_SIZE(de35_channels) + 1, sizeof(*planes), GFP_KERNEL);
	if (!planes)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < ARRAY_SIZE(de35_channels); i++) {
		enum drm_plane_type type = i == 1 ? DRM_PLANE_TYPE_PRIMARY : DRM_PLANE_TYPE_OVERLAY;
		struct de35_plane *layer;
		struct drm_plane *plane;
		unsigned int zpos = i < 2 ? 1 - i : i;

		layer = kzalloc(sizeof(*layer), GFP_KERNEL);
		if (!layer)
			return ERR_PTR(-ENOMEM);
		layer->de = de;
		layer->index = i;
		plane = &layer->base;
		ret = drm_universal_plane_init(drm, plane, 0, &de35_plane_funcs,
					       de35_formats, ARRAY_SIZE(de35_formats), de35_modifiers,
					       type, "de35-plane-%u", i);
		if (ret) {
			kfree(layer);
			return ERR_PTR(ret);
		}

		drm_plane_helper_add(plane, &de35_plane_helpers);
		ret = drm_plane_create_alpha_property(plane);
		if (ret)
			return ERR_PTR(ret);
		ret = drm_plane_create_blend_mode_property(plane, BIT(DRM_MODE_BLEND_PREMULTI) |
							  BIT(DRM_MODE_BLEND_COVERAGE));
		if (ret)
			return ERR_PTR(ret);
		ret = drm_plane_create_zpos_property(plane, zpos, 0, ARRAY_SIZE(de35_channels) - 1);
		if (ret)
			return ERR_PTR(ret);
		planes[i] = plane;
	}

	return planes;
}

static void de35_program_blender(struct sun60i_de35 *de)
{
	struct regmap *regs = de->engine.regs;
	u32 premultiply = 0, routes = 0, enable = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(de35_channels); i++) {
		struct de35_scanout *plane = &de->scanout[i];
		u8 slot = plane->zpos;

		if (!plane->staged)
			continue;

		enable |= SUN8I_MIXER_BLEND_PIPE_CTL_EN(slot);
		routes |= i << SUN8I_MIXER_BLEND_ROUTE_PIPE_SHIFT(slot);
		if (plane->premultiplied)
			premultiply |= BIT(slot);
		regmap_write(regs, SUN8I_MIXER_BLEND_ATTR_INSIZE(DE35_BLEND, slot), plane->blend_size);
		regmap_write(regs, SUN8I_MIXER_BLEND_ATTR_COORD(DE35_BLEND, slot), plane->blend_coord);
	}

	regmap_write(regs, SUN8I_MIXER_BLEND_BKCOLOR(DE35_BLEND), SUN8I_MIXER_BLEND_COLOR_BLACK);
	regmap_write(regs, SUN8I_MIXER_BLEND_ROUTE(DE35_BLEND), routes);
	regmap_write(regs, SUN8I_MIXER_BLEND_PREMULTIPLY(DE35_BLEND), premultiply);
	regmap_write(regs, SUN8I_MIXER_BLEND_PIPE_CTL(DE35_BLEND), enable);
	for (i = 0; i < ARRAY_SIZE(de35_channels) - 1; i++)
		regmap_write(regs, SUN8I_MIXER_BLEND_MODE(DE35_BLEND, i), SUN8I_MIXER_BLEND_MODE_DEF);
}

static int de35_finish_scanout(struct sun60i_de35 *de)
{
	unsigned int i;
	int ret;

	if (!de->has_queued)
		return 0;

	ret = sun60i_de35_rcq_drain(de->queue);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(de35_channels); i++) {
		de35_set_framebuffer(&de->active[i], de->queued[i]);
		de35_set_framebuffer(&de->queued[i], NULL);
	}
	de->has_queued = false;
	return 0;
}

static void de35_commit(struct sunxi_engine *engine)
{
	struct sun60i_de35 *de = engine_to_de35(engine);
	unsigned int i;
	int ret;

	ret = de35_finish_scanout(de);
	if (ret)
		goto report;

	if (de->set_out_size) {
		ret = regmap_write(de->top, DE35_TOP_OUT_SIZE, de->out_size);
		if (ret)
			goto report;
		de->set_out_size = false;
	}

	de35_program_blender(de);
	ret = sun60i_de35_rcq_commit(de->queue);
	if (sun60i_de35_rcq_pending(de->queue)) {
		for (i = 0; i < ARRAY_SIZE(de35_channels); i++)
			de35_set_framebuffer(&de->queued[i], de->scanout[i].staged);
		de->has_queued = true;
	}

	/*
	 * The common RPM commit tail enables TCON before committing planes.
	 * Wait for the register fetch before handing the flip event to TCON.
	 */
	if (!ret)
		ret = de35_finish_scanout(de);

report:
	if (ret)
		dev_err_ratelimited(de->dev, "DE3.5 register queue failed: %d\n", ret);
}

static void de35_mode_set(struct sunxi_engine *engine, const struct drm_display_mode *mode)
{
	struct sun60i_de35 *de = engine_to_de35(engine);
	u32 size = SUN8I_MIXER_SIZE(mode->hdisplay, mode->vdisplay);
	u32 interlaced = mode->flags & DRM_MODE_FLAG_INTERLACE ?
			 SUN8I_MIXER_BLEND_OUTCTL_INTERLACED : 0;

	de->out_size = size;
	de->set_out_size = true;
	regmap_write(engine->regs, SUN8I_MIXER_BLEND_OUTSIZE(DE35_BLEND), size);
	regmap_update_bits(engine->regs, SUN8I_MIXER_BLEND_OUTCTL(DE35_BLEND),
			   SUN8I_MIXER_BLEND_OUTCTL_INTERLACED, interlaced);
}

static void de35_stop(struct sunxi_engine *engine);

static const struct sunxi_engine_ops de35_ops = {
	.flush_event = true,
	.layers_init = de35_layers_init,
	.mode_set = de35_mode_set,
	.commit = de35_commit,
	.stop = de35_stop,
};

static const struct regmap_config de35_top_regmap = {
	.name = "top",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x1fc,
};

static const struct regmap_config de35_display_regmap = {
	.name = "display",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x1fffc,
};

static const struct regmap_config de35_plane_regmap = {
	.name = "planes",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x17fffc,
};

static int de35_register_queue(struct platform_device *pdev, struct sun60i_de35 *de)
{
	struct device *dev = &pdev->dev;
	struct resource *top, *display, planes;
	struct device_node *node;
	struct sun60i_de35_rcq *display_rcq, *plane_rcq;
	void __iomem *regs;
	resource_size_t base;
	int ret;

	top = platform_get_resource_byname(pdev, IORESOURCE_MEM, "top");
	display = platform_get_resource_byname(pdev, IORESOURCE_MEM, "display");
	if (!top || !display || top->start < DE35_TOP_OFFSET ||
	    resource_size(top) < 0x200 || resource_size(display) != 0x20000)
		return -EINVAL;

	node = of_parse_phandle(dev->of_node, "allwinner,planes", 0);
	if (!node)
		return -EINVAL;
	ret = of_address_to_resource(node, 0, &planes);
	of_node_put(node);
	if (ret)
		return ret;

	base = top->start - DE35_TOP_OFFSET;
	if (display->start - base != DE35_DISPLAY_OFFSET || planes.start - base != DE35_PLANES_OFFSET ||
	    resource_size(&planes) != 0x180000)
		return -EINVAL;

	if (!devm_request_mem_region(dev, display->start, resource_size(display), dev_name(dev)) ||
	    !devm_request_mem_region(dev, planes.start, resource_size(&planes), dev_name(dev)))
		return -EBUSY;

	regs = devm_ioremap_resource(dev, top);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	de->top = devm_regmap_init_mmio(dev, regs, &de35_top_regmap);
	if (IS_ERR(de->top))
		return PTR_ERR(de->top);

	de->engine.regs = sun60i_de35_rcq_regmap_init(dev, resource_size(display), DE35_DISPLAY_OFFSET,
						    de35_display_blocks, ARRAY_SIZE(de35_display_blocks),
						    &de35_display_regmap, &display_rcq);
	if (IS_ERR(de->engine.regs))
		return PTR_ERR(de->engine.regs);

	de->channels = sun60i_de35_rcq_regmap_init(dev, resource_size(&planes), DE35_PLANES_OFFSET,
						 de35_plane_blocks, ARRAY_SIZE(de35_plane_blocks),
						 &de35_plane_regmap, &plane_rcq);
	if (IS_ERR(de->channels))
		return PTR_ERR(de->channels);

	de->queue = sun60i_de35_rcq_queue_init(dev, de->top, display_rcq, plane_rcq);
	return PTR_ERR_OR_ZERO(de->queue);
}

static void de35_init_routes(struct sun60i_de35 *de)
{
	struct device_node *top;
	u32 tcon_mux = 0x0000fff4;
	u32 ports = 0;
	unsigned int i;

	/* DE0 uses output 4 for TV0 or output 1 for LCD1 on TOP0. */
	top = of_graph_get_remote_node(de->engine.node, 1, -1);
	if (of_device_is_compatible(top, "allwinner,sun60i-a733-tcon-top0"))
		tcon_mux = 0x0000fff1;
	of_node_put(top);

	for (i = 0; i < ARRAY_SIZE(de35_channels); i++)
		ports |= de35_channels[i].mux << (4 * i);

	regmap_set_bits(de->top, DE35_TOP_RESET, BIT(0) | BIT(16));
	regmap_set_bits(de->top, DE35_TOP_CLOCK, BIT(0) | BIT(16));
	regmap_set_bits(de->top, DE35_TOP_MBUS_CLOCK, BIT(0) | BIT(4));
	regmap_write(de->top, DE35_TOP_DE2TCON_MUX, tcon_mux);
	regmap_write(de->top, DE35_TOP_VCH2CORE_MUX, 0);
	regmap_write(de->top, DE35_TOP_UCH2CORE_MUX, 0);
	regmap_write(de->top, DE35_TOP_PORT2CHN_MUX, ports);
	regmap_write(de->top, DE35_TOP_BUF_DEPTH, 0x3000);
	regmap_write(de->top, DE35_TOP_GLB_CTL, 1);
	regmap_write(de->top, DE35_TOP_AUTO_CLK, 1);
}

int sun60i_de35_bind(struct device *dev, struct drm_device *drm)
{
	struct sun4i_drv *drv = drm->dev_private;
	struct sun60i_de35 *de;
	struct resource *top;
	unsigned int i;
	int ret;

	top = platform_get_resource_byname(to_platform_device(dev), IORESOURCE_MEM, "top");
	if (!top)
		return -EINVAL;
	if (drm_dma_is_retained(top->start))
		return dev_err_probe(dev, -EIO, "DE3.5 DMA stop failed on previous unbind\n");

	de = drmm_kzalloc(drm, sizeof(*de), GFP_KERNEL);
	if (!de)
		return -ENOMEM;
	de->dev = dev;
	de->drm = drm;
	de->dma_base = top->start;
	de->engine.node = dev->of_node;
	de->engine.ops = &de35_ops;
	de->engine.id = 0;
	de->clocks[0].id = "bus";
	de->clocks[1].id = "mod";
	de->clocks[2].id = "ahb";
	de->clocks[3].id = "mbus";

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;
	ret = de35_register_queue(to_platform_device(dev), de);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(de->resets); i++) {
		de->resets[i] = devm_reset_control_get_exclusive_by_index(dev, i);
		if (IS_ERR(de->resets[i]))
			return PTR_ERR(de->resets[i]);
	}
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(de->clocks), de->clocks);
	if (ret)
		return ret;

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto disable_pm;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(de->clocks), de->clocks);
	if (ret)
		goto put_pm;
	ret = reset_control_deassert(de->resets[0]);
	if (ret)
		goto disable_clocks;

	ret = reset_control_deassert(de->resets[1]);
	if (ret) {
		reset_control_assert(de->resets[0]);
		goto disable_clocks;
	}

	de35_init_routes(de);
	list_add_tail(&de->engine.list, &drv->engine_list);
	dev_set_drvdata(dev, de);
	return 0;

disable_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(de->clocks), de->clocks);
put_pm:
	pm_runtime_put_sync(dev);
disable_pm:
	pm_runtime_disable(dev);
	return ret;
}

static int de35_assert_resets(struct sun60i_de35 *de)
{
	unsigned int i;
	int ret = 0;

	/* Try both reset lines even when one fails. */
	for (i = 0; i < ARRAY_SIZE(de->resets); i++) {
		int err = reset_control_assert(de->resets[i]);

		if (err && !ret)
			ret = err;
	}

	for (i = 0; i < ARRAY_SIZE(de->resets); i++) {
		int status = reset_control_status(de->resets[i]);

		if (status != 1 && !ret)
			ret = status < 0 ? status : -EIO;
	}

	return ret;
}

static void de35_retain_framebuffer(struct drm_framebuffer *fb)
{
	struct drm_device *drm;

	if (!fb)
		return;

	drm = fb->dev;
	drm_framebuffer_unregister_private(fb);
	mutex_lock(&drm->mode_config.fb_lock);
	list_del_init(&fb->head);
	mutex_unlock(&drm->mode_config.fb_lock);
}

static void de35_retain_dma(struct sun60i_de35 *de)
{
	unsigned int i;

	drm_dev_retain_dma(de->drm, de->dma_base);
	get_device(de->dev);
	sun60i_de35_rcq_retain_dma(de->queue);

	for (i = 0; i < ARRAY_SIZE(de35_channels); i++) {
		de35_retain_framebuffer(de->scanout[i].staged);
		de35_retain_framebuffer(de->queued[i]);
		de35_retain_framebuffer(de->active[i]);
	}
}

static void de35_stop(struct sunxi_engine *engine)
{
	struct sun60i_de35 *de = engine_to_de35(engine);
	struct device *dev = de->dev;
	unsigned int i, status;
	int drain_ret, disable_ret, reset_ret;

	if (de->stopped)
		return;
	de->stopped = true;
	drain_ret = sun60i_de35_rcq_drain(de->queue);

	/* Flush the posted disable before asserting the DE system reset. */
	disable_ret = regmap_write(de->top, DE35_TOP_GLB_CTL, 0);
	if (!disable_ret) {
		disable_ret = regmap_read(de->top, DE35_TOP_GLB_CTL, &status);
		if (!disable_ret && (status & BIT(0)))
			disable_ret = -EIO;
	}
	reset_ret = de35_assert_resets(de);
	if (drain_ret || disable_ret || reset_ret) {
		dev_err(dev, "DE3.5 stop unconfirmed: RCQ %d, disable %d, reset %d; retaining DMA until reboot\n",
			drain_ret, disable_ret, reset_ret);
		de35_retain_dma(de);
	}

	clk_bulk_disable_unprepare(ARRAY_SIZE(de->clocks), de->clocks);
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);

	if (drain_ret || disable_ret || reset_ret)
		return;

	for (i = 0; i < ARRAY_SIZE(de35_channels); i++) {
		de35_set_framebuffer(&de->scanout[i].staged, NULL);
		de35_set_framebuffer(&de->queued[i], NULL);
		de35_set_framebuffer(&de->active[i], NULL);
	}
}

void sun60i_de35_unbind(struct device *dev)
{
	struct sun60i_de35 *de = dev_get_drvdata(dev);

	de35_stop(&de->engine);
	list_del(&de->engine.list);
	dev_set_drvdata(dev, NULL);
}
