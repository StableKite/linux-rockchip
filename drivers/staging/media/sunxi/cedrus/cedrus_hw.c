// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus VPU driver
 *
 * Copyright (C) 2016 Florent Revest <florent.revest@free-electrons.com>
 * Copyright (C) 2018 Paul Kocialkowski <paul.kocialkowski@bootlin.com>
 * Copyright (C) 2018 Bootlin
 *
 * Based on the vim2m driver, that is:
 *
 * Copyright (c) 2009-2010 Samsung Electronics Co., Ltd.
 * Pawel Osciak, <pawel@osciak.com>
 * Marek Szyprowski, <m.szyprowski@samsung.com>
 */

#include <linux/platform_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/of_device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/clk.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/soc/sunxi/sun60i-iommu.h>
#include <linux/soc/sunxi/sunxi_sram.h>

#include <media/videobuf2-core.h>
#include <media/v4l2-mem2mem.h>

#include "cedrus.h"
#include "cedrus_enc.h"
#include "cedrus_hw.h"
#include "cedrus_regs.h"

int cedrus_engine_enable(struct cedrus_ctx *ctx, enum cedrus_codec codec)
{
	u32 reg = ctx->dev->ve_mode_ddr;

	/*
	 * Like the vendor library, use 128-bit and 2 MiB reconstruction
	 * writes by default. Some SoCs require a different DDR mode.
	 */
	if (!reg)
		reg = VE_MODE_REC_WR_MODE_2MB | VE_MODE_DDR_MODE_BW_128;

	switch (codec) {
	case CEDRUS_CODEC_MPEG2:
		reg |= VE_MODE_DEC_MPEG;
		break;

	/* H.264 and VP8 both use the same decoding mode bit. */
	case CEDRUS_CODEC_H264:
	case CEDRUS_CODEC_VP8:
		reg |= VE_MODE_DEC_H264;
		break;

	case CEDRUS_CODEC_H265:
		reg |= VE_MODE_DEC_H265;
		break;

	default:
		return -EINVAL;
	}

	if (ctx->src_fmt.width == 4096)
		reg |= VE_MODE_PIC_WIDTH_IS_4096;
	if (ctx->src_fmt.width > 2048)
		reg |= VE_MODE_PIC_WIDTH_MORE_2048;

	cedrus_write(ctx->dev, VE_MODE, reg);

	return 0;
}

void cedrus_engine_disable(struct cedrus_dev *dev)
{
	cedrus_write(dev, VE_MODE, VE_MODE_DISABLED);
}

void cedrus_dst_format_set(struct cedrus_dev *dev,
			   struct v4l2_pix_format *fmt)
{
	unsigned int width = fmt->width;
	unsigned int height = fmt->height;
	u32 chroma_size;
	u32 reg;

	switch (fmt->pixelformat) {
	case V4L2_PIX_FMT_NV12:
		chroma_size = ALIGN(width, 16) * ALIGN(height, 16) / 2;

		reg = VE_PRIMARY_OUT_FMT_NV12;
		cedrus_write(dev, VE_PRIMARY_OUT_FMT, reg);

		reg = chroma_size / 2;
		cedrus_write(dev, VE_PRIMARY_CHROMA_BUF_LEN, reg);

		reg = VE_PRIMARY_FB_LINE_STRIDE_LUMA(ALIGN(width, 16)) |
		      VE_PRIMARY_FB_LINE_STRIDE_CHROMA(ALIGN(width, 16) / 2);
		cedrus_write(dev, VE_PRIMARY_FB_LINE_STRIDE, reg);

		break;
	case V4L2_PIX_FMT_NV12_32L32:
	default:
		reg = VE_PRIMARY_OUT_FMT_TILED_32_NV12;
		cedrus_write(dev, VE_PRIMARY_OUT_FMT, reg);

		reg = VE_SECONDARY_OUT_FMT_TILED_32_NV12;
		cedrus_write(dev, VE_CHROMA_BUF_LEN, reg);

		break;
	}
}

static irqreturn_t cedrus_irq(int irq, void *data)
{
	struct cedrus_dev *dev = data;
	struct cedrus_ctx *ctx;
	enum vb2_buffer_state state;
	enum cedrus_irq_status status;

	/*
	 * If cancel_delayed_work returns false it means watchdog already
	 * executed and finished the job.
	 */
	if (!cancel_delayed_work(&dev->watchdog_work))
		return IRQ_HANDLED;

	ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	if (!ctx) {
		v4l2_err(&dev->v4l2_dev,
			 "Instance released before the end of transaction\n");
		return IRQ_NONE;
	}

	status = dev->dec_ops[ctx->current_codec]->irq_status(ctx);
	if (status == CEDRUS_IRQ_NONE)
		return IRQ_NONE;

	dev->dec_ops[ctx->current_codec]->irq_disable(ctx);
	dev->dec_ops[ctx->current_codec]->irq_clear(ctx);

	if (status == CEDRUS_IRQ_ERROR)
		state = VB2_BUF_STATE_ERROR;
	else
		state = VB2_BUF_STATE_DONE;

	v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx,
					 state);

	return IRQ_HANDLED;
}

static irqreturn_t cedrus_a733_irq_thread(int irq, void *data)
{
	struct cedrus_dev *dev = data;
	const struct cedrus_dec_ops *ops;
	enum cedrus_irq_status status;
	struct cedrus_ctx *ctx;
	irqreturn_t ret = IRQ_NONE;

	mutex_lock(&dev->a733_completion_lock);
	ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	if (!ctx)
		goto unlock;
	ops = dev->dec_ops[ctx->current_codec];
	status = ops->irq_status(ctx);
	if (status == CEDRUS_IRQ_NONE)
		goto unlock;
	ret = IRQ_HANDLED;
	if (!cancel_delayed_work(&dev->watchdog_work))
		goto unlock;
	ops->irq_disable(ctx);
	ops->irq_clear(ctx);

	if (status == CEDRUS_IRQ_ERROR || !sun60i_iommu_dma_ready(dev->dev)) {
		cedrus_a733_dma_retain(ctx);
		v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx, VB2_BUF_STATE_ERROR);
	} else {
		v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx, VB2_BUF_STATE_DONE);
	}
unlock:
	mutex_unlock(&dev->a733_completion_lock);
	return ret;
}

static irqreturn_t cedrus_h618_irq_thread(int irq, void *data)
{
	struct cedrus_dev *dev = data;
	const struct cedrus_dec_ops *ops;
	struct cedrus_ctx *ctx;
	enum cedrus_irq_status status;
	irqreturn_t ret = IRQ_NONE;

	mutex_lock(&dev->h618_job_lock);
	ctx = dev->h618_job;
	if (!ctx)
		goto unlock;
	if (ctx->is_encoder) {
		ret = cedrus_enc_irq(ctx);
		goto unlock;
	}

	ops = dev->dec_ops[ctx->current_codec];
	status = ops->irq_status(ctx);
	if (status == CEDRUS_IRQ_NONE)
		goto unlock;
	ret = IRQ_HANDLED;
	if (!cancel_delayed_work(&dev->watchdog_work)) {
		ops->irq_disable(ctx);
		ops->irq_clear(ctx);
		goto unlock;
	}
	dev->h618_job = NULL;
	ops->irq_disable(ctx);
	ops->irq_clear(ctx);
	v4l2_m2m_buf_done_and_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx,
		status == CEDRUS_IRQ_ERROR ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
unlock:
	mutex_unlock(&dev->h618_job_lock);
	return ret;
}

void cedrus_watchdog(struct work_struct *work)
{
	struct cedrus_dev *dev;
	struct cedrus_ctx *ctx;

	dev = container_of(to_delayed_work(work),
			   struct cedrus_dev, watchdog_work);

	if (dev->a733)
		mutex_lock(&dev->a733_completion_lock);
	if (dev->h618_encoder) {
		mutex_lock(&dev->h618_job_lock);
		ctx = dev->h618_job;
	} else {
		ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	}
	if (!ctx)
		goto unlock;

	v4l2_err(&dev->v4l2_dev, "frame processing timed out!\n");
	if (dev->h618_encoder) {
		if (ctx->is_encoder) {
			cedrus_enc_watchdog(ctx);
			goto unlock;
		}
		dev->h618_job = NULL;
		dev->dec_ops[ctx->current_codec]->irq_disable(ctx);
		dev->dec_ops[ctx->current_codec]->irq_clear(ctx);
	}
	if (dev->a733) {
		dev->dec_ops[ctx->current_codec]->irq_disable(ctx);
		dev->dec_ops[ctx->current_codec]->irq_clear(ctx);
		cedrus_a733_dma_retain(ctx);
	}
	reset_control_reset(dev->rstc);
	v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx,
					 VB2_BUF_STATE_ERROR);
unlock:
	if (dev->h618_encoder)
		mutex_unlock(&dev->h618_job_lock);
	if (dev->a733)
		mutex_unlock(&dev->a733_completion_lock);
}

static int cedrus_a733_hw_suspend(struct cedrus_dev *dev)
{
	int ret;

	if (dev->irq_enabled) {
		disable_irq(dev->irq);
		dev->irq_enabled = false;
	}

	ret = reset_control_assert(dev->rstc);
	if (ret)
		return ret;

	ret = reset_control_status(dev->rstc);
	if (ret <= 0)
		return ret ? ret : -EIO;

	clk_bulk_disable_unprepare(ARRAY_SIZE(dev->a733_clks), dev->a733_clks);
	return 0;
}

static int cedrus_a733_hw_resume(struct cedrus_dev *dev)
{
	u32 reg;
	int ret;

	ret = sunxi_sram_a733_ve_check();
	if (ret)
		return ret;

	ret = reset_control_reset(dev->rstc);
	if (ret)
		return ret;
	ret = reset_control_status(dev->rstc);
	if (ret) {
		ret = ret < 0 ? ret : -EIO;
		goto assert_reset;
	}

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(dev->a733_clks), dev->a733_clks);
	if (ret)
		goto assert_reset;

	/* Pulse VCU register mode with the clocks on, as in the A733 BSP. */
	reg = readl(dev->base + VE_A733_VCU_TOP_RESET);
	writel(reg | VE_A733_VCU_REGMODE, dev->base + VE_A733_VCU_TOP_RESET);
	reg = readl(dev->base + VE_A733_VCU_TOP_RESET);
	writel(reg & ~VE_A733_VCU_REGMODE, dev->base + VE_A733_VCU_TOP_RESET);
	readl(dev->base + VE_A733_VCU_TOP_RESET);

	dev->irq_enabled = true;
	enable_irq(dev->irq);
	return 0;

assert_reset:
	reset_control_assert(dev->rstc);
	return ret;
}

int cedrus_hw_suspend(struct device *device)
{
	struct cedrus_dev *dev = dev_get_drvdata(device);
	int ret;

	if (dev->a733)
		return cedrus_a733_hw_suspend(dev);

	if (dev->h618_encoder) {
		if (READ_ONCE(dev->h618_retained_dma))
			return -EBUSY;
		if (dev->irq_enabled)
			disable_irq(dev->irq);
		ret = reset_control_assert(dev->rstc);
		if (!ret) {
			ret = reset_control_status(dev->rstc);
			ret = ret == 1 ? 0 : ret < 0 ? ret : -EIO;
		}
		if (ret) {
			if (dev->irq_enabled)
				enable_irq(dev->irq);
			return ret;
		}
		dev->irq_enabled = false;
	}

	clk_disable_unprepare(dev->ram_clk);
	clk_disable_unprepare(dev->mod_clk);
	clk_disable_unprepare(dev->ahb_clk);

	if (!dev->h618_encoder)
		reset_control_assert(dev->rstc);

	return 0;
}

int cedrus_hw_resume(struct device *device)
{
	struct cedrus_dev *dev = dev_get_drvdata(device);
	int ret;

	if (dev->a733)
		return cedrus_a733_hw_resume(dev);

	ret = reset_control_reset(dev->rstc);
	if (ret) {
		dev_err(dev->dev, "Failed to apply reset\n");

		return ret;
	}

	ret = clk_prepare_enable(dev->ahb_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable AHB clock\n");

		goto err_rst;
	}

	ret = clk_prepare_enable(dev->mod_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable MOD clock\n");

		goto err_ahb_clk;
	}

	ret = clk_prepare_enable(dev->ram_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable RAM clock\n");

		goto err_mod_clk;
	}

	if (dev->h618_encoder) {
		dev->irq_enabled = true;
		enable_irq(dev->irq);
	}
	return 0;

err_mod_clk:
	clk_disable_unprepare(dev->mod_clk);
err_ahb_clk:
	clk_disable_unprepare(dev->ahb_clk);
err_rst:
	reset_control_assert(dev->rstc);

	return ret;
}

static int cedrus_a733_hw_init(struct cedrus_dev *dev)
{
	int ret;

	if (!IS_ENABLED(CONFIG_PM) || !dev->dev->pm_domain)
		return dev_err_probe(dev->dev, -ENODEV, "missing VE power domain\n");
	if (!sun60i_iommu_dma_ready(dev->dev))
		return dev_err_probe(dev->dev, -EPROBE_DEFER, "waiting for VE DMA translation\n");

	ret = dma_set_mask_and_coherent(dev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dev->a733_clks[0].id = "ahb-master";
	dev->a733_clks[1].id = "mbus-master";
	dev->a733_clks[2].id = "ram";
	dev->a733_clks[3].id = "ahb";
	dev->a733_clks[4].id = "mod";

	ret = devm_clk_bulk_get(dev->dev, ARRAY_SIZE(dev->a733_clks), dev->a733_clks);
	if (ret)
		return dev_err_probe(dev->dev, ret, "failed to get VE clocks\n");
	dev->mod_clk = dev->a733_clks[4].clk;

	return sunxi_sram_a733_ve_check();
}

int cedrus_hw_probe(struct cedrus_dev *dev)
{
	const struct cedrus_variant *variant;
	int ret;

	variant = of_device_get_match_data(dev->dev);
	if (!variant)
		return -EINVAL;

	dev->capabilities = variant->capabilities;
	dev->enc_addr_shift = variant->enc_addr_shift;
	dev->enc_size_8px = variant->enc_size_8px;
	dev->ve_mode_ddr = variant->ve_mode_ddr;
	dev->a733 = variant->a733;
	if (dev->h618_encoder) {
		dev->capabilities |= CEDRUS_CAPABILITY_H264_ENC;
		dev->enc_addr_shift = 8;
		dev->enc_size_8px = true;
		mutex_init(&dev->h618_job_lock);
	}

	if (dev->a733) {
		mutex_init(&dev->a733_completion_lock);
		ret = cedrus_a733_hw_init(dev);
		if (ret)
			return ret;
	}

	dev->irq = platform_get_irq(dev->pdev, 0);
	if (dev->irq < 0)
		return dev->irq;
	if (dev->a733)
		ret = devm_request_threaded_irq(dev->dev, dev->irq, NULL, cedrus_a733_irq_thread,
						IRQF_NO_AUTOEN | IRQF_ONESHOT, dev_name(dev->dev), dev);
	else if (dev->h618_encoder)
		ret = devm_request_threaded_irq(dev->dev, dev->irq, NULL, cedrus_h618_irq_thread,
						IRQF_NO_AUTOEN | IRQF_ONESHOT, dev_name(dev->dev), dev);
	else
		ret = devm_request_irq(dev->dev, dev->irq, cedrus_irq, 0, dev_name(dev->dev), dev);
	if (ret) {
		dev_err(dev->dev, "Failed to request IRQ\n");

		return ret;
	}

	if (dev->capabilities & CEDRUS_CAPABILITY_H264_ENC) {
		ret = dma_set_mask_and_coherent(dev->dev, DMA_BIT_MASK(32));
		if (ret) {
			dev_err(dev->dev, "Failed to set 32-bit DMA mask\n");
			return ret;
		}
	}

	ret = of_reserved_mem_device_init(dev->dev);
	if (ret && ret != -ENODEV) {
		dev_err(dev->dev, "Failed to reserve memory\n");

		return ret;
	}

	if (dev->a733)
		goto get_reset;

	ret = sunxi_sram_claim(dev->dev);
	if (ret) {
		dev_err(dev->dev, "Failed to claim SRAM\n");

		goto err_mem;
	}

	dev->ahb_clk = devm_clk_get(dev->dev, "ahb");
	if (IS_ERR(dev->ahb_clk)) {
		dev_err(dev->dev, "Failed to get AHB clock\n");

		ret = PTR_ERR(dev->ahb_clk);
		goto err_sram;
	}

	dev->mod_clk = devm_clk_get(dev->dev, "mod");
	if (IS_ERR(dev->mod_clk)) {
		dev_err(dev->dev, "Failed to get MOD clock\n");

		ret = PTR_ERR(dev->mod_clk);
		goto err_sram;
	}

	dev->ram_clk = devm_clk_get(dev->dev, "ram");
	if (IS_ERR(dev->ram_clk)) {
		dev_err(dev->dev, "Failed to get RAM clock\n");

		ret = PTR_ERR(dev->ram_clk);
		goto err_sram;
	}

get_reset:
	dev->rstc = devm_reset_control_get(dev->dev, NULL);
	if (IS_ERR(dev->rstc)) {
		dev_err(dev->dev, "Failed to get reset control\n");

		ret = PTR_ERR(dev->rstc);
		goto err_sram;
	}

	dev->base = devm_platform_ioremap_resource(dev->pdev, 0);
	if (IS_ERR(dev->base)) {
		dev_err(dev->dev, "Failed to map registers\n");

		ret = PTR_ERR(dev->base);
		goto err_sram;
	}

	ret = clk_set_rate(dev->mod_clk, variant->mod_rate);
	if (ret) {
		dev_err(dev->dev, "Failed to set clock rate\n");

		goto err_sram;
	}

	pm_runtime_enable(dev->dev);
	if (!pm_runtime_enabled(dev->dev)) {
		ret = cedrus_hw_resume(dev->dev);
		if (ret)
			goto err_pm;
	}

	return 0;

err_pm:
	pm_runtime_disable(dev->dev);
err_sram:
	if (!dev->a733)
		sunxi_sram_release(dev->dev);
err_mem:
	of_reserved_mem_device_release(dev->dev);

	return ret;
}

void cedrus_hw_remove(struct cedrus_dev *dev)
{
	int ret;

	pm_runtime_disable(dev->dev);
	if (dev->h618_encoder && READ_ONCE(dev->h618_retained_dma)) {
		if (dev->irq_enabled) {
			disable_irq(dev->irq);
			dev->irq_enabled = false;
		}
		if (cedrus_enc_stop_dma(dev)) {
			/* Platform DMA cleanup follows this callback. Hold the domain. */
			ret = iommu_device_quarantine_dma(dev->dev);
			if (ret)
				dev_crit(dev->dev, "VE DMA domain retention failed: %d\n", ret);
			else
				dev_err(dev->dev, "VE remains busy at removal, retaining DMA domain and SRAM\n");
			return;
		}
		cedrus_engine_disable(dev);
		cedrus_h618_dma_release(dev);
	}
	if (dev->a733 && dev->a733_retained_dma) {
		if (dev->irq_enabled) {
			disable_irq(dev->irq);
			dev->irq_enabled = false;
		}
		synchronize_irq(dev->irq);
		return;
	}
	if (!pm_runtime_status_suspended(dev->dev))
		cedrus_hw_suspend(dev->dev);
	if (dev->a733)
		synchronize_irq(dev->irq);

	if (!dev->a733)
		sunxi_sram_release(dev->dev);

	of_reserved_mem_device_release(dev->dev);
}
