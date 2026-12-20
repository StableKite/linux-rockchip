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

#include <linux/dma-buf.h>
#include <linux/mm.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/soc/sunxi/sun60i-iommu.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>

#include "cedrus.h"
#include "cedrus_dec.h"
#include "cedrus_enc.h"
#include "cedrus_hw.h"

int cedrus_a733_input_alloc(struct cedrus_ctx *ctx)
{
	struct device *dev = ctx->dev->dev;
	struct cedrus_a733_input *input;
	size_t capacity = ctx->src_fmt.sizeimage;
	int ret;

	if (!sun60i_iommu_dma_ready(dev))
		return -EIO;
	if (!capacity || capacity > U32_MAX / 8)
		return -EINVAL;
	input = kzalloc(sizeof(*input), GFP_KERNEL);
	if (!input)
		return -ENOMEM;

	/* The bitstream end register can point to the first byte after the payload. */
	input->size = PAGE_ALIGN(capacity + 1);
	input->cpu = dma_alloc_coherent(dev, input->size, &input->dma, GFP_KERNEL);
	if (!input->cpu) {
		ret = -ENOMEM;
		goto free_input;
	}
	if (input->dma > U32_MAX || input->size - 1 > U32_MAX - input->dma) {
		ret = -ERANGE;
		goto free_dma;
	}
	ctx->a733_input = input;
	return 0;

free_dma:
	dma_free_coherent(dev, input->size, input->cpu, input->dma);
free_input:
	kfree(input);
	return ret;
}

void cedrus_a733_input_free(struct cedrus_ctx *ctx)
{
	struct cedrus_a733_input *input = ctx->a733_input;

	if (!input)
		return;
	ctx->a733_input = NULL;
	dma_free_coherent(ctx->dev->dev, input->size, input->cpu, input->dma);
	kfree(input);
}

void cedrus_a733_dma_retain(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;

	mutex_lock(&dma->lock);
	if (!dma->retained) {
		sun60i_iommu_dma_quarantine(dev->dev);
		WRITE_ONCE(dma->retained, true);
		pm_runtime_get_noresume(dev->dev);
		dev->a733_retained_dma = dma;
		dev->a733_retained_input = ctx->a733_input;
		ctx->a733_input = NULL;
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
	mutex_unlock(&dma->lock);
}

void cedrus_h618_dma_retain(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	lockdep_assert_held(&dev->h618_job_lock);
	mutex_lock(&dma->lock);
	if (!dma->retained) {
		dma->retained = true;
		WRITE_ONCE(dev->h618_retained_dma, dma);
		pm_runtime_get_noresume(dev->dev);
		vb2_queue_error(v4l2_m2m_get_src_vq(m2m));
		vb2_queue_error(v4l2_m2m_get_dst_vq(m2m));
	}
	mutex_unlock(&dma->lock);
}

static int cedrus_a733_input_stage(struct cedrus_ctx *ctx, struct vb2_buffer *src)
{
	struct cedrus_a733_input *input = ctx->a733_input;
	struct dma_buf *dmabuf = src->planes[0].dbuf;
	size_t payload = vb2_get_plane_payload(src, 0);
	const void *bytes;
	int ret;

	if (!input || !payload || payload > ctx->src_fmt.sizeimage ||
	    payload > vb2_plane_size(src, 0) || src->planes[0].data_offset)
		return -EINVAL;
	bytes = vb2_plane_vaddr(src, 0);
	if (!bytes)
		return -EFAULT;
	if (dmabuf) {
		ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
		if (ret)
			return ret;
	}
	memcpy(input->cpu, bytes, payload);
	if (dmabuf) {
		ret = dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
		if (ret)
			return ret;
	}
	memset(input->cpu + payload, 0, input->size - payload);
	dma_wmb();
	return 0;
}

static struct cedrus_a733_dma_buffer *
cedrus_a733_alloc_buffer(struct cedrus_ctx *ctx, size_t size, unsigned long attrs)
{
	struct device *dev = ctx->dev->dev;
	struct cedrus_a733_dma_buffer *buffer;
	int ret;

	if (!size || (ctx->dev->a733 && !sun60i_iommu_dma_ready(dev)))
		return ERR_PTR(-EIO);
	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer)
		return ERR_PTR(-ENOMEM);
	buffer->cpu = dma_alloc_attrs(dev, size, &buffer->dma, GFP_KERNEL, attrs);
	if (!buffer->cpu) {
		ret = -ENOMEM;
		goto free_buffer;
	}
	if (buffer->dma > U32_MAX || size - 1 > U32_MAX - buffer->dma) {
		ret = -ERANGE;
		goto free_dma;
	}
	buffer->size = size;
	buffer->attrs = attrs;
	return buffer;

free_dma:
	dma_free_attrs(dev, size, buffer->cpu, buffer->dma, attrs);
free_buffer:
	kfree(buffer);
	return ERR_PTR(ret);
}

static void cedrus_free_dma_buffer(struct device *dev, struct cedrus_a733_dma_buffer *buffer)
{
	dma_free_attrs(dev, buffer->size, buffer->cpu, buffer->dma, buffer->attrs);
	kfree(buffer);
}

void cedrus_h618_dma_release(struct cedrus_dev *dev)
{
	struct cedrus_a733_dma_state *dma = dev->h618_retained_dma;
	struct cedrus_a733_dma_buffer *buffer, *next;

	/* All contexts have been stopped, so this is the only owner. */
	list_for_each_entry_safe(buffer, next, &dma->workspace, entry) {
		list_del(&buffer->entry);
		cedrus_free_dma_buffer(dev->dev, buffer);
	}
	WRITE_ONCE(dev->h618_retained_dma, NULL);
	kfree(dma);
	pm_runtime_put_noidle(dev->dev);
}

int cedrus_a733_dma_init(struct cedrus_ctx *ctx)
{
	struct cedrus_a733_dma_state *dma;

	if (!ctx->dev->a733 && !ctx->is_encoder)
		return 0;
	dma = kzalloc(sizeof(*dma), GFP_KERNEL);
	if (!dma)
		return -ENOMEM;
	mutex_init(&dma->lock);
	INIT_LIST_HEAD(&dma->workspace);
	ctx->a733_dma = dma;
	return 0;
}

void *cedrus_dma_alloc(struct cedrus_ctx *ctx, size_t size, dma_addr_t *addr, unsigned long attrs)
{
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	struct cedrus_a733_dma_buffer *buffer;
	void *cpu = NULL;

	if (!dma)
		return dma_alloc_attrs(ctx->dev->dev, size, addr, GFP_KERNEL, attrs);
	mutex_lock(&dma->lock);
	if (!dma->retained) {
		buffer = cedrus_a733_alloc_buffer(ctx, size, attrs);
		if (!IS_ERR(buffer)) {
			list_add(&buffer->entry, &dma->workspace);
			*addr = buffer->dma;
			cpu = buffer->cpu;
		}
	}
	mutex_unlock(&dma->lock);
	return cpu;
}

void cedrus_dma_free(struct cedrus_ctx *ctx, size_t size, void *cpu, dma_addr_t addr, unsigned long attrs)
{
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	struct cedrus_a733_dma_buffer *buffer;

	if (!dma) {
		dma_free_attrs(ctx->dev->dev, size, cpu, addr, attrs);
		return;
	}
	mutex_lock(&dma->lock);
	if (!dma->retained) {
		list_for_each_entry(buffer, &dma->workspace, entry) {
			if (buffer->cpu == cpu && buffer->dma == addr) {
				list_del(&buffer->entry);
				cedrus_free_dma_buffer(ctx->dev->dev, buffer);
				break;
			}
		}
	}
	mutex_unlock(&dma->lock);
}

void cedrus_a733_workspace_cleanup(struct cedrus_ctx *ctx)
{
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	struct cedrus_a733_dma_buffer *buffer, *next;

	if (!dma)
		return;
	mutex_lock(&dma->lock);
	if (!dma->retained) {
		list_for_each_entry_safe(buffer, next, &dma->workspace, entry) {
			list_del(&buffer->entry);
			cedrus_free_dma_buffer(ctx->dev->dev, buffer);
		}
	}
	mutex_unlock(&dma->lock);
}

void cedrus_a733_dma_cleanup(struct cedrus_ctx *ctx)
{
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	unsigned int i;

	/* Queue release has drained the current mem2mem job and its callbacks. */
	if (!dma || dma->retained)
		return;
	cedrus_a733_input_free(ctx);
	cedrus_a733_workspace_cleanup(ctx);
	for (i = 0; i < ARRAY_SIZE(dma->capture); i++)
		if (dma->capture[i])
			cedrus_free_dma_buffer(ctx->dev->dev, dma->capture[i]);
	kfree(dma);
}

int cedrus_a733_capture_prepare(struct cedrus_ctx *ctx, struct vb2_buffer *vb)
{
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	struct cedrus_a733_dma_buffer *old, *frame;
	size_t size = ctx->dst_fmt.sizeimage;
	int ret = 0;

	if (vb->index >= ARRAY_SIZE(dma->capture) || !size)
		return -EINVAL;
	mutex_lock(&dma->lock);
	if (dma->retained) {
		ret = -EIO;
		goto unlock;
	}
	/*
	 * Keep the private frame by queue slot even when VB2 replaces an
	 * imported DMA-BUF. An admitted job may still read it as a reference.
	 * A format size change requires an idle CAPTURE queue.
	 */
	old = dma->capture[vb->index];
	if (old) {
		if (old->size == size)
			goto unlock;
		/* Size negotiation must not replace a live reference. */
		if (vb2_is_streaming(vb->vb2_queue)) {
			ret = -EBUSY;
			goto unlock;
		}
	}
	frame = cedrus_a733_alloc_buffer(ctx, size, 0);
	if (IS_ERR(frame)) {
		ret = PTR_ERR(frame);
		goto unlock;
	}
	dma->capture[vb->index] = frame;
	if (old)
		cedrus_free_dma_buffer(ctx->dev->dev, old);
unlock:
	mutex_unlock(&dma->lock);
	return ret;
}

int cedrus_a733_capture_publish(struct cedrus_ctx *ctx, struct vb2_buffer *vb)
{
	struct cedrus_a733_dma_state *dma = ctx->a733_dma;
	struct cedrus_a733_dma_buffer *frame;
	struct dma_buf *dmabuf = vb->planes[0].dbuf;
	size_t size = ctx->dst_fmt.sizeimage;
	void *dst;
	int ret;

	if (READ_ONCE(dma->retained) || vb->index >= ARRAY_SIZE(dma->capture))
		return -EIO;
	frame = dma->capture[vb->index];
	dst = vb2_plane_vaddr(vb, 0);
	if (!frame || !dst || frame->size != size || size > vb2_plane_size(vb, 0))
		return -EINVAL;
	if (dmabuf) {
		ret = dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE);
		if (ret)
			return ret;
	}
	dma_rmb();
	memcpy(dst, frame->cpu, size);
	return dmabuf ? dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE) : 0;
}

static void cedrus_run_job(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	struct cedrus_run run = {};
	struct media_request *src_req;
	int error;

	if (ctx->is_encoder) {
		cedrus_enc_device_run(ctx);
		return;
	}

	run.src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	run.dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	/* Apply request(s) controls if needed. */
	src_req = run.src->vb2_buf.req_obj.req;

	if (src_req)
		v4l2_ctrl_request_setup(src_req, &ctx->hdl);

	if (unlikely(READ_ONCE(dev->h618_retained_dma))) {
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		error = -EIO;
		goto complete_request;
	}
	if (dev->a733 && (!READ_ONCE(dev->online) || !sun60i_iommu_dma_ready(dev->dev))) {
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		error = -EIO;
		goto complete_request;
	}
	if (dev->a733) {
		if (!cedrus_dst_buf_addr(ctx, &run.dst->vb2_buf, 0)) {
			error = -EINVAL;
			goto complete_request;
		}
		error = cedrus_a733_input_stage(ctx, &run.src->vb2_buf);
		if (error)
			goto complete_request;
	}

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_MPEG2_SLICE:
		run.mpeg2.sequence = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_MPEG2_SEQUENCE);
		run.mpeg2.picture = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_MPEG2_PICTURE);
		run.mpeg2.quantisation = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_MPEG2_QUANTISATION);
		break;

	case V4L2_PIX_FMT_H264_SLICE:
		run.h264.decode_params = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_H264_DECODE_PARAMS);
		run.h264.pps = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_H264_PPS);
		run.h264.scaling_matrix = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_H264_SCALING_MATRIX);
		run.h264.slice_params = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_H264_SLICE_PARAMS);
		run.h264.sps = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_H264_SPS);
		run.h264.pred_weights = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_H264_PRED_WEIGHTS);
		break;

	case V4L2_PIX_FMT_HEVC_SLICE:
		run.h265.sps = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_HEVC_SPS);
		run.h265.pps = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_HEVC_PPS);
		run.h265.slice_params = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_HEVC_SLICE_PARAMS);
		run.h265.decode_params = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
		run.h265.scaling_matrix = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
		run.h265.entry_points = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS);
		run.h265.entry_points_count = cedrus_get_num_of_controls(ctx,
			V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS);
		break;

	case V4L2_PIX_FMT_VP8_FRAME:
		run.vp8.frame_params = cedrus_find_control_data(ctx,
			V4L2_CID_STATELESS_VP8_FRAME);
		break;

	default:
		break;
	}

	v4l2_m2m_buf_copy_metadata(run.src, run.dst, true);

	cedrus_dst_format_set(dev, &ctx->dst_fmt);

	error = dev->dec_ops[ctx->current_codec]->setup(ctx, &run);
	if (!error && dev->a733 && !sun60i_iommu_dma_ready(dev->dev)) {
		cedrus_a733_dma_retain(ctx);
		error = -EIO;
	}
	if (error)
		v4l2_err(&ctx->dev->v4l2_dev,
			 "Failed to setup decoding job: %d\n", error);

complete_request:
	/* Complete request(s) controls if needed. */

	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->hdl);

	/* Trigger decoding if setup went well, bail out otherwise. */
	if (!error) {
		if (dev->h618_encoder)
			dev->h618_job = ctx;
		/* Start the watchdog timer. */
		schedule_delayed_work(&dev->watchdog_work,
				      msecs_to_jiffies(2000));

		dev->dec_ops[ctx->current_codec]->trigger(ctx);
	} else {
		v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev,
						 ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
	}
}

void cedrus_device_run(void *priv)
{
	struct cedrus_ctx *ctx = priv;
	struct cedrus_dev *dev = ctx->dev;

	if (dev->h618_encoder)
		mutex_lock(&dev->h618_job_lock);
	cedrus_run_job(ctx);
	if (dev->h618_encoder)
		mutex_unlock(&dev->h618_job_lock);
}
