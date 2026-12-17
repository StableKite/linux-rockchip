// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include "cedrus_a733_enc_avc.h"
#include "cedrus_a733_enc_dma.h"
#include "cedrus_a733_enc_video.h"

#define A733_ENC_MIN_DIM	16
#define A733_ENC_MAX_WIDTH	4096
#define A733_ENC_MAX_HEIGHT	2160

static const struct v4l2_event cedrus_a733_enc_eos = { .type = V4L2_EVENT_EOS };

static u32 cedrus_a733_enc_align_capture_size(u32 size)
{
	return ALIGN(clamp_t(u32, size, SZ_1K, SZ_64M), SZ_256);
}

u32 cedrus_a733_enc_capture_size(const struct cedrus_a733_enc_video *ctx)
{
	return ctx->capture_size ? ctx->capture_size :
	       cedrus_a733_enc_align_capture_size(ctx->source.sizeimage);
}

static void cedrus_a733_enc_source_fmt(struct v4l2_pix_format *fmt)
{
	u32 width = ALIGN(clamp_t(u32, fmt->width, A733_ENC_MIN_DIM, A733_ENC_MAX_WIDTH), 16);
	u32 height = ALIGN(clamp_t(u32, fmt->height, A733_ENC_MIN_DIM, A733_ENC_MAX_HEIGHT), 16);
	u32 stride = ALIGN(clamp_t(u32, fmt->bytesperline, width, CEDRUS_A733_ENC_MAX_STRIDE), 16);

	*fmt = (struct v4l2_pix_format){
		.width = width, .height = height, .bytesperline = stride,
		.sizeimage = stride * height * 3 / 2,
		.pixelformat = V4L2_PIX_FMT_NV12, .field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_SMPTE170M,
	};
}

static void cedrus_a733_enc_capture_fmt(const struct cedrus_a733_enc_video *ctx,
					struct v4l2_pix_format *fmt)
{
	u32 size = fmt->sizeimage ? fmt->sizeimage : ctx->source.sizeimage;
	u32 format = fmt->pixelformat;

	if (format != V4L2_PIX_FMT_H264 && format != V4L2_PIX_FMT_HEVC)
		format = ctx->capture_format;

	*fmt = (struct v4l2_pix_format){
		.width = ctx->crop.width, .height = ctx->crop.height,
		.sizeimage = cedrus_a733_enc_align_capture_size(size),
		.pixelformat = format, .field = V4L2_FIELD_NONE,
		.colorspace = ctx->source.colorspace,
	};
}

void cedrus_a733_enc_video_init(struct cedrus_a733_enc_video *ctx,
				struct device *dev, struct mutex *lock, struct mutex *state_lock)
{
	ctx->dev = dev;
	ctx->lock = lock;
	ctx->state_lock = state_lock;
	ctx->source = (struct v4l2_pix_format){ .width = 1280, .height = 720 };
	cedrus_a733_enc_source_fmt(&ctx->source);
	ctx->crop = (struct v4l2_rect){ .width = ctx->source.width, .height = ctx->source.height };
	ctx->interval = (struct v4l2_fract){ .numerator = 1, .denominator = 30 };
	ctx->capture_size = 0;
	ctx->capture_format = V4L2_PIX_FMT_H264;
	ctx->aborted = false;
	ctx->force_idr = true;
}

static struct cedrus_a733_enc_video *cedrus_a733_enc_fh(void *fh)
{
	return container_of(fh, struct cedrus_a733_enc_video, fh);
}

static int cedrus_a733_enc_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);

	strscpy(cap->driver, "cedrus-a733-enc", sizeof(cap->driver));
	strscpy(cap->card, "Allwinner A733 Video Encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(ctx->dev));
	return 0;
}

static int cedrus_a733_enc_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *fmt)
{
	static const u32 capture_formats[] = { V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC };

	if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
		if (fmt->index)
			return -EINVAL;
		fmt->pixelformat = V4L2_PIX_FMT_NV12;
		return 0;
	}
	if (fmt->index >= ARRAY_SIZE(capture_formats))
		return -EINVAL;
	fmt->pixelformat = capture_formats[fmt->index];
	return 0;
}

static int cedrus_a733_enc_enum_framesizes(struct file *file, void *fh,
					   struct v4l2_frmsizeenum *size)
{
	u32 step = size->pixel_format == V4L2_PIX_FMT_NV12 ? 16 : 2;

	if (size->index || (size->pixel_format != V4L2_PIX_FMT_NV12 &&
			    size->pixel_format != V4L2_PIX_FMT_H264 &&
			    size->pixel_format != V4L2_PIX_FMT_HEVC))
		return -EINVAL;

	size->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	size->stepwise = (struct v4l2_frmsize_stepwise){
		.min_width = A733_ENC_MIN_DIM, .max_width = A733_ENC_MAX_WIDTH,
		.min_height = A733_ENC_MIN_DIM, .max_height = A733_ENC_MAX_HEIGHT,
		.step_width = step, .step_height = step,
	};
	return 0;
}

static int cedrus_a733_enc_try_fmt(struct file *file, void *fh, struct v4l2_format *fmt)
{
	if (V4L2_TYPE_IS_OUTPUT(fmt->type))
		cedrus_a733_enc_source_fmt(&fmt->fmt.pix);
	else
		cedrus_a733_enc_capture_fmt(cedrus_a733_enc_fh(fh), &fmt->fmt.pix);
	return 0;
}

static int cedrus_a733_enc_g_fmt(struct file *file, void *fh, struct v4l2_format *fmt)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);

	if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
		fmt->fmt.pix = ctx->source;
	} else {
		fmt->fmt.pix.sizeimage = cedrus_a733_enc_capture_size(ctx);
		fmt->fmt.pix.pixelformat = ctx->capture_format;
		cedrus_a733_enc_capture_fmt(ctx, &fmt->fmt.pix);
	}
	return 0;
}

static int cedrus_a733_enc_s_fmt(struct file *file, void *fh, struct v4l2_format *fmt)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);
	struct vb2_queue *queue = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, fmt->type);
	struct vb2_queue *dst = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct v4l2_pix_format *pix = &fmt->fmt.pix;
	u32 requested_size = pix->sizeimage;
	bool output = V4L2_TYPE_IS_OUTPUT(fmt->type);

	/* The coded format also determines the OUTPUT configuration. */
	if (vb2_is_busy(queue) ||
	    (!output && vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx))))
		return -EBUSY;
	cedrus_a733_enc_try_fmt(file, fh, fmt);
	if (output) {
		u32 next_size = cedrus_a733_enc_align_capture_size(pix->sizeimage);

		if (vb2_is_streaming(dst) ||
		    (!ctx->capture_size && vb2_is_busy(dst) &&
		     next_size != cedrus_a733_enc_capture_size(ctx)))
			return -EBUSY;
		if (!cedrus_a733_enc_avc_level(pix->width, pix->height, ctx->interval.numerator,
					       ctx->interval.denominator,
					       ctx->capture_format == V4L2_PIX_FMT_HEVC))
			return -ERANGE;
		ctx->source = *pix;
		ctx->crop = (struct v4l2_rect){ .width = pix->width, .height = pix->height };
	} else {
		if (!cedrus_a733_enc_avc_level(ctx->source.width, ctx->source.height,
					       ctx->interval.numerator, ctx->interval.denominator,
					       pix->pixelformat == V4L2_PIX_FMT_HEVC))
			return -ERANGE;
		ctx->capture_size = requested_size ? pix->sizeimage : 0;
		ctx->capture_format = pix->pixelformat;
	}
	return 0;
}

static int cedrus_a733_enc_g_selection(struct file *file, void *fh, struct v4l2_selection *sel)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);

	if (sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect){
			.width = ctx->source.width, .height = ctx->source.height,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int cedrus_a733_enc_s_selection(struct file *file, void *fh, struct v4l2_selection *sel)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);
	u32 width, height;

	if (sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || sel->target != V4L2_SEL_TGT_CROP ||
	    sel->flags & ~(V4L2_SEL_FLAG_LE | V4L2_SEL_FLAG_GE))
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	if (sel->r.left || sel->r.top)
		return -ERANGE;

	width = clamp_t(u32, sel->r.width, A733_ENC_MIN_DIM, ctx->source.width);
	height = clamp_t(u32, sel->r.height, A733_ENC_MIN_DIM, ctx->source.height);
	if (sel->flags & V4L2_SEL_FLAG_GE) {
		width = ALIGN(width, 2);
		height = ALIGN(height, 2);
	} else {
		width = ALIGN_DOWN(width, 2);
		height = ALIGN_DOWN(height, 2);
	}
	if (((sel->flags & V4L2_SEL_FLAG_GE) && (width < sel->r.width || height < sel->r.height)) ||
	    ((sel->flags & V4L2_SEL_FLAG_LE) && (width > sel->r.width || height > sel->r.height)))
		return -ERANGE;
	sel->r = (struct v4l2_rect){ .width = width, .height = height };
	ctx->crop = sel->r;
	return 0;
}

static int cedrus_a733_enc_g_parm(struct file *file, void *fh, struct v4l2_streamparm *parm)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	parm->parm.output = (struct v4l2_outputparm){
		.capability = V4L2_CAP_TIMEPERFRAME,
		.timeperframe = ctx->interval,
	};
	return 0;
}

static int cedrus_a733_enc_s_parm(struct file *file, void *fh, struct v4l2_streamparm *parm)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);
	struct v4l2_fract interval = parm->parm.output.timeperframe;

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	if (!interval.numerator || !interval.denominator)
		interval = (struct v4l2_fract){ .numerator = 1, .denominator = 30 };
	if (!cedrus_a733_enc_avc_level(ctx->source.width, ctx->source.height,
				       interval.numerator, interval.denominator,
				       ctx->capture_format == V4L2_PIX_FMT_HEVC))
		return -ERANGE;
	ctx->interval = interval;
	return cedrus_a733_enc_g_parm(file, fh, parm);
}

static int cedrus_a733_enc_queue_setup(struct vb2_queue *vq, unsigned int *buffers,
				       unsigned int *planes, unsigned int sizes[],
				       struct device *alloc_devs[])
{
	struct cedrus_a733_enc_video *ctx = vb2_get_drv_priv(vq);
	u32 size = V4L2_TYPE_IS_OUTPUT(vq->type) ? ctx->source.sizeimage :
		   cedrus_a733_enc_capture_size(ctx);

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int cedrus_a733_enc_buf_prepare(struct vb2_buffer *vb)
{
	struct cedrus_a733_enc_video *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	u32 size = output ? ctx->source.sizeimage : cedrus_a733_enc_capture_size(ctx);

	if (vb2_plane_size(vb, 0) < size || !vb2_plane_vaddr(vb, 0))
		return -EINVAL;
	if (output && vb2_get_plane_payload(vb, 0) < size)
		return -EINVAL;
	if (!output)
		vb2_set_plane_payload(vb, 0, 0);
	return 0;
}

static void cedrus_a733_enc_buf_queue(struct vb2_buffer *vb)
{
	struct cedrus_a733_enc_video *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);

	mutex_lock(ctx->state_lock);
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(m2m)) {
		vb2_set_plane_payload(vb, 0, 0);
		buf->field = V4L2_FIELD_NONE;
		v4l2_m2m_last_buffer_done(m2m, buf);
		v4l2_event_queue_fh(&ctx->fh, &cedrus_a733_enc_eos);
	} else {
		v4l2_m2m_buf_queue(m2m, buf);
	}
	mutex_unlock(ctx->state_lock);
}

static int cedrus_a733_enc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct cedrus_a733_enc_video *ctx = vb2_get_drv_priv(vq);

	mutex_lock(ctx->state_lock);
	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);
	mutex_unlock(ctx->state_lock);
	return 0;
}

static void cedrus_a733_enc_stop_streaming(struct vb2_queue *vq)
{
	struct cedrus_a733_enc_video *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	bool output = V4L2_TYPE_IS_OUTPUT(vq->type);
	struct vb2_v4l2_buffer *buf;
	bool was_stopped;

	mutex_lock(ctx->state_lock);
	was_stopped = v4l2_m2m_has_stopped(m2m);
	while ((buf = output ? v4l2_m2m_src_buf_remove(m2m) : v4l2_m2m_dst_buf_remove(m2m)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	v4l2_m2m_update_stop_streaming_state(m2m, vq);
	if (!was_stopped && v4l2_m2m_has_stopped(m2m))
		v4l2_event_queue_fh(&ctx->fh, &cedrus_a733_enc_eos);
	/* v4l2_m2m_streamoff() has already joined the cancelled job. */
	WRITE_ONCE(ctx->aborted, false);
	WRITE_ONCE(ctx->force_idr, true);
	mutex_unlock(ctx->state_lock);
}

static const struct vb2_ops cedrus_a733_enc_queue_ops = {
	.queue_setup = cedrus_a733_enc_queue_setup,
	.buf_prepare = cedrus_a733_enc_buf_prepare,
	.buf_queue = cedrus_a733_enc_buf_queue,
	.start_streaming = cedrus_a733_enc_start_streaming,
	.stop_streaming = cedrus_a733_enc_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

int cedrus_a733_enc_video_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct cedrus_a733_enc_video *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->mem_ops = &vb2_vmalloc_memops;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->ops = &cedrus_a733_enc_queue_ops;
		q->lock = ctx->lock;
		q->dev = ctx->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int cedrus_a733_enc_copy_plane(struct vb2_buffer *vb, void *to, const void *from,
				      size_t size, enum dma_data_direction direction)
{
	struct dma_buf *dbuf = vb->planes[0].dbuf;
	int ret;

	if (dbuf) {
		ret = dma_buf_begin_cpu_access(dbuf, direction);
		if (ret)
			return ret;
	}
	memcpy(to, from, size);
	return dbuf ? dma_buf_end_cpu_access(dbuf, direction) : 0;
}

int cedrus_a733_enc_video_stage(struct cedrus_a733_enc_video *ctx, struct vb2_buffer *src,
				void *input, struct cedrus_a733_enc_frame *frame,
				struct cedrus_a733_enc_avc_picture *picture)
{
	const void *data = vb2_plane_vaddr(src, 0);
	u32 size = ctx->source.sizeimage;
	u32 capture_size = cedrus_a733_enc_capture_size(ctx);
	int ret;

	if (!data || !input || vb2_plane_size(src, 0) < size ||
	    vb2_get_plane_payload(src, 0) < size ||
	    frame->input_size < size || frame->output_size < capture_size)
		return -EINVAL;

	ret = cedrus_a733_enc_copy_plane(src, input, data, size, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	frame->width = ctx->source.width;
	frame->height = ctx->source.height;
	frame->stride = ctx->source.bytesperline;
	frame->output_size = capture_size;
	picture->visible_width = ctx->crop.width;
	picture->visible_height = ctx->crop.height;
	picture->interval_num = ctx->interval.numerator;
	picture->interval_den = ctx->interval.denominator;
	return 0;
}

int cedrus_a733_enc_video_publish(struct vb2_v4l2_buffer *src, struct vb2_v4l2_buffer *dst,
				  const void *bitstream, u32 capacity, u32 bits, bool idr)
{
	struct vb2_buffer *vb = &dst->vb2_buf;
	void *data = vb2_plane_vaddr(vb, 0);
	u32 payload;
	int ret;

	vb2_set_plane_payload(vb, 0, 0);
	if (!data || !bitstream || !bits || bits % 8)
		return -EINVAL;
	ret = cedrus_a733_enc_payload_bytes(bits, min_t(size_t, capacity, vb2_plane_size(vb, 0)),
					    &payload);
	if (ret)
		return ret;
	ret = cedrus_a733_enc_copy_plane(vb, data, bitstream, payload, DMA_TO_DEVICE);
	if (ret)
		return ret;
	v4l2_m2m_buf_copy_metadata(src, dst, false);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
	dst->flags |= idr ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	vb2_set_plane_payload(vb, 0, payload);
	return 0;
}

void cedrus_a733_enc_video_job_finish(struct cedrus_a733_enc_video *ctx, struct vb2_v4l2_buffer *src,
				      struct vb2_v4l2_buffer *dst, bool done)
{
	struct mutex *state_lock = ctx->state_lock;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	enum vb2_buffer_state state = done ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	mutex_lock(state_lock);
	WRITE_ONCE(ctx->force_idr, !done);
	dst->flags &= ~V4L2_BUF_FLAG_LAST;
	if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m);
		/* Return both buffers while the job still pins the file handle. */
		v4l2_m2m_buf_done(v4l2_m2m_dst_buf_remove(m2m), state);
		v4l2_m2m_buf_done(v4l2_m2m_src_buf_remove(m2m), state);
		v4l2_event_queue_fh(&ctx->fh, &cedrus_a733_enc_eos);
		v4l2_m2m_job_finish(m2m->m2m_dev, m2m);
	} else {
		v4l2_m2m_buf_done_and_job_finish(m2m->m2m_dev, m2m, state);
	}
	mutex_unlock(state_lock);
}

static int cedrus_a733_enc_encoder_cmd(struct file *file, void *fh, struct v4l2_encoder_cmd *cmd)
{
	struct cedrus_a733_enc_video *ctx = cedrus_a733_enc_fh(fh);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_queue *dst = v4l2_m2m_get_dst_vq(m2m);
	bool was_stopped;
	bool restart = false;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, fh, cmd);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) || !vb2_is_streaming(dst))
		return 0;

	mutex_lock(ctx->state_lock);
	was_stopped = v4l2_m2m_has_stopped(m2m);
	ret = v4l2_m2m_encoder_cmd(file, m2m, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_STOP && !was_stopped && v4l2_m2m_has_stopped(m2m))
		v4l2_event_queue_fh(&ctx->fh, &cedrus_a733_enc_eos);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START && was_stopped) {
		vb2_clear_last_buffer_dequeued(dst);
		WRITE_ONCE(ctx->force_idr, true);
		restart = true;
	}
	mutex_unlock(ctx->state_lock);
	if (restart)
		v4l2_m2m_try_schedule(m2m);
	return ret;
}

static int cedrus_a733_enc_subscribe_event(struct v4l2_fh *fh,
					   const struct v4l2_event_subscription *sub)
{
	if (sub->type != V4L2_EVENT_EOS)
		return -EINVAL;
	return v4l2_event_subscribe(fh, sub, 0, NULL);
}

const struct v4l2_ioctl_ops cedrus_a733_enc_video_ioctl_ops = {
	.vidioc_querycap = cedrus_a733_enc_querycap,
	.vidioc_enum_fmt_vid_out = cedrus_a733_enc_enum_fmt,
	.vidioc_enum_fmt_vid_cap = cedrus_a733_enc_enum_fmt,
	.vidioc_enum_framesizes = cedrus_a733_enc_enum_framesizes,
	.vidioc_try_fmt_vid_out = cedrus_a733_enc_try_fmt,
	.vidioc_try_fmt_vid_cap = cedrus_a733_enc_try_fmt,
	.vidioc_g_fmt_vid_out = cedrus_a733_enc_g_fmt,
	.vidioc_g_fmt_vid_cap = cedrus_a733_enc_g_fmt,
	.vidioc_s_fmt_vid_out = cedrus_a733_enc_s_fmt,
	.vidioc_s_fmt_vid_cap = cedrus_a733_enc_s_fmt,
	.vidioc_g_selection = cedrus_a733_enc_g_selection,
	.vidioc_s_selection = cedrus_a733_enc_s_selection,
	.vidioc_g_parm = cedrus_a733_enc_g_parm,
	.vidioc_s_parm = cedrus_a733_enc_s_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = cedrus_a733_enc_encoder_cmd,
	.vidioc_subscribe_event = cedrus_a733_enc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

MODULE_IMPORT_NS(DMA_BUF);
