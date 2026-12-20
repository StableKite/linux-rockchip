// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus Video Engine H.264 Stateful Encoder
 *
 * Copyright 2023 Bootlin
 * Author: Paul Kocialkowski <paul.kocialkowski@bootlin.com>
 * H616/H618 hardware bring-up and mainline Cedrus integration:
 * Copyright 2026 Klebiano
 */

#include <linux/align.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/videodev2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "cedrus.h"
#include "cedrus_enc.h"
#include "cedrus_hw.h"
#include "cedrus_regs.h"

static bool cedrus_enc_dma_span_fits(dma_addr_t addr, size_t size)
{
	return size && addr <= U32_MAX && size - 1 <= U32_MAX - addr;
}

static int cedrus_enc_stage_alloc(struct cedrus_ctx *ctx,
				  struct cedrus_enc_dma_buffer *buffer,
				  size_t size)
{
	void *cpu;
	dma_addr_t address;

	if (!size || buffer->cpu)
		return -EINVAL;
	cpu = cedrus_dma_alloc(ctx, size, &address, 0);
	if (!cpu)
		return -ENOMEM;
	if (!cedrus_enc_dma_span_fits(address, size)) {
		cedrus_dma_free(ctx, size, cpu, address, 0);
		return -ERANGE;
	}
	*buffer = (struct cedrus_enc_dma_buffer) {
		.cpu = cpu,
		.address = address,
		.size = size,
	};
	return 0;
}

static void cedrus_enc_stage_free(struct cedrus_ctx *ctx,
				  struct cedrus_enc_dma_buffer *buffer)
{
	if (!buffer->cpu)
		return;
	cedrus_dma_free(ctx, buffer->size, buffer->cpu, buffer->address, 0);
	*buffer = (struct cedrus_enc_dma_buffer){};
}

static int cedrus_enc_copy_stage(struct cedrus_enc_dma_buffer *stage,
				 struct vb2_buffer *buffer, size_t length,
				 enum dma_data_direction direction)
{
	struct dma_buf *dmabuf = buffer->planes[0].dbuf;
	void *plane;
	int ret;

	if (!stage->cpu || !length || length > stage->size ||
	    length > vb2_plane_size(buffer, 0) || buffer->planes[0].data_offset)
		return -EINVAL;
	plane = vb2_plane_vaddr(buffer, 0);
	if (!plane)
		return -EFAULT;
	if (dmabuf) {
		ret = dma_buf_begin_cpu_access(dmabuf, direction);
		if (ret)
			return ret;
	}
	if (direction == DMA_FROM_DEVICE) {
		memcpy(stage->cpu, plane, length);
		dma_wmb();
	} else {
		dma_rmb();
		memcpy(plane, stage->cpu, length);
	}
	return dmabuf ? dma_buf_end_cpu_access(dmabuf, direction) : 0;
}

static struct v4l2_ctrl *cedrus_enc_ctrl_find(struct cedrus_ctx *ctx, u32 id)
{
	unsigned int i;

	for (i = 0; i < ctx->enc->ctrls_count; i++) {
		if (ctx->enc->ctrls[i] && ctx->enc->ctrls[i]->id == id)
			return ctx->enc->ctrls[i];
	}

	return NULL;
}

static const struct v4l2_ctrl_ops cedrus_enc_ctrl_ops;

/* Helpers */

static u8 cedrus_enc_h264_profile_idc(int profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		return 66;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return 77;
	case V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED:
		return 88;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH:
		return 100;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10:
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10_INTRA:
		return 110;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422:
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422_INTRA:
		return 122;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_PREDICTIVE:
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_INTRA:
		return 244;
	case V4L2_MPEG_VIDEO_H264_PROFILE_CAVLC_444_INTRA:
		return 44;
	case V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_BASELINE:
		return 83;
	case V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_HIGH:
	case V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_HIGH_INTRA:
		return 86;
	case V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH:
		return 128;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH:
		return 118;
	default:
		return 0;
	}
}

static bool cedrus_enc_h264_profile_cabac_check(int profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
	case V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CAVLC_444_INTRA:
		return false;

	default:
		return true;
	}
}

static u8 cedrus_enc_h264_level_idc(int level)
{
	switch (level) {
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_0:
		return 10;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1B:
		return 9;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_1:
		return 11;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_2:
		return 12;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_3:
		return 13;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_0:
		return 20;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_1:
		return 21;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_2:
		return 22;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_0:
		return 30;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_1:
		return 31;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_2:
		return 32;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_0:
		return 40;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_1:
		return 41;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_2:
		return 42;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_0:
		return 50;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_1:
		return 51;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_2:
		return 52;
	case V4L2_MPEG_VIDEO_H264_LEVEL_6_0:
		return 60;
	case V4L2_MPEG_VIDEO_H264_LEVEL_6_1:
		return 61;
	case V4L2_MPEG_VIDEO_H264_LEVEL_6_2:
		return 62;
	default:
		return 0;
	}
}

static u8 cedrus_enc_h264_constraint_set_flags(int profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
		return CEDRUS_ENC_H264_CONSTRAINT_SET0_FLAG;
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		return CEDRUS_ENC_H264_CONSTRAINT_SET0_FLAG |
		       CEDRUS_ENC_H264_CONSTRAINT_SET1_FLAG;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return CEDRUS_ENC_H264_CONSTRAINT_SET1_FLAG;
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH:
		return CEDRUS_ENC_H264_CONSTRAINT_SET4_FLAG |
		       CEDRUS_ENC_H264_CONSTRAINT_SET5_FLAG;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10_INTRA:
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422_INTRA:
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_INTRA:
	case V4L2_MPEG_VIDEO_H264_PROFILE_CAVLC_444_INTRA:
	case V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_HIGH_INTRA:
		return CEDRUS_ENC_H264_CONSTRAINT_SET3_FLAG;
	default:
		return 0;
	}
}

static u8 cedrus_enc_h264_vui_sar_idc(int value)
{
	switch (value) {

	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_1x1:
		return 1;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_12x11:
		return 2;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_10x11:
		return 3;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_16x11:
		return 4;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_40x33:
		return 5;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_24x11:
		return 6;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_20x11:
		return 7;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_32x11:
		return 8;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_80x33:
		return 9;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_18x11:
		return 10;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_15x11:
		return 11;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_64x33:
		return 12;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_160x99:
		return 13;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_4x3:
		return 14;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_3x2:
		return 15;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_2x1:
		return 16;
	case V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_EXTENDED:
		return 255;
	default:
		return 0;
	}
}

static u8 cedrus_enc_h264_disable_deblocking_filter_idc(int value)
{
	switch (value) {
	case V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED:
		return 0;
	case V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED:
		return 1;
	case V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED_AT_SLICE_BOUNDARY:
		return 2;
	default:
		return 0;
	}
}

static void cedrus_enc_h264_coded_append(struct cedrus_ctx *ctx,
					 unsigned int value, unsigned int count)
{
	struct cedrus_dev *dev = ctx->dev;
	struct cedrus_enc_h264_job *job = &ctx->enc->job;

	if (job->header_error)
		return;
	job->header_error = cedrus_poll(dev, VE_ENC_AVC_STATUS_REG,
					VE_ENC_AVC_STATUS_PUT_BITS_READY);
	if (job->header_error)
		return;

	cedrus_write(dev, VE_ENC_AVC_PUTBITSDATA_REG, value);

	cedrus_write(dev, VE_ENC_AVC_STARTTRIG_REG,
		     VE_ENC_AVC_STARTTRIG_NUM_BITS(count) |
		     VE_ENC_AVC_STARTTRIG_TYPE_PUT_BITS);
}

static void cedrus_enc_h264_coded_ue(struct cedrus_ctx *ctx,
				     unsigned int value)
{
	unsigned int bits_count;

	/*
	 * Exponential-Golomb coding of x stores the value of x + 1.
	 * This takes fls(x + 1) + 1 bits and fls(x + 1) heading zero bits
	 * are added.
	 */
	bits_count = 2 * __fls(value + 1) + 1;

	cedrus_enc_h264_coded_append(ctx, value + 1, bits_count);
}

static void cedrus_enc_h264_coded_se(struct cedrus_ctx *ctx, int value)
{
	unsigned int value_ue;

	/*
	 * The signed extension repersents numbers in Exponential-Golomb
	 * with each positive value followed by its corresponding negative
	 * value in sequence order.
	 */

	if (value > 0)
		value_ue = 2 * value - 1;
	else
		value_ue = -2 * value;

	return cedrus_enc_h264_coded_ue(ctx, value_ue);
}

static void cedrus_enc_h264_coded_bytes(struct cedrus_ctx *ctx, u32 value,
					unsigned int bytes_count)
{
	unsigned int bits = 8 * bytes_count;

	while (bits > 0) {
		u8 value_slice = (value >> (bits - 8)) & GENMASK(7, 0);

		cedrus_enc_h264_coded_append(ctx, value_slice, 8);
		bits -= 8;
	}
}

static void cedrus_enc_h264_coded_u32(struct cedrus_ctx *ctx, u32 value)
{
	cedrus_enc_h264_coded_bytes(ctx, value, 4);
}

static void cedrus_enc_h264_coded_u16(struct cedrus_ctx *ctx, u16 value)
{
	cedrus_enc_h264_coded_append(ctx, value, 16);
}

static void cedrus_enc_h264_coded_u8(struct cedrus_ctx *ctx, u8 value)
{
	cedrus_enc_h264_coded_append(ctx, value, 8);
}

static void cedrus_enc_h264_coded_bit(struct cedrus_ctx *ctx,
				      unsigned int value)
{
	cedrus_enc_h264_coded_append(ctx, value, 1);
}


static void cedrus_enc_h264_coded_align(struct cedrus_ctx *ctx)
{
	unsigned int bits_count;
	u32 value;

	if (ctx->enc->job.header_error)
		return;
	value = cedrus_read(ctx->dev, VE_ENC_AVC_STM_BIT_LEN_REG);

	bits_count = value % 8;
	if (!bits_count)
		return;

	cedrus_enc_h264_coded_append(ctx, 0, 8 - bits_count);
}

static void cedrus_enc_h264_coded_eptb(struct cedrus_ctx *ctx, bool enable)
{
	struct cedrus_dev *dev = ctx->dev;
	u32 value;

	if (ctx->enc->job.header_error)
		return;
	value = cedrus_read(dev, VE_ENC_AVC_PARA0_REG);

	if (enable)
		value &= ~VE_ENC_AVC_PARA0_EPTB_DIS;
	else
		value |= VE_ENC_AVC_PARA0_EPTB_DIS;

	cedrus_write(dev, VE_ENC_AVC_PARA0_REG, value);
}

/* Ctrl */

static int cedrus_enc_h264_ctrl_validate(struct cedrus_ctx *ctx,
					 struct v4l2_ctrl *ctrl)
{
	struct v4l2_device *v4l2_dev = &ctx->dev->v4l2_dev;
	int profile;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE:
		struct v4l2_ctrl *ctrl_profile;
		unsigned int id;

		/* CABAC entropy coding availability depends on profile. */
		if (ctrl->val != V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC)
			return 0;

		id = V4L2_CID_MPEG_VIDEO_H264_PROFILE;
		ctrl_profile = cedrus_enc_ctrl_find(ctx, id);
		if (WARN_ON(!ctrl_profile))
			return -ENODEV;

		profile = ctrl_profile->cur.val;

		if (!cedrus_enc_h264_profile_cabac_check(profile)) {
			v4l2_err(v4l2_dev,
				 "CABAC entropy coding is not supported with the profile currently set.\n");
			return -EINVAL;
		}
		break;
	}

	return 0;
}

static int cedrus_enc_h264_ctrl_prepare(struct cedrus_ctx *cedrus_ctx,
					struct v4l2_ctrl *ctrl)
{
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct cedrus_enc_h264_state *state = &h264_ctx->state;
	/* Called from s_ctrl: ctrl->cur.val still holds the old value. */
	s32 value = ctrl->val;

	/*
	 * This might (and will) be called before we have a codec context.
	 * Ignore and call v4l2_ctrl_handler_setup explicitly when the codec
	 * context is created (streaming start).
	 */
	if (!h264_ctx)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		h264_ctx->prepend_sps_pps_idr = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_ENABLE:
		h264_ctx->vui_sar_enable = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_IDC:
		h264_ctx->vui_sar_idc = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_WIDTH:
		h264_ctx->vui_ext_sar_width = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_HEIGHT:
		h264_ctx->vui_ext_sar_height = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		h264_ctx->profile = value;

		if (!cedrus_enc_h264_profile_cabac_check(h264_ctx->profile)) {
			unsigned int id = V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE;
			int val = V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC;
			struct v4l2_ctrl *ctrl_entropy =
				cedrus_enc_ctrl_find(cedrus_ctx, id);

			__v4l2_ctrl_s_ctrl(ctrl_entropy, val);
		}

		if (state->step > CEDRUS_ENC_H264_STEP_SPS)
			state->step = CEDRUS_ENC_H264_STEP_SPS;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		h264_ctx->level = value;

		if (state->step > CEDRUS_ENC_H264_STEP_SPS)
			state->step = CEDRUS_ENC_H264_STEP_SPS;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE:
		h264_ctx->entropy_mode = value;

		if (state->step > CEDRUS_ENC_H264_STEP_PPS)
			state->step = CEDRUS_ENC_H264_STEP_PPS;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_CHROMA_QP_INDEX_OFFSET:
		h264_ctx->chroma_qp_index_offset = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE:
		h264_ctx->loop_filter_mode = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA:
		h264_ctx->loop_filter_alpha = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA:
		h264_ctx->loop_filter_beta = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		h264_ctx->qp_min = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		h264_ctx->qp_max = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		h264_ctx->qp_i = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
		h264_ctx->qp_p = value;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_CLOSURE:
		h264_ctx->gop_closure = value;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		h264_ctx->gop_size = value;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_PERIOD:
		h264_ctx->gop_open_i_period = value;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		h264_ctx->force_key_frame = true;
		break;
	}

	return 0;
}

/* Context */

/*
 * Start a new, independently decodable stream: the next picture is an
 * IDR picture preceded by SPS and PPS and references nothing encoded
 * before.
 */
static void cedrus_enc_h264_reset_stream(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct cedrus_enc_h264_state *state = &h264_ctx->state;

	state->step = CEDRUS_ENC_H264_STEP_START;
	state->gop_index = 0;
	state->frame_num = 0;
	state->pic_order_cnt_lsb = 0;

	h264_ctx->next_frame = 0;
	h264_ctx->have_reference = false;
}

static int cedrus_enc_h264_alloc(struct cedrus_ctx *ctx, unsigned int size,
				 void **buf, dma_addr_t *dma)
{
	unsigned int align = 1U << ctx->dev->enc_addr_shift;

	*buf = cedrus_dma_alloc(ctx, size, dma, DMA_ATTR_NO_KERNEL_MAPPING);
	if (!*buf)
		return -ENOMEM;
	if (!cedrus_enc_dma_span_fits(*dma, size) || !IS_ALIGNED(*dma, align)) {
		cedrus_dma_free(ctx, size, *buf, *dma, DMA_ATTR_NO_KERNEL_MAPPING);
		*buf = NULL;
		return -ERANGE;
	}
	return 0;
}

static void cedrus_enc_h264_free(struct cedrus_ctx *ctx, unsigned int size,
				 void **buf, dma_addr_t dma)
{
	if (!*buf)
		return;

	cedrus_dma_free(ctx, size, *buf, dma, DMA_ATTR_NO_KERNEL_MAPPING);
	*buf = NULL;
}

static void cedrus_enc_h264_cleanup(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(h264_ctx->frames); i++) {
		struct cedrus_enc_h264_buffer *frame = &h264_ctx->frames[i];

		cedrus_enc_h264_free(cedrus_ctx, frame->rec_size, &frame->rec, frame->rec_dma);
		cedrus_enc_h264_free(cedrus_ctx, frame->subpix_size, &frame->subpix,
				     frame->subpix_dma);
	}

	cedrus_enc_h264_free(cedrus_ctx, h264_ctx->aux_b9c_size, &h264_ctx->aux_b9c,
			     h264_ctx->aux_b9c_dma);
	cedrus_enc_h264_free(cedrus_ctx, h264_ctx->deblk_size, &h264_ctx->deblk,
			     h264_ctx->deblk_dma);
	cedrus_enc_h264_free(cedrus_ctx, h264_ctx->mv_buf_size, &h264_ctx->mv_buf,
			     h264_ctx->mv_buf_dma);
	cedrus_enc_h264_free(cedrus_ctx, h264_ctx->mb_info_size, &h264_ctx->mb_info,
			     h264_ctx->mb_info_dma);
}

static int cedrus_enc_h264_frame_setup(struct cedrus_ctx *ctx,
				       struct cedrus_enc_h264_buffer *frame)
{
	const struct cedrus_enc_h264_context *enc = &ctx->enc->h264;
	unsigned int width = ALIGN(enc->width_mbs, 2) * 16;
	unsigned int subpix_width, subpix_height, chroma_size;
	int ret;

	subpix_width = ALIGN_DOWN((enc->width_mbs + 47) * 2 / 3, 32) +
		       ALIGN(enc->width_mbs, 32) * 2;
	subpix_height = (enc->height_mbs * 16 + 72) / 8;
	frame->subpix_size = subpix_width * subpix_height;
	ret = cedrus_enc_h264_alloc(ctx, frame->subpix_size, &frame->subpix,
				     &frame->subpix_dma);
	if (ret)
		return ret;

	frame->rec_luma_size = width * ALIGN(enc->height_mbs + 1, 4) * 16;
	chroma_size = width * ALIGN(DIV_ROUND_UP(enc->height_mbs, 2), 4) * 16;
	frame->rec_size = ALIGN(frame->rec_luma_size + chroma_size, SZ_4K);
	return cedrus_enc_h264_alloc(ctx, frame->rec_size, &frame->rec, &frame->rec_dma);
}

static int cedrus_enc_h264_setup(struct cedrus_ctx *cedrus_ctx)
{
	struct v4l2_ctrl_handler *ctrl_handler = &cedrus_ctx->hdl;
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct v4l2_pix_format *pix_format =
		&cedrus_ctx->src_fmt;
	unsigned int id, i;
	int ret;

	h264_ctx->width_mbs = DIV_ROUND_UP(pix_format->width, 16);
	h264_ctx->height_mbs = DIV_ROUND_UP(pix_format->height, 16);

	/* Macroblock Information Buffer */

	h264_ctx->mb_info_size = DIV_ROUND_UP(h264_ctx->width_mbs, 32) * SZ_4K;
	ret = cedrus_enc_h264_alloc(cedrus_ctx, h264_ctx->mb_info_size,
				     &h264_ctx->mb_info, &h264_ctx->mb_info_dma);
	if (ret)
		return ret;

	/* Motion Vector & Deblocking Auxiliary Buffers (required on H616/H618) */
	h264_ctx->mv_buf_size = ALIGN(h264_ctx->width_mbs * h264_ctx->height_mbs * 32, SZ_4K);
	ret = cedrus_enc_h264_alloc(cedrus_ctx, h264_ctx->mv_buf_size,
				     &h264_ctx->mv_buf, &h264_ctx->mv_buf_dma);
	if (ret)
		goto error_dma;

	h264_ctx->deblk_size = ALIGN(max_t(unsigned int, SZ_64K, h264_ctx->width_mbs * 256), SZ_4K);
	ret = cedrus_enc_h264_alloc(cedrus_ctx, h264_ctx->deblk_size,
				     &h264_ctx->deblk, &h264_ctx->deblk_dma);
	if (ret)
		goto error_dma;

	h264_ctx->aux_b9c_size = ALIGN(max_t(unsigned int, SZ_256K, h264_ctx->width_mbs * h264_ctx->height_mbs * 32), SZ_4K);
	ret = cedrus_enc_h264_alloc(cedrus_ctx, h264_ctx->aux_b9c_size,
				     &h264_ctx->aux_b9c, &h264_ctx->aux_b9c_dma);
	if (ret)
		goto error_dma;

	for (i = 0; i < ARRAY_SIZE(h264_ctx->frames); i++) {
		ret = cedrus_enc_h264_frame_setup(cedrus_ctx, &h264_ctx->frames[i]);
		if (ret)
			goto error_dma;
	}

	cedrus_enc_h264_reset_stream(cedrus_ctx);

	/* Bitstream Parameters */

	h264_ctx->log2_max_frame_num = 8;
	h264_ctx->pic_order_cnt_type = 0;
	h264_ctx->log2_max_pic_order_cnt_lsb = 8;

	/* Grab entropy mode control for later use. */

	id = V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE;
	h264_ctx->entropy_mode_ctrl = cedrus_enc_ctrl_find(cedrus_ctx, id);
	if (!h264_ctx->entropy_mode_ctrl) {
		ret = -ENODEV;
		goto error_dma;
	}

	/* Apply initial control values. */

	ret = v4l2_ctrl_handler_setup(ctrl_handler);
	if (ret)
		goto error_dma;

	return 0;

error_dma:
	cedrus_enc_h264_cleanup(cedrus_ctx);

	return ret;
}

/* Job */

static int cedrus_enc_h264_job_prepare(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct cedrus_enc_h264_state *state = &h264_ctx->state;
	struct cedrus_enc_h264_job *job = &cedrus_ctx->enc->job;
	struct v4l2_ctrl_handler *ctrl_handler = &cedrus_ctx->hdl;

	/* Sample a coherent state of the controls. */
	mutex_lock(ctrl_handler->lock);

	/* Use a single slot for each parameter. */
	job->seq_parameter_set_id = 0;
	job->pic_parameter_set_id = 0;

	/* Mark every frame as reference. */
	job->nal_ref_idc = 2;

	/* GOP */

	if (h264_ctx->gop_closure) {
		if (state->gop_index == 0)
			job->frame_type = CEDRUS_ENC_H264_FRAME_TYPE_IDR;
		else
			job->frame_type = CEDRUS_ENC_H264_FRAME_TYPE_P;
	} else {
		if (state->gop_index == 0)
			job->frame_type = CEDRUS_ENC_H264_FRAME_TYPE_IDR;
		else if (h264_ctx->gop_open_i_period > 0 &&
			 (state->gop_index % h264_ctx->gop_open_i_period) == 0)
			job->frame_type = CEDRUS_ENC_H264_FRAME_TYPE_I;
		else
			job->frame_type = CEDRUS_ENC_H264_FRAME_TYPE_P;
	}

	if (h264_ctx->force_key_frame) {
		job->frame_type = CEDRUS_ENC_H264_FRAME_TYPE_IDR;
		h264_ctx->force_key_frame = false;
	}

	state->gop_index++;

	if (h264_ctx->gop_closure)
		state->gop_index %= h264_ctx->gop_size;

	/* Identification */

	if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_IDR) {
		job->idr_pic_id = 0;
		state->frame_num = 0;
		state->pic_order_cnt_lsb = 0;

		if (h264_ctx->prepend_sps_pps_idr)
			state->step = CEDRUS_ENC_H264_STEP_SPS;
	}

	job->frame_num = state->frame_num;

	state->frame_num++;
	state->frame_num %= BIT(h264_ctx->log2_max_frame_num);

	job->pic_order_cnt_lsb = state->pic_order_cnt_lsb;

	state->pic_order_cnt_lsb += 2;
	state->pic_order_cnt_lsb %= BIT(h264_ctx->log2_max_pic_order_cnt_lsb);

	/* Profile/Level */

	job->profile_idc = cedrus_enc_h264_profile_idc(h264_ctx->profile);
	job->level_idc = cedrus_enc_h264_level_idc(h264_ctx->level);
	job->constraint_set_flags =
		cedrus_enc_h264_constraint_set_flags(h264_ctx->profile);

	/* Features */

	if (h264_ctx->entropy_mode == V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC) {
		job->entropy_coding_mode_flag = 1;

		if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_IDR ||
		    job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_I)
			job->cabac_init_idc = 0;
		else
			job->cabac_init_idc = 1;
	} else {
		job->entropy_coding_mode_flag = 0;
		job->cabac_init_idc = 0;
	}

	job->chroma_qp_index_offset = h264_ctx->chroma_qp_index_offset;

	job->disable_deblocking_filter_idc =
		cedrus_enc_h264_disable_deblocking_filter_idc(h264_ctx->loop_filter_mode);

	if (job->disable_deblocking_filter_idc != 1) {
		job->slice_alpha_c0_offset_div2 = h264_ctx->loop_filter_alpha;
		job->slice_beta_offset_div2 = h264_ctx->loop_filter_beta;
	}

	/* QP */

	switch (job->frame_type) {
	case CEDRUS_ENC_H264_FRAME_TYPE_IDR:
	case CEDRUS_ENC_H264_FRAME_TYPE_I:
		job->qp = h264_ctx->qp_i;
		break;
	case CEDRUS_ENC_H264_FRAME_TYPE_P:
		job->qp = h264_ctx->qp_p;
		break;
	}

	if (job->qp > h264_ctx->qp_max)
		job->qp = h264_ctx->qp_max;
	else if (job->qp < h264_ctx->qp_min)
		job->qp = h264_ctx->qp_min;

	/* Set initial QP to current QP with each new PPS. */
	if (state->step < CEDRUS_ENC_H264_STEP_SLICE)
		state->qp_init = job->qp;

	mutex_unlock(ctrl_handler->lock);

	return 0;
}

static void cedrus_enc_h264_job_configure_sps(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_enc_h264_job *job = &cedrus_ctx->enc->job;
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct v4l2_pix_format *pix_format =
		&cedrus_ctx->src_fmt;
	struct v4l2_fract *timeperframe = &cedrus_ctx->enc->timeperframe;
	struct v4l2_rect *selection = &cedrus_ctx->enc->selection;
	u32 crop_left, crop_right, crop_top, crop_bottom;
	u8 profile_idc = job->profile_idc;
	u8 header;

	/* Syntax element: Annex-B start code. */
	cedrus_enc_h264_coded_eptb(cedrus_ctx, 0);
	cedrus_enc_h264_coded_u32(cedrus_ctx, 0x1);
	cedrus_enc_h264_coded_eptb(cedrus_ctx, 1);

	header = cedrus_enc_h264_nalu_header(CENDRUS_ENC_H264_NALU_TYPE_SPS, 3);

	/* Syntax element: NALU header. */
	cedrus_enc_h264_coded_u8(cedrus_ctx, header);

	/* Syntax element: profile_idc. */
	cedrus_enc_h264_coded_u8(cedrus_ctx, job->profile_idc);

	/* Syntax elements: constraint_set*_flag, reserved_zero_2bits. */
	cedrus_enc_h264_coded_u8(cedrus_ctx, job->constraint_set_flags);

	/* Syntax element: level_idc. */
	cedrus_enc_h264_coded_u8(cedrus_ctx, job->level_idc);

	/* Syntax element: seq_parameter_set_id. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, job->seq_parameter_set_id);

	if (profile_idc == 100 || profile_idc == 110 || profile_idc == 122 ||
	    profile_idc == 244 || profile_idc == 44 || profile_idc == 83 ||
	    profile_idc == 86 || profile_idc == 118 || profile_idc == 128 ||
	    profile_idc == 138 || profile_idc == 139 || profile_idc == 134 ||
	    profile_idc == 135) {
		/* Syntax element: chroma_format_idc, always YUV 4:2:0 (1). */
		cedrus_enc_h264_coded_ue(cedrus_ctx, 1);

		/* Syntax element: bit_depth_luma_minus8. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

		/* Syntax element: bit_depth_chroma_minus8. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

		/* Syntax element: qpprime_y_zero_transform_bypass_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

		/* Syntax element: seq_scaling_matrix_present_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);
	}

	/* Syntax element: log2_max_frame_num_minus4. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, h264_ctx->log2_max_frame_num - 4);

	/* Syntax element: pic_order_cnt_type. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

	/* Syntax element: log2_max_pic_order_cnt_lsb_minus4. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, h264_ctx->log2_max_pic_order_cnt_lsb - 4);

	/* Syntax element: max_num_ref_frames. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, 1);

	/* Syntax element: gaps_in_frame_num_value_allowed_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: pic_width_in_mbs_minus1. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, h264_ctx->width_mbs - 1);

	/* Syntax element: pic_height_in_map_units_minus1. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, h264_ctx->height_mbs - 1);

	/* Syntax element: frame_mbs_only_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	/* Syntax element: direct_8x8_inference_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	if (selection->width != pix_format->width ||
	    selection->height != pix_format->height) {
		crop_left = selection->left;
		crop_right = pix_format->width - selection->width -
			     selection->left;
		crop_top = selection->top;
		crop_bottom = pix_format->height - selection->height -
			      selection->top;

		/* Syntax element: frame_cropping_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

		/* Syntax element: frame_crop_left_offset. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, crop_left / 2);

		/* Syntax element: frame_crop_right_offset. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, crop_right / 2);

		/* Syntax element: frame_crop_top_offset. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, crop_top / 2);

		/* Syntax element: frame_crop_bottom_offset. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, crop_bottom / 2);

	} else {
		/* Syntax element: frame_cropping_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);
	}

	/* Syntax element: vui_parameters_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	if (h264_ctx->vui_sar_enable) {
		u8 vui_sar_idc =
			cedrus_enc_h264_vui_sar_idc(h264_ctx->vui_sar_idc);

		/* Syntax element: aspect_ratio_info_present_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

		/* Syntax element: aspect_ratio_idc. */
		cedrus_enc_h264_coded_u8(cedrus_ctx, vui_sar_idc);

		if (h264_ctx->vui_sar_idc ==
		    V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_EXTENDED) {
			/* Syntax element: sar_width. */
			cedrus_enc_h264_coded_u16(cedrus_ctx,
						  h264_ctx->vui_ext_sar_width);

			/* Syntax element: sar_height. */
			cedrus_enc_h264_coded_u16(cedrus_ctx,
						  h264_ctx->vui_ext_sar_height);
		}
	} else {
		/* Syntax element: aspect_ratio_info_present_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);
	}

	/* Syntax element: overscan_info_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: video_signal_type_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: chroma_loc_info_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: timing_info_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	/* Syntax element: num_units_in_tick. */
	cedrus_enc_h264_coded_u32(cedrus_ctx, timeperframe->denominator);

	/* A frame requires two ticks in H.264. */
	/* Syntax element: time_scale. */
	cedrus_enc_h264_coded_u32(cedrus_ctx, timeperframe->numerator * 2);

	/* Syntax element: fixed_frame_rate_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	/* Syntax element: nal_hrd_parameters_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: vcl_hrd_parameters_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: pic_struct_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: bitstream_restriction_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: rbsp_stop_one_bit. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	cedrus_enc_h264_coded_align(cedrus_ctx);
}

static void cedrus_enc_h264_job_configure_pps(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_enc_h264_job *job = &cedrus_ctx->enc->job;
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct cedrus_enc_h264_state *state = &h264_ctx->state;
	u8 header;

	/* Syntax element: Annex-B start code. */
	cedrus_enc_h264_coded_eptb(cedrus_ctx, 0);
	cedrus_enc_h264_coded_u32(cedrus_ctx, 0x1);
	cedrus_enc_h264_coded_eptb(cedrus_ctx, 1);

	header = cedrus_enc_h264_nalu_header(CENDRUS_ENC_H264_NALU_TYPE_PPS, 3);

	/* Syntax element: NALU header. */
	cedrus_enc_h264_coded_u8(cedrus_ctx, header);

	/* Syntax element: pic_parameter_set_id. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, job->pic_parameter_set_id);

	/* Syntax element: seq_parameter_set_id. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, job->seq_parameter_set_id);

	/* Syntax element: entropy_coding_mode_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, job->entropy_coding_mode_flag);

	/* Syntax element: bottom_field_pic_order_in_frame_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: num_slice_groups_minus1. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

	/* Syntax element: num_ref_idx_l0_default_active_minus1. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

	/* Syntax element: num_ref_idx_l1_default_active_minus1. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

	/* Syntax element: weighted_pred_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: weighted_bipred_idc. */
	cedrus_enc_h264_coded_append(cedrus_ctx, 0, 2);

	/* Syntax element: pic_init_qp_minus26. */
	cedrus_enc_h264_coded_se(cedrus_ctx, state->qp_init - 26);

	/* Syntax element: pic_init_qs_minus26. */
	cedrus_enc_h264_coded_se(cedrus_ctx, state->qp_init - 26);

	/* Syntax element: chroma_qp_index_offset. */
	cedrus_enc_h264_coded_se(cedrus_ctx, job->chroma_qp_index_offset);

	/* Syntax element: deblocking_filter_control_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	/* Syntax element: constrained_intra_pred_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: redundant_pic_cnt_present_flag. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

	/* Syntax element: rbsp_stop_one_bit. */
	cedrus_enc_h264_coded_bit(cedrus_ctx, 1);

	cedrus_enc_h264_coded_align(cedrus_ctx);
}

static void
cedrus_enc_h264_job_configure_slice_header(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_enc_h264_job *job = &cedrus_ctx->enc->job;
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	struct cedrus_enc_h264_state *state = &h264_ctx->state;
	u8 slice_type;
	u8 nalu_type;
	u8 header;

	/* Syntax element: Annex-B start code. */
	cedrus_enc_h264_coded_eptb(cedrus_ctx, 0);
	cedrus_enc_h264_coded_u32(cedrus_ctx, 0x1);
	cedrus_enc_h264_coded_eptb(cedrus_ctx, 1);

	if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_IDR)
		nalu_type = CENDRUS_ENC_H264_NALU_TYPE_SLICE_IDR;
	else
		nalu_type = CENDRUS_ENC_H264_NALU_TYPE_SLICE_NON_IDR;

	header = cedrus_enc_h264_nalu_header(nalu_type, job->nal_ref_idc);

	/* Syntax element: NALU header. */
	cedrus_enc_h264_coded_u8(cedrus_ctx, header);

	/* Syntax element: first_mb_in_slice. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, 0);

	/* Syntax element: slice_type. */
	if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_IDR ||
	    job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_I)
		slice_type = CEDRUS_ENC_H264_SLICE_TYPE_I;
	else
		slice_type = CEDRUS_ENC_H264_SLICE_TYPE_P;

	cedrus_enc_h264_coded_ue(cedrus_ctx, slice_type);

	/* Syntax element: pic_parameter_set_id. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, job->pic_parameter_set_id);

	/* Syntax element: frame_num. */
	cedrus_enc_h264_coded_append(cedrus_ctx, job->frame_num,
				    h264_ctx->log2_max_frame_num);

	if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_IDR) {
		/* Syntax element: idr_pic_id. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, job->idr_pic_id);
	}

	if (h264_ctx->pic_order_cnt_type == 0) {
		/* Syntax element: pic_order_cnt_lsb. */
		cedrus_enc_h264_coded_append(cedrus_ctx, job->pic_order_cnt_lsb,
					    h264_ctx->log2_max_pic_order_cnt_lsb);
	}

	if (slice_type == CEDRUS_ENC_H264_SLICE_TYPE_P) {
		/* Syntax element: num_ref_idx_active_override_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

		/* Syntax element: ref_pic_list_modification_flag_l0. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);
	}

	/* XXX: only for pictures marked as reference. */
	if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_IDR) {
		/* Syntax element: no_output_of_prior_pics_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);

		/* Syntax element: long_term_reference_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);
	} else {
		/* Syntax element: adaptive_ref_pic_marking_mode_flag. */
		cedrus_enc_h264_coded_bit(cedrus_ctx, 0);
	}

	if (slice_type != CEDRUS_ENC_H264_SLICE_TYPE_I &&
	    job->entropy_coding_mode_flag) {
		/* Syntax element: cabac_init_idc. */
		cedrus_enc_h264_coded_ue(cedrus_ctx, job->cabac_init_idc);
	}

	/* Syntax element: slice_qp_delta. */
	cedrus_enc_h264_coded_se(cedrus_ctx, job->qp - state->qp_init);

	/* Syntax element: disable_deblocking_filter_idc. */
	cedrus_enc_h264_coded_ue(cedrus_ctx, job->disable_deblocking_filter_idc);

	if (job->disable_deblocking_filter_idc != 1) {
		/* Syntax element: slice_alpha_c0_offset_div2. */
		cedrus_enc_h264_coded_se(cedrus_ctx, job->slice_alpha_c0_offset_div2);

		/* Syntax element: slice_beta_offset_div2. */
		cedrus_enc_h264_coded_se(cedrus_ctx, job->slice_beta_offset_div2);
	}
}

static int cedrus_enc_h264_job_configure_headers(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	struct cedrus_enc_h264_context *h264_ctx = &ctx->enc->h264;
	struct cedrus_enc_h264_state *state = &h264_ctx->state;
	bool active = true;

	/* Keep emulation-prevention 0x3 byte enabled for RBSP; disabled only around start codes. */
	cedrus_enc_h264_coded_eptb(ctx, 1);

	while (active && !ctx->enc->job.header_error) {
		switch (state->step) {
		case CEDRUS_ENC_H264_STEP_START:
			state->step = CEDRUS_ENC_H264_STEP_SPS;
			break;
		case CEDRUS_ENC_H264_STEP_SPS:
			cedrus_enc_h264_job_configure_sps(ctx);
			state->step = CEDRUS_ENC_H264_STEP_PPS;
			break;
		case CEDRUS_ENC_H264_STEP_PPS:
			cedrus_enc_h264_job_configure_pps(ctx);
			state->step = CEDRUS_ENC_H264_STEP_SLICE;
			break;
		case CEDRUS_ENC_H264_STEP_SLICE:
			cedrus_enc_h264_job_configure_slice_header(ctx);
			active = false;
			break;
		}
	}

	if (ctx->enc->job.header_error)
		return ctx->enc->job.header_error;

	/* Enable emulation-prevention 0x3 byte. */
	cedrus_enc_h264_coded_eptb(ctx, 1);

	/* Wait for sync idle. */
	return cedrus_poll(dev, VE_RESET_REG,
			   VE_RESET_CACHE_SYNC_IDLE | VE_RESET_SYNC_IDLE);
}

static int cedrus_enc_h264_job_configure(struct cedrus_ctx *cedrus_ctx)
{
	struct cedrus_dev *dev = cedrus_ctx->dev;
	struct cedrus_enc_h264_job *job = &cedrus_ctx->enc->job;
	struct cedrus_enc_h264_context *h264_ctx = &cedrus_ctx->enc->h264;
	const struct cedrus_enc_h264_buffer *frame =
		&h264_ctx->frames[h264_ctx->next_frame];
	const struct cedrus_enc_h264_buffer *previous = h264_ctx->have_reference ?
		&h264_ctx->frames[h264_ctx->next_frame ^ 1] : frame;
	struct v4l2_pix_format *pix_format =
		&cedrus_ctx->src_fmt;
	unsigned int stride_mbs_div_48;
	unsigned int luma_size;
	u32 size = cedrus_ctx->dst_fmt.sizeimage;
	dma_addr_t addr = cedrus_ctx->enc->bitstream.address;
	u32 value;
	int ret;

	cedrus_write(dev, VE_ENC_AVC_STARTTRIG_REG, 0);

	/* Configure coded buffer. */

	cedrus_write(dev, VE_ENC_AVC_STM_BIT_OFFSET_REG, 0);

	cedrus_write(dev, VE_ENC_AVC_STM_START_ADDR_REG, addr >> dev->enc_addr_shift);
	cedrus_write(dev, VE_ENC_AVC_STM_END_ADDR_REG, (addr + size - 1) >> dev->enc_addr_shift);

	cedrus_write(dev, VE_ENC_AVC_STM_BIT_MAX_REG, size * 8);

	cedrus_write(dev, VE_ENC_AVC_STM_BIT_LEN_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_HEADER_BITS_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_RESIDUAL_BITS_REG, 0);

	/* Produce H.264 headers. */

	job->header_error = 0;
	ret = cedrus_enc_h264_job_configure_headers(cedrus_ctx);
	if (ret)
		return ret;

	/* Configure macroblock info buffer. */

	cedrus_write(dev, VE_ENC_AVC_MB_INFO_ADDR_REG, h264_ctx->mb_info_dma >> dev->enc_addr_shift);

	/* Clear motion vector buffer. */

	cedrus_write(dev, VE_ENC_AVC_MV_BUF_ADDR_REG, h264_ctx->mv_buf_dma >> dev->enc_addr_shift);

	/* Configure reconstruction buffer. */

	cedrus_write(dev, VE_ENC_AVC_REC_ADDR_Y_REG, frame->rec_dma >> dev->enc_addr_shift);
	cedrus_write(dev, VE_ENC_AVC_REC_ADDR_C_REG, (frame->rec_dma +
		     frame->rec_luma_size) >> dev->enc_addr_shift);

	if (job->frame_type == CEDRUS_ENC_H264_FRAME_TYPE_P) {
		addr = previous->rec_dma;
		luma_size = previous->rec_luma_size;
	} else {
		/* XXX: is this really needed? */
		addr = frame->rec_dma;
		luma_size = frame->rec_luma_size;
	}

	cedrus_write(dev, VE_ENC_AVC_REF0_ADDR_Y_REG, addr >> dev->enc_addr_shift);
	cedrus_write(dev, VE_ENC_AVC_REF0_ADDR_C_REG, (addr + luma_size) >> dev->enc_addr_shift);

	/* Configure subpixel buffers. */

	cedrus_write(dev, VE_ENC_AVC_SUBPIX_ADDR_NEW_REG,
		     frame->subpix_dma >> dev->enc_addr_shift);
	cedrus_write(dev, VE_ENC_AVC_SUBPIX_ADDR_LAST_REG,
		     previous->subpix_dma >> dev->enc_addr_shift);

	/* Configure deblocking filter buffer. */

	cedrus_write(dev, VE_ENC_AVC_DEBLK_ADDR_REG, h264_ctx->deblk_dma >> dev->enc_addr_shift);
	cedrus_write(dev, VE_ENGINE_ENC_H264_BASE + 0x9c, h264_ctx->aux_b9c_dma >> dev->enc_addr_shift);

	/* Configure cyclic intra refresh. */

	cedrus_write(dev, VE_ENC_AVC_CYCLIC_INTRA_REFRESH_REG, 0);

	/* Configure encode parameters. */

	/*
	 * Frame num is always set to 0 here, regardless of the slice header
	 * element value.
	 */
	value = VE_ENC_AVC_PARA0_FRAME_NUM(0) |
		VE_ENC_AVC_PARA0_BETA_OFFSET_DIV2(job->slice_beta_offset_div2) |
		VE_ENC_AVC_PARA0_ALPHA_OFFSET_DIV2(job->slice_alpha_c0_offset_div2) |
		VE_ENC_AVC_PARA0_FIX_MODE_NUM(job->cabac_init_idc) |
		VE_ENC_AVC_PARA0_REF_PIC_TYPE_FRAME |
		VE_ENC_AVC_PARA0_PIC_TYPE_FRAME;

	if (job->entropy_coding_mode_flag)
		value |= VE_ENC_AVC_PARA0_ENTROPY_CODING_CABAC;
	else
		value |= VE_ENC_AVC_PARA0_ENTROPY_CODING_CAVLC;

	switch (job->frame_type) {
	case CEDRUS_ENC_H264_FRAME_TYPE_IDR:
	case CEDRUS_ENC_H264_FRAME_TYPE_I:
		value |= VE_ENC_AVC_PARA0_SLICE_TYPE_I;
		break;
	case CEDRUS_ENC_H264_FRAME_TYPE_P:
		value |= VE_ENC_AVC_PARA0_SLICE_TYPE_P;
		break;
	}

	cedrus_write(dev, VE_ENC_AVC_PARA0_REG, value);

	stride_mbs_div_48 = DIV_ROUND_UP(pix_format->bytesperline / 16, 48);

	cedrus_write(dev, VE_ENC_AVC_PARA1_REG,
		     BIT(27) | /* VE_ENC_AVC_PARA1_8X8_TRANS_DIS for Baseline/Main */
		     VE_ENC_AVC_PARA1_QP_CHROMA_OFFSET0(job->chroma_qp_index_offset) |
		     VE_ENC_AVC_PARA1_STRIDE_MBS_DIV_48(stride_mbs_div_48) |
		     VE_ENC_AVC_PARA1_RC_MODE_FIXED |
		     VE_ENC_AVC_PARA1_FIXED_QP(job->qp));

	cedrus_write(dev, VE_ENC_AVC_PARA2_REG, 0);

	/* Dynamic motion estimation is disabled. */
	cedrus_write(dev, VE_ENC_AVC_DYNAMIC_ME_PAR0_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_DYNAMIC_ME_PAR1_REG, 0);

	/* Configure rate-control parameters. */

	cedrus_write(dev, VE_ENC_AVC_RC_INIT_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_RC_MAD_TH0_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_RC_MAD_TH1_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_RC_MAD_TH2_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_RC_MAD_TH3_REG, 0);

	/* Configure motion estimation parameters. */

	cedrus_write(dev, VE_ENC_AVC_ME_PARA_REG,
		     VE_ENC_AVC_ME_PARA_WB_MV_INFO_DIS |
		     VE_ENC_AVC_ME_PARA_FME_SEARCH_LEVEL(2));

	/* Clear statistics. */

	cedrus_write(dev, VE_ENC_AVC_MAD_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_OVERTIME_MB_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_ME_INFO_REG, 0);

	return 0;
}

static void cedrus_enc_h264_job_trigger(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;

	/* Enable interrupt. */

	cedrus_write(dev, VE_ENC_AVC_INT_EN_REG,
		     VE_ENC_AVC_INT_EN_STALL |
		     VE_ENC_AVC_INT_EN_FINISH);

	/* Trigger encode start. */

	cedrus_write(dev, VE_ENC_AVC_STARTTRIG_REG,
		     VE_ENC_AVC_STARTTRIG_ENCODE_MODE_H264 |
		     VE_ENC_AVC_STARTTRIG_TYPE_ENC_START);
}

static enum vb2_buffer_state cedrus_enc_h264_job_finish(struct cedrus_ctx *ctx,
						      enum vb2_buffer_state state)
{
	struct cedrus_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *v4l2_buffer = ctx->enc->dst_buf;
	struct vb2_buffer *vb2_buffer = &v4l2_buffer->vb2_buf;
	struct cedrus_enc_h264_job *job = &ctx->enc->job;
	struct cedrus_enc_h264_context *enc = &ctx->enc->h264;
	u32 length;

	if (state != VB2_BUF_STATE_DONE)
		goto no_payload;

	length = cedrus_read(dev, VE_ENC_AVC_STM_BIT_LEN_REG);
	if (!length || length % 8 || length / 8 > ctx->dst_fmt.sizeimage)
		goto no_payload;
	if (cedrus_enc_copy_stage(&ctx->enc->bitstream, vb2_buffer,
				  length / 8, DMA_TO_DEVICE))
		goto no_payload;
	vb2_set_plane_payload(vb2_buffer, 0, length / 8);
	enc->next_frame ^= 1;
	enc->have_reference = true;

	switch (job->frame_type) {
	case CEDRUS_ENC_H264_FRAME_TYPE_IDR:
	case CEDRUS_ENC_H264_FRAME_TYPE_I:
		v4l2_buffer->flags |= V4L2_BUF_FLAG_KEYFRAME;
		break;
	case CEDRUS_ENC_H264_FRAME_TYPE_P:
		v4l2_buffer->flags |= V4L2_BUF_FLAG_PFRAME;
		break;
	}
	return VB2_BUF_STATE_DONE;

no_payload:
	vb2_set_plane_payload(vb2_buffer, 0, 0);
	return VB2_BUF_STATE_ERROR;
}

/* IRQ */

static int cedrus_enc_h264_irq_status(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	u32 status;

	status = cedrus_read(dev, VE_ENC_AVC_STATUS_REG);
	if (!(status & VE_ENC_AVC_STATUS_MASK))
		return CEDRUS_IRQ_NONE;

	if ((status & VE_ENC_AVC_STATUS_MASK) == VE_ENC_AVC_STATUS_FINISH)
		return CEDRUS_IRQ_OK;

	return CEDRUS_IRQ_ERROR;
}

static void cedrus_enc_h264_irq_clear(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;

	cedrus_write(dev, VE_ENC_AVC_STATUS_REG, VE_ENC_AVC_STATUS_MASK);
}

static void cedrus_enc_h264_irq_disable(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;

	cedrus_write(dev, VE_ENC_AVC_INT_EN_REG, 0);
}

int cedrus_enc_stop_dma(struct cedrus_dev *dev)
{
	u32 idle = VE_RESET_CACHE_SYNC_IDLE | VE_RESET_SYNC_IDLE;
	u32 value;

	cedrus_write(dev, VE_ENC_AVC_INT_EN_REG, 0);
	cedrus_write(dev, VE_ENC_AVC_STATUS_REG, VE_ENC_AVC_STATUS_MASK);
	value = cedrus_read(dev, VE_RESET_REG);
	cedrus_write(dev, VE_RESET_REG, value | VE_RESET_ENC_REQ_MASK_EN);

	/* Confirm the posted mask write and drain both parts of the VE. */
	return cedrus_poll(dev, VE_RESET_REG, VE_RESET_ENC_REQ_MASK_EN | idle);
}

static const struct v4l2_ctrl_config cedrus_enc_h264_ctrl_configs[] = {
	/* Queue */

	{
		.id		= V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
		.step		= 1,
		.min		= 1,
		.max		= 32,
		.def		= 1,
		.flags		= V4L2_CTRL_FLAG_VOLATILE,
	},

	/* Bitstream */

	{
		.id		= V4L2_CID_MPEG_VIDEO_HEADER_MODE,
		.min		= V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
		.max		= V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
		.def		= V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE,
		.min		= V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE,
		.max		= V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE,
		.def		= V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR,
		.step		= 1,
		.min		= 0,
		.max		= 1,
		.def		= 0,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_FRAME_SKIP_MODE,
		.min		= V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_DISABLED,
		.max		= V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_DISABLED,
		.def		= V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_DISABLED,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_ENABLE,
		.def		= 0,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_IDC,
		.min		= V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_UNSPECIFIED,
		.max		= V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_EXTENDED,
		.def		= V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_UNSPECIFIED,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_WIDTH,
		.step		= 1,
		.min		= 1,
		.max		= USHRT_MAX,
		.def		= 1,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_HEIGHT,
		.step		= 1,
		.min		= 1,
		.max		= USHRT_MAX,
		.def		= 1,
		.ops		= &cedrus_enc_ctrl_ops,
	},

	/* Profile/Level */

	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.min		= V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
		.max		= V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
		.def		= V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
		.menu_skip_mask	= BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_PREDICTIVE) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10_INTRA) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422_INTRA) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_INTRA) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CAVLC_444_INTRA) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_BASELINE) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_HIGH) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_HIGH_INTRA) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH) |
				  BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH),
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.min		= V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.max		= V4L2_MPEG_VIDEO_H264_LEVEL_6_2,
		.def		= V4L2_MPEG_VIDEO_H264_LEVEL_3_1,
		.ops		= &cedrus_enc_ctrl_ops,
	},

	/* Features */

	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
		.min		= V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC,
		.max		= V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC,
		.def		= V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_CHROMA_QP_INDEX_OFFSET,
		.step		= 1,
		.min		= 0,
		.max		= 7,
		.def		= 4,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE,
		.min		= V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED,
		.max		= V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED_AT_SLICE_BOUNDARY,
		.def		= V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA,
		.step		= 1,
		.min		= -6,
		.max		= 6,
		.def		= 0,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA,
		.step		= 1,
		.min		= -6,
		.max		= 6,
		.def		= 0,
		.ops		= &cedrus_enc_ctrl_ops,
	},

	/* Quality and Rate Control */

	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
		.step		= 1,
		.min		= 0,
		.max		= 51,
		.def		= 10,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
		.step		= 1,
		.min		= 0,
		.max		= 51,
		.def		= 40,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
		.step		= 1,
		.min		= 0,
		.max		= 51,
		.def		= 26,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
		.step		= 1,
		.min		= 0,
		.max		= 51,
		.def		= 28,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_GOP_CLOSURE,
		.def		= 1,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_GOP_SIZE,
		.step		= 1,
		.min		= 1,
		.max		= USHRT_MAX,
		.def		= 12,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_H264_I_PERIOD,
		.step		= 1,
		.min		= 1,
		.max		= USHRT_MAX,
		.def		= 12,
		.ops		= &cedrus_enc_ctrl_ops,
	},
	{
		.id		= V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
		.ops		= &cedrus_enc_ctrl_ops,
	},
};

static const struct v4l2_frmsize_stepwise cedrus_enc_h264_frmsize = {
	.min_width	= 16,
	.max_width	= 4096,
	.step_width	= 16,

	.min_height	= 16,
	.max_height	= 4096,
	.step_height	= 16,
};


/* Controls */

static int cedrus_enc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct cedrus_ctx *ctx = ctrl->priv;

	return cedrus_enc_h264_ctrl_prepare(ctx, ctrl);
}

static int cedrus_enc_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct cedrus_ctx *ctx = ctrl->priv;

	return cedrus_enc_h264_ctrl_validate(ctx, ctrl);
}

static const struct v4l2_ctrl_ops cedrus_enc_ctrl_ops = {
	.s_ctrl		= cedrus_enc_s_ctrl,
	.try_ctrl	= cedrus_enc_try_ctrl,
};

/* Hardware configuration */

static void cedrus_enc_mode_configure(struct cedrus_dev *dev)
{
	u32 value;

	/* Disable encoder. */
	value = cedrus_read(dev, VE_MODE);
	value &= ~(VE_MODE_ENC_ENABLE | VE_MODE_ENC_ISP_ENABLE);
	value |= VE_MODE_DISABLED;
	cedrus_write(dev, VE_MODE, value);

	/* Reset encoder. */
	value = cedrus_read(dev, VE_RESET_REG);
	value |= VE_RESET_ENCODER_RESET;
	cedrus_write(dev, VE_RESET_REG, value);

	value = cedrus_read(dev, VE_RESET_REG);
	value &= ~(VE_RESET_ENCODER_RESET | VE_RESET_ENC_REQ_MASK_EN);
	cedrus_write(dev, VE_RESET_REG, value);

	/* Enable encoder (clearing reset-default VE_MODE_RAMPD). */
	value = VE_MODE_REC_WR_MODE_2MB |
		VE_MODE_DDR_MODE_BW_128 |
		VE_MODE_ENC_ENABLE |
		VE_MODE_ENC_ISP_ENABLE |
		VE_MODE_DISABLED;
	cedrus_write(dev, VE_MODE, value);
}

static int cedrus_enc_check_buffers(struct cedrus_ctx *ctx, dma_addr_t *luma,
				   dma_addr_t *chroma)
{
	const struct v4l2_pix_format *pix = &ctx->src_fmt;
	struct vb2_buffer *src = &ctx->enc->src_buf->vb2_buf;
	struct vb2_buffer *dst = &ctx->enc->dst_buf->vb2_buf;
	const struct cedrus_enc_dma_buffer *input = &ctx->enc->input;
	const struct cedrus_enc_dma_buffer *bitstream = &ctx->enc->bitstream;
	size_t luma_size = (size_t)pix->bytesperline * pix->height;
	u32 coded_size = ctx->dst_fmt.sizeimage;
	unsigned int coded_align = 1U << ctx->dev->enc_addr_shift;
	dma_addr_t coded = bitstream->address;

	if (!input->cpu || !bitstream->cpu ||
	    pix->bytesperline % 16 || !luma_size ||
	    pix->sizeimage < luma_size + luma_size / 2 ||
	    pix->sizeimage > input->size ||
	    pix->sizeimage > vb2_plane_size(src, 0) ||
	    coded_size < SZ_64K || coded_size > U32_MAX / 8 ||
	    coded_size > bitstream->size ||
	    coded_size > vb2_plane_size(dst, 0) ||
	    !IS_ALIGNED(coded, coded_align) || !IS_ALIGNED(coded_size, coded_align))
		return -EINVAL;

	*luma = input->address;
	if (!cedrus_enc_dma_span_fits(*luma, pix->sizeimage) ||
	    !cedrus_enc_dma_span_fits(coded, coded_size))
		return -ERANGE;
	*chroma = *luma + luma_size;
	return 0;
}

static void cedrus_enc_picture_configure(struct cedrus_ctx *ctx, dma_addr_t luma,
					dma_addr_t chroma)
{
	struct cedrus_dev *dev = ctx->dev;
	struct v4l2_pix_format *pix = &ctx->src_fmt;
	unsigned int width_mbs, height_mbs, stride_mbs;
	unsigned int w_units, h_units;

	width_mbs = DIV_ROUND_UP(pix->width, 16);
	height_mbs = DIV_ROUND_UP(pix->height, 16);

	w_units = dev->enc_size_8px ? width_mbs * 2 : width_mbs;
	h_units = dev->enc_size_8px ? height_mbs * 2 : height_mbs;

	cedrus_write(dev, VE_ISP_PIC_INFO_REG,
		     VE_ISP_PIC_INFO_WIDTH_MBS(w_units) |
		     VE_ISP_PIC_INFO_HEIGHT_MBS(h_units));

	cedrus_write(dev, VE_ISP_SCALER_SIZE_REG,
		     VE_ISP_SCALER_SIZE_HEIGHT_MBS(h_units) |
		     VE_ISP_SCALER_SIZE_WIDTH_MBS(w_units));

	if (dev->enc_size_8px)
		cedrus_write(dev, VE_ENGINE_ENC_H264_BASE + 0x0,
			     VE_ISP_PIC_INFO_WIDTH_MBS(w_units) |
			     VE_ISP_PIC_INFO_HEIGHT_MBS(h_units));

	stride_mbs = pix->bytesperline / 16;
	cedrus_write(dev, VE_ISP_PIC_STRIDE0_REG,
		     VE_ISP_PIC_STRIDE0_INPUT_STRIDE_MBS(stride_mbs));

	cedrus_write(dev, VE_ISP_CTRL_REG,
		     VE_ISP_CTRL_FORMAT_YUV420SP |
		     VE_ISP_CTRL_ROTATION_0 |
		     VE_ISP_CTRL_COLORSPACE_BT601);

	cedrus_write(dev, VE_ISP_INPUT_LUMA_ADDR_REG, luma);
	cedrus_write(dev, VE_ISP_INPUT_CHROMA0_ADDR_REG, chroma);
}

/* M2M Job & IRQ */

static void cedrus_enc_bufs_sequence(struct cedrus_ctx *ctx)
{
	ctx->enc->src_buf->sequence = ctx->enc->sequence_out++;
	ctx->enc->dst_buf->sequence = ctx->enc->sequence_cap++;
}

static const struct v4l2_event cedrus_enc_eos_event = {
	.type = V4L2_EVENT_EOS,
};

/* Queue the EOS event once per drain. Called with drain_lock held. */
static void cedrus_enc_queue_eos(struct cedrus_ctx *ctx)
{
	lockdep_assert_held(&ctx->enc->drain_lock);

	if (ctx->enc->eos_sent)
		return;

	ctx->enc->eos_sent = true;
	v4l2_event_queue_fh(&ctx->fh, &cedrus_enc_eos_event);
}

/*
 * The m2m helpers complete the next queued capture buffer as an empty
 * LAST buffer themselves when a drain ends without a pending source
 * buffer. Give it the next capture sequence number before they do.
 * Called with drain_lock held.
 */
static void cedrus_enc_prepare_helper_last_buf(struct cedrus_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst_buf;

	lockdep_assert_held(&ctx->enc->drain_lock);

	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (dst_buf)
		dst_buf->sequence = ctx->enc->sequence_cap++;
}

/*
 * Finish the current job: return the source and destination buffers
 * and, when the session was stopped while draining, flag the encoded
 * buffer as LAST, queue the EOS event and mark the driver as stopped.
 *
 * The last-buffer check and the buffer removal must be atomic with
 * respect to ENCODER_CMD STOP, otherwise STOP can pick the in-flight
 * source buffer as the last one after the check and the drain never
 * completes.
 */
static void cedrus_enc_job_done(struct cedrus_ctx *ctx, enum vb2_buffer_state state)
{
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	unsigned long flags;
	bool last = false;

	/* Return no stale payload from the error and watchdog paths. */
	if (state != VB2_BUF_STATE_DONE) {
		vb2_set_plane_payload(&ctx->enc->dst_buf->vb2_buf, 0, 0);
		cedrus_enc_h264_reset_stream(ctx);
	}

	spin_lock_irqsave(&ctx->enc->drain_lock, flags);

	cedrus_enc_bufs_sequence(ctx);

	if (v4l2_m2m_is_last_draining_src_buf(m2m_ctx, ctx->enc->src_buf)) {
		ctx->enc->dst_buf->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m_ctx);
		last = true;
	}

	v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev, m2m_ctx, state);

	/* Signal EOS only once the LAST buffer can be dequeued. */
	if (last)
		cedrus_enc_queue_eos(ctx);

	spin_unlock_irqrestore(&ctx->enc->drain_lock, flags);
}

static void cedrus_enc_complete(struct cedrus_ctx *ctx, enum vb2_buffer_state state)
{
	struct cedrus_dev *dev = ctx->dev;

	lockdep_assert_held(&dev->h618_job_lock);
	dev->h618_job = NULL;
	if (cedrus_enc_stop_dma(dev)) {
		dev_err(dev->dev, "encoder DMA did not stop, retaining buffers\n");
		cedrus_h618_dma_retain(ctx);
		state = VB2_BUF_STATE_ERROR;
	} else {
		state = cedrus_enc_h264_job_finish(ctx, state);
		cedrus_engine_disable(dev);
	}
	cedrus_enc_job_done(ctx, state);
}

void cedrus_enc_device_run(struct cedrus_ctx *ctx)
{
	struct cedrus_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	dma_addr_t luma, chroma;
	int ret;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	ctx->enc->src_buf = src_buf;
	ctx->enc->dst_buf = dst_buf;

	if (unlikely(READ_ONCE(dev->h618_retained_dma))) {
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		goto err;
	}

	v4l2_m2m_buf_copy_metadata(src_buf, dst_buf, true);

	ret = cedrus_enc_check_buffers(ctx, &luma, &chroma);
	if (ret)
		goto err;

	ret = cedrus_enc_copy_stage(&ctx->enc->input, &src_buf->vb2_buf,
				    ctx->src_fmt.sizeimage, DMA_FROM_DEVICE);
	if (ret)
		goto err;

	ret = cedrus_enc_h264_job_prepare(ctx);
	if (ret)
		goto err;

	ret = cedrus_poll(dev, VE_RESET_REG,
			   VE_RESET_CACHE_SYNC_IDLE | VE_RESET_SYNC_IDLE);
	if (ret) {
		cedrus_enc_complete(ctx, VB2_BUF_STATE_ERROR);
		return;
	}

	cedrus_enc_mode_configure(dev);
	cedrus_enc_picture_configure(ctx, luma, chroma);
	ret = cedrus_enc_h264_job_configure(ctx);
	if (ret) {
		cedrus_enc_complete(ctx, VB2_BUF_STATE_ERROR);
		return;
	}

	cedrus_enc_h264_irq_clear(ctx);
	cedrus_read(dev, VE_ENC_AVC_STATUS_REG);
	dev->h618_job = ctx;
	schedule_delayed_work(&dev->watchdog_work, msecs_to_jiffies(2000));
	cedrus_enc_h264_job_trigger(ctx);

	return;

err:
	cedrus_enc_job_done(ctx, VB2_BUF_STATE_ERROR);
}

void cedrus_enc_watchdog(struct cedrus_ctx *ctx)
{
	cedrus_enc_complete(ctx, VB2_BUF_STATE_ERROR);
}

void cedrus_enc_abort(void *priv)
{
	struct cedrus_ctx *ctx = priv;
	struct cedrus_dev *dev = ctx->dev;

	if (!ctx->is_encoder)
		return;

	mutex_lock(&dev->h618_job_lock);
	if (dev->h618_job == ctx && cancel_delayed_work(&dev->watchdog_work))
		cedrus_enc_complete(ctx, VB2_BUF_STATE_ERROR);
	mutex_unlock(&dev->h618_job_lock);
}

irqreturn_t cedrus_enc_irq(struct cedrus_ctx *ctx)
{
	int status;

	status = cedrus_enc_h264_irq_status(ctx);
	if (status == CEDRUS_IRQ_NONE)
		return IRQ_NONE;

	if (!cancel_delayed_work(&ctx->dev->watchdog_work)) {
		cedrus_enc_h264_irq_disable(ctx);
		cedrus_enc_h264_irq_clear(ctx);
		cedrus_read(ctx->dev, VE_ENC_AVC_STATUS_REG);
		return IRQ_HANDLED;
	}

	cedrus_enc_complete(ctx, status == CEDRUS_IRQ_ERROR ?
			    VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);

	return IRQ_HANDLED;
}

/* Format helpers */

static void cedrus_enc_prepare_src_fmt(struct v4l2_pix_format *pix)
{
	unsigned int width = pix->width;
	unsigned int height = pix->height;
	unsigned int bytesperline = pix->bytesperline;

	v4l2_apply_frmsize_constraints(&width, &height,
				       &cedrus_enc_h264_frmsize);

	if (bytesperline < width || bytesperline > (32 * width))
		bytesperline = width;

	bytesperline = ALIGN(bytesperline, 16);

	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->width = width;
	pix->height = height;
	pix->bytesperline = bytesperline;
	pix->sizeimage = bytesperline * height * 3 / 2;
	pix->field = V4L2_FIELD_NONE;
}

/*
 * Without a size request, half the size of the source frame. The VE reads
 * outside of coded buffers of a page or less, so never less than 64 KiB.
 */
static u32 cedrus_enc_coded_size(struct cedrus_ctx *ctx, u32 request)
{
	unsigned int align = 1U << ctx->dev->enc_addr_shift;
	u32 limit = round_down(U32_MAX / 8, align);

	if (!request)
		request = PAGE_ALIGN(ctx->src_fmt.width * ctx->src_fmt.height * 3 / 4);

	return ALIGN(clamp_t(u32, request, SZ_64K, limit), align);
}

static void cedrus_enc_prepare_dst_fmt(struct cedrus_ctx *ctx,
				       struct v4l2_pix_format *pix)
{
	pix->pixelformat = V4L2_PIX_FMT_H264;
	pix->width = ctx->src_fmt.width;
	pix->height = ctx->src_fmt.height;
	pix->bytesperline = 0;
	pix->sizeimage = cedrus_enc_coded_size(ctx, pix->sizeimage);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = ctx->src_fmt.colorspace;
	pix->xfer_func = ctx->src_fmt.xfer_func;
	pix->ycbcr_enc = ctx->src_fmt.ycbcr_enc;
	pix->quantization = ctx->src_fmt.quantization;
}

static void cedrus_enc_reset_selection(struct cedrus_ctx *ctx)
{
	ctx->enc->selection.left = 0;
	ctx->enc->selection.top = 0;
	ctx->enc->selection.width = ctx->src_fmt.width;
	ctx->enc->selection.height = ctx->src_fmt.height;
}

/* V4L2 IOCTLs */

static int cedrus_enc_querycap(struct file *file, void *priv,
			       struct v4l2_capability *cap)
{
	strscpy(cap->driver, CEDRUS_NAME, sizeof(cap->driver));
	strscpy(cap->card, CEDRUS_NAME "-enc", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info),
		 "platform:%s", CEDRUS_NAME);

	return 0;
}

static int cedrus_enc_enum_fmt_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int cedrus_enc_enum_fmt_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_H264;
	f->flags = V4L2_FMT_FLAG_COMPRESSED |
		   V4L2_FMT_FLAG_ENC_CAP_FRAME_INTERVAL;
	return 0;
}

static int cedrus_enc_g_fmt_out(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);

	f->fmt.pix = ctx->src_fmt;
	return 0;
}

static int cedrus_enc_g_fmt_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);

	f->fmt.pix = ctx->dst_fmt;
	return 0;
}

static int cedrus_enc_try_fmt_out(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	cedrus_enc_prepare_src_fmt(&f->fmt.pix);
	return 0;
}

static int cedrus_enc_try_fmt_cap(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);

	cedrus_enc_prepare_dst_fmt(ctx, &f->fmt.pix);
	return 0;
}

static int cedrus_enc_s_fmt_out(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);

	if (vb2_is_busy(vq))
		return -EBUSY;

	cedrus_enc_prepare_src_fmt(&f->fmt.pix);
	ctx->src_fmt = f->fmt.pix;
	cedrus_enc_reset_selection(ctx);

	/*
	 * A size left to the driver follows the new resolution, but not
	 * while CAPTURE buffers are allocated: they were sized for the
	 * current sizeimage, and QBUF rejects buffers below it.
	 */
	if (!vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		ctx->dst_fmt.sizeimage = ctx->enc->coded_size_request;
	cedrus_enc_prepare_dst_fmt(ctx, &ctx->dst_fmt);

	return 0;
}

static int cedrus_enc_s_fmt_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->enc->coded_size_request = f->fmt.pix.sizeimage;
	cedrus_enc_prepare_dst_fmt(ctx, &f->fmt.pix);
	ctx->dst_fmt = f->fmt.pix;

	return 0;
}

static int cedrus_enc_enum_framesizes(struct file *file, void *priv,
				      struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index > 0)
		return -EINVAL;

	if (fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
	    fsize->pixel_format != V4L2_PIX_FMT_H264)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = cedrus_enc_h264_frmsize;

	return 0;
}

static int cedrus_enc_enum_frameintervals(struct file *file, void *priv,
					  struct v4l2_frmivalenum *fival)
{
	if (fival->index > 0)
		return -EINVAL;

	if (fival->pixel_format != V4L2_PIX_FMT_NV12 &&
	    fival->pixel_format != V4L2_PIX_FMT_H264)
		return -EINVAL;

	if (fival->width < cedrus_enc_h264_frmsize.min_width ||
	    fival->width > cedrus_enc_h264_frmsize.max_width ||
	    fival->height < cedrus_enc_h264_frmsize.min_height ||
	    fival->height > cedrus_enc_h264_frmsize.max_height)
		return -EINVAL;

	fival->type = V4L2_FRMIVAL_TYPE_CONTINUOUS;
	fival->stepwise.min.numerator = 1;
	fival->stepwise.min.denominator = USHRT_MAX;
	fival->stepwise.max.numerator = USHRT_MAX;
	fival->stepwise.max.denominator = 1;
	fival->stepwise.step.numerator = 1;
	fival->stepwise.step.denominator = 1;

	return 0;
}

static int cedrus_enc_g_selection(struct file *file, void *priv,
				  struct v4l2_selection *s)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(s->type))
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->src_fmt.width;
		s->r.height = ctx->src_fmt.height;
		return 0;
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->enc->selection;
		return 0;
	default:
		return -EINVAL;
	}
}

static int cedrus_enc_s_selection(struct file *file, void *priv,
				  struct v4l2_selection *s)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);
	unsigned int width_max, height_max;

	if (!V4L2_TYPE_IS_OUTPUT(s->type) || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	s->r.left = round_up(s->r.left, 2);
	s->r.top = round_up(s->r.top, 2);
	width_max = ctx->src_fmt.width - s->r.left;
	height_max = ctx->src_fmt.height - s->r.top;
	s->r.width = clamp(s->r.width, 2U, width_max);
	s->r.height = clamp(s->r.height, 2U, height_max);

	ctx->enc->selection = s->r;
	return 0;
}

static int cedrus_enc_g_parm(struct file *file, void *priv,
			     struct v4l2_streamparm *parm)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);

	if (V4L2_TYPE_IS_OUTPUT(parm->type)) {
		parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		parm->parm.output.timeperframe = ctx->enc->timeperframe;
	} else {
		parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		parm->parm.capture.timeperframe = ctx->enc->timeperframe;
	}

	return 0;
}

static int cedrus_enc_s_parm(struct file *file, void *priv,
			     struct v4l2_streamparm *parm)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);
	struct v4l2_fract *tpf;

	if (V4L2_TYPE_IS_OUTPUT(parm->type)) {
		parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &parm->parm.output.timeperframe;
	} else {
		parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &parm->parm.capture.timeperframe;
	}

	if (!tpf->numerator || !tpf->denominator)
		*tpf = ctx->enc->timeperframe;
	else
		ctx->enc->timeperframe = *tpf;

	return 0;
}

static int cedrus_enc_encoder_cmd(struct file *file, void *priv,
				  struct v4l2_encoder_cmd *ec)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	unsigned long flags;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret < 0)
		return ret;

	/*
	 * A stop command issued while the device is not streaming both
	 * queues has no effect, per the V4L2 stateful encoder
	 * specification.
	 */
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return 0;

	spin_lock_irqsave(&ctx->enc->drain_lock, flags);

	/*
	 * A stop command that starts a new drain gets a new EOS event. If
	 * no source buffer is pending, the helper completes the next
	 * capture buffer as LAST right away.
	 */
	if (ec->cmd == V4L2_ENC_CMD_STOP && !m2m_ctx->is_draining &&
	    !v4l2_m2m_has_stopped(m2m_ctx)) {
		ctx->enc->eos_sent = false;

		if (!v4l2_m2m_num_src_bufs_ready(m2m_ctx))
			cedrus_enc_prepare_helper_last_buf(ctx);
	}

	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret < 0)
		goto out_unlock;

	/*
	 * If the stop command already returned a capture buffer as
	 * LAST, notify the subscribers about the end of the session.
	 */
	if (ec->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(m2m_ctx))
		cedrus_enc_queue_eos(ctx);

	/*
	 * A start command re-opens the session: drop the drained state
	 * so that DQBUF on the capture queue stops returning EPIPE.
	 */
	if (ec->cmd == V4L2_ENC_CMD_START)
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m_ctx));

out_unlock:
	spin_unlock_irqrestore(&ctx->enc->drain_lock, flags);

	/*
	 * Buffers queued while the encoder was stopped were not scheduled;
	 * run them now that START reopened the session.
	 */
	if (!ret && ec->cmd == V4L2_ENC_CMD_START)
		v4l2_m2m_try_schedule(m2m_ctx);

	return ret;
}

/*
 * A LAST buffer completed before an OUTPUT restart does not end the new
 * session: drop the EPIPE state that dequeuing it sets.
 */
static int cedrus_enc_dqbuf(struct file *file, void *priv,
			    struct v4l2_buffer *b)
{
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	int ret;

	ret = v4l2_m2m_ioctl_dqbuf(file, priv, b);
	if (!ret && V4L2_TYPE_IS_CAPTURE(b->type) &&
	    (b->flags & V4L2_BUF_FLAG_LAST) && ctx->enc->stale_last) {
		ctx->enc->stale_last--;
		vb2_clear_last_buffer_dequeued(dst_vq);
	}

	return ret;
}

static int cedrus_enc_subscribe_event(struct v4l2_fh *fh,
				      const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops cedrus_enc_ioctl_ops = {
	.vidioc_querycap		= cedrus_enc_querycap,

	.vidioc_enum_fmt_vid_out	= cedrus_enc_enum_fmt_out,
	.vidioc_g_fmt_vid_out		= cedrus_enc_g_fmt_out,
	.vidioc_try_fmt_vid_out		= cedrus_enc_try_fmt_out,
	.vidioc_s_fmt_vid_out		= cedrus_enc_s_fmt_out,

	.vidioc_enum_fmt_vid_cap	= cedrus_enc_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap		= cedrus_enc_g_fmt_cap,
	.vidioc_try_fmt_vid_cap		= cedrus_enc_try_fmt_cap,
	.vidioc_s_fmt_vid_cap		= cedrus_enc_s_fmt_cap,

	.vidioc_enum_framesizes		= cedrus_enc_enum_framesizes,
	.vidioc_enum_frameintervals	= cedrus_enc_enum_frameintervals,

	.vidioc_g_selection		= cedrus_enc_g_selection,
	.vidioc_s_selection		= cedrus_enc_s_selection,

	.vidioc_g_parm			= cedrus_enc_g_parm,
	.vidioc_s_parm			= cedrus_enc_s_parm,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_dqbuf			= cedrus_enc_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd		= v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd		= cedrus_enc_encoder_cmd,

	.vidioc_subscribe_event		= cedrus_enc_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* VB2 Queue */

static int cedrus_enc_queue_setup(struct vb2_queue *vq, unsigned int *nbufs,
				  unsigned int *nplanes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	struct cedrus_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		&ctx->src_fmt : &ctx->dst_fmt;

	if (*nplanes)
		return sizes[0] < pix->sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = pix->sizeimage;

	return 0;
}

static int cedrus_enc_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static int cedrus_enc_buf_prepare(struct vb2_buffer *vb)
{
	struct cedrus_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format *pix = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		&ctx->src_fmt : &ctx->dst_fmt;

	if (vb2_plane_size(vb, 0) < pix->sizeimage)
		return -EINVAL;

	/*
	 * Capture buffers are progressive; setting the field here also
	 * covers the empty LAST buffers completed by the m2m helpers.
	 */
	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		vb2_set_plane_payload(vb, 0, pix->sizeimage);
	else
		to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;

	return 0;
}

static void cedrus_enc_buf_queue(struct vb2_buffer *vb)
{
	struct cedrus_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	unsigned long flags;

	spin_lock_irqsave(&ctx->enc->drain_lock, flags);

	/*
	 * If the capture queue is draining and this buffer is the last
	 * one to be returned, mark it as LAST and return it empty: no
	 * more encoded data will be produced for this session.
	 */
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(m2m_ctx)) {
		unsigned int i;

		for (i = 0; i < vb->num_planes; i++)
			vb2_set_plane_payload(vb, i, 0);

		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->enc->sequence_cap++;

		v4l2_m2m_last_buffer_done(m2m_ctx, vbuf);
		cedrus_enc_queue_eos(ctx);
	} else {
		v4l2_m2m_buf_queue(m2m_ctx, vbuf);
	}

	spin_unlock_irqrestore(&ctx->enc->drain_lock, flags);
}

static int cedrus_enc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct cedrus_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(m2m_ctx);
	struct cedrus_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *buf;
	unsigned long flags;
	int ret;

	if (READ_ONCE(dev->h618_retained_dma)) {
		ret = -EIO;
		goto err_return_bufs;
	}

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ctx->enc->sequence_out = 0;
	else
		ctx->enc->sequence_cap = 0;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ret = cedrus_enc_stage_alloc(ctx, &ctx->enc->bitstream,
					     ctx->dst_fmt.sizeimage);
		if (ret)
			goto err_return_bufs;

		/*
		 * A CAPTURE restart resets the encoder (stateful encoder
		 * specification, Reset): the following buffers must hold a
		 * standalone stream. The codec state exists only while the
		 * OUTPUT queue streams; otherwise the OUTPUT start sets it
		 * up from scratch. No job runs while CAPTURE is stopped.
		 */
		if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m_ctx)))
			cedrus_enc_h264_reset_stream(ctx);

		return 0;
	}

	ret = pm_runtime_resume_and_get(dev->dev);
	if (ret < 0)
		goto err_return_bufs;

	ret = cedrus_enc_stage_alloc(ctx, &ctx->enc->input,
				     ctx->src_fmt.sizeimage);
	if (ret)
		goto err_pm;

	ret = cedrus_enc_h264_setup(ctx);
	if (ret)
		goto err_input;

	spin_lock_irqsave(&ctx->enc->drain_lock, flags);

	v4l2_m2m_update_start_streaming_state(m2m_ctx, vq);

	/*
	 * Restarting the OUTPUT queue resumes encoding after a drain
	 * (stateful encoder specification). The m2m helpers only reopen
	 * the session on a CAPTURE restart, so do it here. This also ends
	 * a drain that still waits for a capture buffer to flag as LAST,
	 * so that buffer does not end the new stream. Done only once the
	 * start can no longer fail, so that a failed restart keeps the
	 * stopped state.
	 */
	if (v4l2_m2m_has_stopped(m2m_ctx) || m2m_ctx->is_draining) {
		if (v4l2_m2m_has_stopped(m2m_ctx) &&
		    !dst_vq->last_buffer_dequeued)
			ctx->enc->stale_last++;
		v4l2_m2m_clear_state(m2m_ctx);
		vb2_clear_last_buffer_dequeued(dst_vq);
	}

	spin_unlock_irqrestore(&ctx->enc->drain_lock, flags);

	return 0;

err_input:
	cedrus_enc_stage_free(ctx, &ctx->enc->input);
err_pm:
	pm_runtime_put(dev->dev);
err_return_bufs:
	while ((buf = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		v4l2_m2m_src_buf_remove(m2m_ctx) : v4l2_m2m_dst_buf_remove(m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void cedrus_enc_stop_streaming(struct vb2_queue *vq)
{
	struct cedrus_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *buf;
	unsigned long flags;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (!buf)
			break;

		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		cedrus_enc_h264_cleanup(ctx);
		cedrus_enc_stage_free(ctx, &ctx->enc->input);
		pm_runtime_put(ctx->dev->dev);
	} else {
		cedrus_enc_stage_free(ctx, &ctx->enc->bitstream);
	}

	spin_lock_irqsave(&ctx->enc->drain_lock, flags);

	/* Stopping OUTPUT while draining returns the next capture buffer. */
	if (V4L2_TYPE_IS_OUTPUT(vq->type) && ctx->fh.m2m_ctx->is_draining)
		cedrus_enc_prepare_helper_last_buf(ctx);

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);

	/*
	 * Stopping the OUTPUT queue while draining completes the drain
	 * with an empty LAST capture buffer; notify the subscribers unless
	 * this drain was already notified.
	 */
	if (V4L2_TYPE_IS_OUTPUT(vq->type) &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		cedrus_enc_queue_eos(ctx);

	if (V4L2_TYPE_IS_CAPTURE(vq->type))
		ctx->enc->stale_last = 0;

	spin_unlock_irqrestore(&ctx->enc->drain_lock, flags);
}

static const struct vb2_ops cedrus_enc_qops = {
	.queue_setup		= cedrus_enc_queue_setup,
	.buf_prepare		= cedrus_enc_buf_prepare,
	.buf_out_validate	= cedrus_enc_buf_out_validate,
	.buf_queue		= cedrus_enc_buf_queue,
	.start_streaming	= cedrus_enc_start_streaming,
	.stop_streaming		= cedrus_enc_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

static int cedrus_enc_queue_init(void *priv, struct vb2_queue *src_vq,
				 struct vb2_queue *dst_vq)
{
	struct cedrus_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct cedrus_buffer);
	src_vq->ops = &cedrus_enc_qops;
	src_vq->mem_ops = &vb2_vmalloc_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct cedrus_buffer);
	dst_vq->ops = &cedrus_enc_qops;
	dst_vq->mem_ops = &vb2_vmalloc_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;

	return vb2_queue_init(dst_vq);
}

/* File operations */

static int cedrus_enc_init_ctrls(struct cedrus_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;
	unsigned int count = ARRAY_SIZE(cedrus_enc_h264_ctrl_configs);
	unsigned int i;
	int ret;

	ctx->enc->ctrls = kcalloc(count, sizeof(*ctx->enc->ctrls), GFP_KERNEL);
	if (!ctx->enc->ctrls)
		return -ENOMEM;
	ctx->enc->ctrls_count = count;

	v4l2_ctrl_handler_init(hdl, count);
	if (hdl->error) {
		kfree(ctx->enc->ctrls);
		ctx->enc->ctrls = NULL;
		return hdl->error;
	}

	for (i = 0; i < count; i++) {
		struct v4l2_ctrl_config cfg = cedrus_enc_h264_ctrl_configs[i];

		cfg.ops = &cedrus_enc_ctrl_ops;
		ctx->enc->ctrls[i] = v4l2_ctrl_new_custom(hdl, &cfg, ctx);
		if (hdl->error) {
			ret = hdl->error;
			v4l2_ctrl_handler_free(hdl);
			kfree(ctx->enc->ctrls);
			ctx->enc->ctrls = NULL;
			return ret;
		}
	}

	ret = v4l2_ctrl_handler_setup(hdl);
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		kfree(ctx->enc->ctrls);
		ctx->enc->ctrls = NULL;
		return ret;
	}

	ctx->fh.ctrl_handler = hdl;
	return 0;
}

static int cedrus_enc_open(struct file *file)
{
	struct cedrus_dev *dev = video_drvdata(file);
	struct cedrus_ctx *ctx;
	int ret;

	if (mutex_lock_interruptible(&dev->dev_mutex))
		return -ERESTARTSYS;
	if (!dev->online || READ_ONCE(dev->h618_retained_dma)) {
		ret = dev->online ? -EIO : -ENODEV;
		goto err_unlock;
	}

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto err_unlock;
	}

	ctx->enc = kzalloc(sizeof(*ctx->enc), GFP_KERNEL);
	if (!ctx->enc) {
		ret = -ENOMEM;
		goto err_free_ctx;
	}

	ctx->dev = dev;
	ctx->is_encoder = true;
	ctx->enc->timeperframe.numerator = 1;
	ctx->enc->timeperframe.denominator = 25;
	spin_lock_init(&ctx->enc->drain_lock);

	ret = cedrus_a733_dma_init(ctx);
	if (ret)
		goto err_free_enc;

	v4l2_fh_init(&ctx->fh, video_devdata(file));

	ctx->src_fmt.width = 1280;
	ctx->src_fmt.height = 720;
	cedrus_enc_prepare_src_fmt(&ctx->src_fmt);
	cedrus_enc_reset_selection(ctx);
	cedrus_enc_prepare_dst_fmt(ctx, &ctx->dst_fmt);

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					    cedrus_enc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh_exit;
	}

	ret = cedrus_enc_init_ctrls(ctx);
	if (ret)
		goto err_m2m_release;

	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh);
	list_add_tail(&ctx->context_entry, &dev->contexts);
	mutex_unlock(&dev->dev_mutex);

	return 0;

err_m2m_release:
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
err_fh_exit:
	v4l2_fh_exit(&ctx->fh);
	cedrus_a733_dma_cleanup(ctx);
err_free_enc:
	kfree(ctx->enc);
err_free_ctx:
	kfree(ctx);
err_unlock:
	mutex_unlock(&dev->dev_mutex);
	return ret;
}

static int cedrus_enc_release(struct file *file)
{
	struct cedrus_dev *dev = video_drvdata(file);
	struct cedrus_ctx *ctx = cedrus_file2ctx(file);

	mutex_lock(&dev->dev_mutex);

	v4l2_fh_del(&ctx->fh);
	list_del(&ctx->context_entry);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	/* Job completion publishes EOS under this lock after returning buffers. */
	mutex_lock(&dev->h618_job_lock);
	mutex_unlock(&dev->h618_job_lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	cedrus_a733_dma_cleanup(ctx);
	kfree(ctx->enc->ctrls);
	kfree(ctx->enc);
	kfree(ctx);

	mutex_unlock(&dev->dev_mutex);

	return 0;
}

static const struct v4l2_file_operations cedrus_enc_fops = {
	.owner		= THIS_MODULE,
	.open		= cedrus_enc_open,
	.release	= cedrus_enc_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct video_device cedrus_enc_video_device = {
	.name		= CEDRUS_NAME "-enc",
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &cedrus_enc_fops,
	.ioctl_ops	= &cedrus_enc_ioctl_ops,
	.minor		= -1,
	.release	= video_device_release_empty,
	.device_caps	= V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

int cedrus_enc_register(struct cedrus_dev *dev)
{
	struct video_device *vfd = &dev->enc_vfd;
	int ret;

	*vfd = cedrus_enc_video_device;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;
	vfd->release = cedrus_video_release;
	video_set_drvdata(vfd, dev);

	kref_get(&dev->ref);
	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		cedrus_video_release(vfd);
		v4l2_err(&dev->v4l2_dev,
			 "Failed to register encoder video device\n");
		return ret;
	}

	v4l2_info(&dev->v4l2_dev,
		  "Encoder registered as /dev/video%d\n", vfd->num);

	return 0;
}

void cedrus_enc_unregister(struct cedrus_dev *dev)
{
	if (!dev->h618_encoder)
		return;

	video_unregister_device(&dev->enc_vfd);
}
