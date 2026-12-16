// SPDX-License-Identifier: GPL-2.0-only
/*
 * A733 AVC setup and header submission. The register sequence follows the
 * Cedrus encoder in linux-cubie, based on the work of Paul Kocialkowski.
 * Copyright 2023 Bootlin
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/soc/sunxi/sun60i-iommu.h>

#include "cedrus_a733_enc_avc.h"
#include "cedrus_a733_enc_dma.h"

#define A733_ENC_TOP_RESET		0x804
#define A733_ENC_TOP_HEADER_SYNC	GENMASK(9, 8)

#define A733_ENC_AVC_IRQ_ENABLE		0xb14
#define A733_ENC_AVC_TRIGGER		0xb18
#define A733_ENC_AVC_STATUS		0xb1c
#define A733_ENC_AVC_FINISH		BIT(0)
#define A733_ENC_AVC_STALL		BIT(1)
#define A733_ENC_AVC_ERRORS		GENMASK(3, 1)
#define A733_ENC_AVC_EVENTS		(A733_ENC_AVC_ERRORS | A733_ENC_AVC_FINISH)
#define A733_ENC_AVC_START		BIT(3)
#define A733_ENC_AVC_PUT_BITS		BIT(0)
#define A733_ENC_AVC_READY		BIT(9)
#define A733_ENC_AVC_BIT_COUNT		GENMASK(13, 8)
#define A733_ENC_AVC_WRITE_BITS		0xb20
#define A733_ENC_AVC_MODE_HEVC		(3U << 16)

#define A733_ENC_ISP_CONTROL		0xa08
#define A733_ENC_ISP_REG_90		0xa90
#define A733_ENC_ISP_REG_F0		0xaf0
#define A733_ENC_AVC_PIC_SIZE		0xb00
#define A733_ENC_AVC_PARA0		0xb04
#define A733_ENC_AVC_PARA1		0xb08
#define A733_ENC_AVC_PARA2		0xb0c
#define A733_ENC_AVC_ME			0xb10
#define A733_ENC_AVC_OVERTIME_MB	0xb24
#define A733_ENC_AVC_INTRA_REFRESH	0xb28
#define A733_ENC_AVC_RC_INIT		0xb2c
#define A733_ENC_AVC_RC_MAD_TH0		0xb30
#define A733_ENC_AVC_RC_MAD_TH1		0xb34
#define A733_ENC_AVC_RC_MAD_TH2		0xb38
#define A733_ENC_AVC_RC_MAD_TH3		0xb3c
#define A733_ENC_AVC_RC_MAD_SUM		0xb40
#define A733_ENC_AVC_TEMPORAL_FILTER	0xb44
#define A733_ENC_AVC_ME_THRESHOLDS0	0xb48
#define A733_ENC_AVC_ME_THRESHOLDS1	0xb4c
#define A733_ENC_AVC_MAD		0xb50
#define A733_ENC_AVC_RESIDUAL_BITS	0xb54
#define A733_ENC_AVC_HEADER_BITS	0xb58
#define A733_ENC_AVC_ME_INFO		0xb5c
#define A733_ENC_AVC_NO_EMULATION_PREVENTION BIT(31)
#define A733_ENC_AVC_P_SLICE		BIT(4)
#define A733_ENC_AVC_NO_8X8_TRANSFORM	BIT(27)
#define A733_ENC_AVC_STRIDE_DIV48	GENMASK(13, 10)
#define A733_ENC_AVC_FIXED_QP		GENMASK(5, 0)
#define A733_ENC_AVC_NO_MV_WRITEBACK	BIT(16)
#define A733_ENC_AVC_FME_SEARCH		GENMASK(2, 1)

#define A733_ENC_AVC_MV			0xb60
#define A733_ENC_AVC_AUX		0xb9c
#define A733_ENC_AVC_REF0_Y		0xba0
#define A733_ENC_AVC_REF0_C		0xba4
#define A733_ENC_AVC_REC_Y		0xbb0
#define A733_ENC_AVC_REC_C		0xbb4
#define A733_ENC_AVC_SUBPIX_LAST		0xbb8
#define A733_ENC_AVC_SUBPIX_NEW		0xbbc
#define A733_ENC_AVC_MB_INFO		0xbc0
#define A733_ENC_AVC_DEBLK		0xbc4
#define A733_ENC_AVC_ADDR_SHIFT		8
#define A733_ENC_AVC_MAX_DIM		4096

#define A733_ENC_HEVC_MV_REF		0xb64
#define A733_ENC_HEVC_LOOP_FILTER	0xb6c
#define A733_ENC_HEVC_SLICE_FLAGS	0xb94
#define A733_ENC_HEVC_REF1		0xba8
#define A733_ENC_HEVC_AUX_REG_9C		SZ_64K
#define A733_ENC_HEVC_MV_FIRST		SZ_128K
#define A733_ENC_HEVC_MV_SECOND		SZ_256K
#define A733_ENC_HEVC_REF1_OFFSET	(SZ_256K + SZ_128K)
#define A733_ENC_HEVC_AUX_SIZE		(SZ_512K + SZ_128K)

struct cedrus_a733_avc_writer {
	void __iomem *base;
	struct cedrus_a733_enc_avc_workspace *ws;
	u32 para0;
	u8 used_bits;
	int error;
};

struct cedrus_a733_avc_command {
	void __iomem *base;
	u32 setup_reg;
	u32 value;
	u32 trigger;
};

static void cedrus_a733_avc_write_command(void *data)
{
	struct cedrus_a733_avc_command *command = data;

	writel(command->value, command->base + command->setup_reg);
	writel(command->trigger, command->base + A733_ENC_AVC_TRIGGER);
	/* Complete the posted writes before releasing the IOMMU bank lock. */
	readl(command->base + A733_ENC_AVC_STATUS);
}

static int cedrus_a733_avc_issue(void __iomem *base, struct cedrus_a733_enc_avc_workspace *ws,
				u32 setup_reg, u32 value, u32 trigger)
{
	struct cedrus_a733_avc_command command = {
		.base = base, .setup_reg = setup_reg, .value = value, .trigger = trigger,
	};

	if (!sun60i_iommu_dma_trigger(ws->dev, cedrus_a733_avc_write_command, &command))
		return -ESHUTDOWN;
	ws->active = true;
	return 0;
}

unsigned int cedrus_a733_enc_avc_level(u32 width, u32 height, u32 interval_num, u32 interval_den,
				     bool hevc)
{
	static const struct {
		u32 mb_rate;
		u32 mb_frame;
		u8 idc;
	} limits[] = {
		{ 108000, 3600, 31 }, { 216000, 5120, 32 }, { 245760, 8192, 40 },
		{ 522240, 8704, 42 }, { 589824, 22080, 50 }, { 983040, 36864, 51 },
		{ 2073600, 36864, 52 },
	};
	static const struct {
		u32 luma_rate;
		u32 luma_picture;
		u8 idc;
	} hevc_limits[] = {
		{ 552960, 36864, 30 }, { 3686400, 122880, 60 },
		{ 7372800, 245760, 63 }, { 16588800, 552960, 90 },
		{ 33177600, 983040, 93 }, { 66846720, 2228224, 120 },
		{ 133693440, 2228224, 123 }, { 267386880, 8912896, 150 },
	};
	u32 wmb = width / 16, hmb = height / 16;
	u32 max_side = max(wmb, hmb), mb_frame = wmb * hmb;
	unsigned int i;

	if (!wmb || !hmb || width > A733_ENC_AVC_MAX_DIM || height > A733_ENC_AVC_MAX_DIM ||
	    !IS_ALIGNED(width | height, 16) || !interval_num || !interval_den ||
	    interval_den > U32_MAX / 2)
		return 0;

	if (hevc) {
		u32 pixels = width * height;
		u32 side = max(width, height);

		/* A733 specifies HEVC Main level 5 and up to 30 fps at 4K. */
		if (width >= 3840 && height >= 2160 && interval_den > 30ULL * interval_num)
			return 0;
		for (i = 0; i < ARRAY_SIZE(hevc_limits); i++) {
			if (pixels <= hevc_limits[i].luma_picture &&
			    side * side <= hevc_limits[i].luma_picture * 8 &&
			    (u64)pixels * interval_den <= (u64)hevc_limits[i].luma_rate * interval_num)
				return hevc_limits[i].idc;
		}
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(limits); i++) {
		if (mb_frame <= limits[i].mb_frame &&
		    max_side * max_side <= limits[i].mb_frame * 8 &&
		    (u64)mb_frame * interval_den <= (u64)limits[i].mb_rate * interval_num)
			return limits[i].idc;
	}
	return 0;
}

static void cedrus_a733_avc_wait_put(struct cedrus_a733_avc_writer *writer)
{
	u32 status;

	if (writer->error)
		return;
	writer->error = readl_poll_timeout(writer->base + A733_ENC_AVC_STATUS, status,
					   status & (A733_ENC_AVC_READY | A733_ENC_AVC_EVENTS),
					   10, 1000);
	if (status & A733_ENC_AVC_EVENTS)
		writer->error = -EIO;
}

static void cedrus_a733_avc_put(struct cedrus_a733_avc_writer *writer, u32 value,
				unsigned int count)
{
	cedrus_a733_avc_wait_put(writer);
	if (writer->error)
		return;

	writer->error = cedrus_a733_avc_issue(writer->base, writer->ws,
		A733_ENC_AVC_WRITE_BITS, value,
		FIELD_PREP(A733_ENC_AVC_BIT_COUNT, count) | A733_ENC_AVC_PUT_BITS |
		(writer->ws->hevc ? A733_ENC_AVC_MODE_HEVC : 0));
	if (!writer->error)
		writer->used_bits = (writer->used_bits + count) % 8;
}

static void cedrus_a733_avc_u32(struct cedrus_a733_avc_writer *writer, u32 value)
{
	cedrus_a733_avc_put(writer, value >> 24, 8);
	cedrus_a733_avc_put(writer, (value >> 16) & 0xff, 8);
	cedrus_a733_avc_put(writer, (value >> 8) & 0xff, 8);
	cedrus_a733_avc_put(writer, value & 0xff, 8);
}

static void cedrus_a733_avc_ue(struct cedrus_a733_avc_writer *writer, u32 value)
{
	cedrus_a733_avc_put(writer, value + 1, 2 * fls(value + 1) - 1);
}

static void cedrus_a733_avc_start_code(struct cedrus_a733_avc_writer *writer)
{
	cedrus_a733_avc_wait_put(writer);
	if (writer->error)
		return;
	writel(writer->para0 | A733_ENC_AVC_NO_EMULATION_PREVENTION,
	       writer->base + A733_ENC_AVC_PARA0);
	cedrus_a733_avc_u32(writer, 1);
	cedrus_a733_avc_wait_put(writer);
	if (writer->error)
		return;
	writel(writer->para0, writer->base + A733_ENC_AVC_PARA0);
}

static void cedrus_a733_avc_nalu(struct cedrus_a733_avc_writer *writer, u8 type)
{
	cedrus_a733_avc_start_code(writer);
	cedrus_a733_avc_put(writer, type, 8);
}

static void cedrus_a733_avc_end_rbsp(struct cedrus_a733_avc_writer *writer)
{
	cedrus_a733_avc_put(writer, 1, 1);
	if (writer->used_bits)
		cedrus_a733_avc_put(writer, 0, 8 - writer->used_bits);
}

/* HEVC header layout follows the A733 implementation by Tim Michals in linux-cubie. */
static void cedrus_a733_hevc_nalu(struct cedrus_a733_avc_writer *writer, u8 type)
{
	cedrus_a733_avc_start_code(writer);
	/* Layer 0, temporal ID 0, forbidden_zero_bit clear. */
	cedrus_a733_avc_put(writer, (type << 9) | 1, 16);
}

static void cedrus_a733_hevc_ptl(struct cedrus_a733_avc_writer *writer, u8 level)
{
	cedrus_a733_avc_put(writer, 1, 8); /* Main profile, main tier */
	cedrus_a733_avc_put(writer, 0x6000, 16);
	cedrus_a733_avc_put(writer, 0, 16); /* profile compatibility flags */
	cedrus_a733_avc_put(writer, 0x90, 8); /* progressive and frame-only source */
	cedrus_a733_avc_put(writer, 0, 16);
	cedrus_a733_avc_put(writer, 0, 16);
	cedrus_a733_avc_put(writer, 0, 8);
	cedrus_a733_avc_put(writer, level, 8);
}

static void cedrus_a733_hevc_dpb_limits(struct cedrus_a733_avc_writer *writer)
{
	cedrus_a733_avc_put(writer, 1, 1); /* sub_layer_ordering_info_present_flag */
	cedrus_a733_avc_ue(writer, 1); /* max_dec_pic_buffering_minus1 */
	cedrus_a733_avc_ue(writer, 0); /* max_num_reorder_pics */
	cedrus_a733_avc_ue(writer, 0); /* max_latency_increase_plus1 */
}

static void cedrus_a733_hevc_vps(struct cedrus_a733_avc_writer *writer, u8 level)
{
	cedrus_a733_hevc_nalu(writer, 32);
	/* VPS ID 0, independent base layer, one layer and one temporal sublayer. */
	cedrus_a733_avc_put(writer, 0x0c01, 16);
	cedrus_a733_avc_put(writer, 0xffff, 16);
	cedrus_a733_hevc_ptl(writer, level);
	cedrus_a733_hevc_dpb_limits(writer);
	cedrus_a733_avc_put(writer, 0, 6); /* vps_max_layer_id */
	cedrus_a733_avc_ue(writer, 0); /* vps_num_layer_sets_minus1 */
	cedrus_a733_avc_put(writer, 0, 2); /* timing_info_present and extension flags */
	cedrus_a733_avc_end_rbsp(writer);
}

static void cedrus_a733_hevc_sps(struct cedrus_a733_avc_writer *writer,
				 const struct cedrus_a733_enc_frame *frame,
				 const struct cedrus_a733_enc_avc_picture *picture, u8 level)
{
	u32 right = (frame->width - picture->visible_width) / 2;
	u32 bottom = (frame->height - picture->visible_height) / 2;

	cedrus_a733_hevc_nalu(writer, 33);
	cedrus_a733_avc_put(writer, 1, 8); /* VPS 0, one sublayer, temporal ID nesting */
	cedrus_a733_hevc_ptl(writer, level);
	cedrus_a733_avc_ue(writer, 0); /* SPS ID */
	cedrus_a733_avc_ue(writer, 1); /* 4:2:0 */
	cedrus_a733_avc_ue(writer, frame->width);
	cedrus_a733_avc_ue(writer, frame->height);
	cedrus_a733_avc_put(writer, right || bottom, 1);
	if (right || bottom) {
		cedrus_a733_avc_ue(writer, 0); /* left */
		cedrus_a733_avc_ue(writer, right);
		cedrus_a733_avc_ue(writer, 0); /* top */
		cedrus_a733_avc_ue(writer, bottom);
	}
	cedrus_a733_avc_ue(writer, 0); /* bit_depth_luma_minus8 */
	cedrus_a733_avc_ue(writer, 0); /* bit_depth_chroma_minus8 */
	cedrus_a733_avc_ue(writer, 4); /* log2_max_pic_order_cnt_lsb_minus4 */
	cedrus_a733_hevc_dpb_limits(writer);
	cedrus_a733_avc_ue(writer, 0); /* log2_min_luma_coding_block_size_minus3 */
	cedrus_a733_avc_ue(writer, 2); /* log2_diff_max_min_luma_coding_block_size */
	cedrus_a733_avc_ue(writer, 0); /* log2_min_luma_transform_block_size_minus2 */
	cedrus_a733_avc_ue(writer, 3); /* log2_diff_max_min_luma_transform_block_size */
	cedrus_a733_avc_ue(writer, 1); /* max_transform_hierarchy_depth_inter */
	cedrus_a733_avc_ue(writer, 1); /* max_transform_hierarchy_depth_intra */
	cedrus_a733_avc_put(writer, 2, 4); /* scaling lists off, AMP off, SAO on, PCM off */
	cedrus_a733_avc_ue(writer, 1); /* one short-term reference set */
	cedrus_a733_avc_ue(writer, 1); /* num_negative_pics */
	cedrus_a733_avc_ue(writer, 0); /* num_positive_pics */
	cedrus_a733_avc_ue(writer, 0); /* delta_poc_s0_minus1 */
	cedrus_a733_avc_put(writer, 1, 1); /* used_by_curr_pic_s0_flag */
	cedrus_a733_avc_put(writer, 7, 4); /* no long-term ref, TMVP, smoothing, VUI present */
	cedrus_a733_avc_put(writer, 1, 9); /* no display attributes, timing info present */
	cedrus_a733_avc_u32(writer, picture->interval_num); /* vui_num_units_in_tick */
	cedrus_a733_avc_u32(writer, picture->interval_den); /* vui_time_scale */
	cedrus_a733_avc_put(writer, 1, 1); /* vui_poc_proportional_to_timing_flag */
	cedrus_a733_avc_ue(writer, 0); /* vui_num_ticks_poc_diff_one_minus1 */
	cedrus_a733_avc_put(writer, 0, 3); /* no HRD, bitstream restriction or SPS extension */
	cedrus_a733_avc_end_rbsp(writer);
}

static void cedrus_a733_hevc_pps(struct cedrus_a733_avc_writer *writer)
{
	cedrus_a733_hevc_nalu(writer, 34);
	cedrus_a733_avc_ue(writer, 0); /* PPS ID */
	cedrus_a733_avc_ue(writer, 0); /* SPS ID */
	cedrus_a733_avc_put(writer, 1, 7); /* default slice flags, CABAC init present */
	cedrus_a733_avc_ue(writer, 0); /* num_ref_idx_l0_default_active_minus1 */
	cedrus_a733_avc_ue(writer, 0); /* num_ref_idx_l1_default_active_minus1 */
	cedrus_a733_avc_ue(writer, 0); /* init_qp_minus26 */
	cedrus_a733_avc_put(writer, 0, 3); /* no constrained intra, transform skip or CU QP delta */
	cedrus_a733_avc_ue(writer, 0); /* pps_cb_qp_offset */
	cedrus_a733_avc_ue(writer, 0); /* pps_cr_qp_offset */
	cedrus_a733_avc_put(writer, 3, 8); /* no tiles/WPP/weighting, loop filter and deblock present */
	cedrus_a733_avc_put(writer, 0, 2); /* no deblock override, deblock enabled */
	cedrus_a733_avc_ue(writer, 0); /* pps_beta_offset_div2 */
	cedrus_a733_avc_ue(writer, 0); /* pps_tc_offset_div2 */
	cedrus_a733_avc_put(writer, 0, 2); /* no scaling-list data or list modification */
	cedrus_a733_avc_ue(writer, 0); /* log2_parallel_merge_level_minus2 */
	cedrus_a733_avc_put(writer, 0, 2); /* no slice-header extension or PPS extension */
	cedrus_a733_avc_end_rbsp(writer);
}

static void cedrus_a733_hevc_slice(struct cedrus_a733_avc_writer *writer,
				   const struct cedrus_a733_enc_avc_picture *picture)
{
	int delta = picture->qp - 26;

	cedrus_a733_hevc_nalu(writer, picture->idr ? 19 : 1); /* IDR_W_RADL or TRAIL_R */
	cedrus_a733_avc_put(writer, 1, 1); /* first_slice_segment_in_pic_flag */
	if (picture->idr)
		cedrus_a733_avc_put(writer, 0, 1); /* no_output_of_prior_pics_flag */
	cedrus_a733_avc_ue(writer, 0); /* PPS ID */
	cedrus_a733_avc_ue(writer, picture->idr ? 2 : 1); /* I or P */
	if (!picture->idr) {
		cedrus_a733_avc_put(writer, picture->poc_lsb, 8);
		cedrus_a733_avc_put(writer, 3, 2); /* SPS short-term RPS and TMVP enabled */
	}
	cedrus_a733_avc_put(writer, 3, 2); /* SAO luma and chroma */
	if (!picture->idr) {
		cedrus_a733_avc_put(writer, 0, 2); /* no num_ref_idx override or CABAC init flag */
		cedrus_a733_avc_ue(writer, 0); /* five_minus_max_num_merge_cand */
	}
	cedrus_a733_avc_ue(writer, delta > 0 ? 2 * delta - 1 : -2 * delta);
	cedrus_a733_avc_put(writer, 1, 1); /* loop_filter_across_slices_enabled_flag */
	cedrus_a733_avc_end_rbsp(writer); /* byte_alignment() before CABAC data */
}

static void cedrus_a733_avc_sps(struct cedrus_a733_avc_writer *writer,
				const struct cedrus_a733_enc_frame *frame,
				const struct cedrus_a733_enc_avc_picture *picture,
				unsigned int level)
{
	u32 crop_right = (frame->width - picture->visible_width) / 2;
	u32 crop_bottom = (frame->height - picture->visible_height) / 2;

	cedrus_a733_avc_nalu(writer, 0x67);
	cedrus_a733_avc_put(writer, 66, 8); /* Baseline profile */
	cedrus_a733_avc_put(writer, 0xc0, 8); /* Constrained Baseline */
	cedrus_a733_avc_put(writer, level, 8);
	cedrus_a733_avc_ue(writer, 0); /* SPS ID */
	cedrus_a733_avc_ue(writer, 4); /* 8-bit frame_num */
	cedrus_a733_avc_ue(writer, 0); /* POC type 0 */
	cedrus_a733_avc_ue(writer, 4); /* 8-bit POC LSB */
	cedrus_a733_avc_ue(writer, 1); /* One reference */
	cedrus_a733_avc_put(writer, 0, 1); /* No gaps in frame_num */
	cedrus_a733_avc_ue(writer, frame->width / 16 - 1);
	cedrus_a733_avc_ue(writer, frame->height / 16 - 1);
	cedrus_a733_avc_put(writer, 2, 2); /* Frame-only, 8x8 inference disabled */
	cedrus_a733_avc_put(writer, crop_right || crop_bottom, 1);
	if (crop_right || crop_bottom) {
		cedrus_a733_avc_ue(writer, 0);
		cedrus_a733_avc_ue(writer, crop_right);
		cedrus_a733_avc_ue(writer, 0);
		cedrus_a733_avc_ue(writer, crop_bottom);
	}
	cedrus_a733_avc_put(writer, 0x21, 6); /* VUI present, timing present */
	cedrus_a733_avc_u32(writer, picture->interval_num);
	cedrus_a733_avc_u32(writer, 2 * picture->interval_den);
	cedrus_a733_avc_put(writer, 0x10, 5); /* Fixed rate, no HRD or restrictions */
	cedrus_a733_avc_end_rbsp(writer);
}

static void cedrus_a733_avc_pps(struct cedrus_a733_avc_writer *writer)
{
	cedrus_a733_avc_nalu(writer, 0x68);
	cedrus_a733_avc_ue(writer, 0); /* PPS ID */
	cedrus_a733_avc_ue(writer, 0); /* SPS ID */
	cedrus_a733_avc_put(writer, 0, 2); /* CAVLC, no bottom-field POC */
	cedrus_a733_avc_ue(writer, 0); /* No slice groups */
	cedrus_a733_avc_ue(writer, 0); /* One L0 reference */
	cedrus_a733_avc_ue(writer, 0); /* One L1 reference */
	cedrus_a733_avc_put(writer, 0, 3); /* No weighted prediction */
	cedrus_a733_avc_ue(writer, 0); /* Initial luma QP 26 */
	cedrus_a733_avc_ue(writer, 0); /* Initial luma QS 26 */
	cedrus_a733_avc_ue(writer, 0); /* Chroma QP offset */
	cedrus_a733_avc_put(writer, 4, 3); /* Deblocking fields present */
	cedrus_a733_avc_end_rbsp(writer);
}

static void cedrus_a733_avc_slice(struct cedrus_a733_avc_writer *writer,
				  const struct cedrus_a733_enc_avc_picture *picture)
{
	int delta = picture->qp - 26;

	cedrus_a733_avc_nalu(writer, picture->idr ? 0x65 : 0x41);
	cedrus_a733_avc_ue(writer, 0); /* First macroblock */
	cedrus_a733_avc_ue(writer, picture->idr ? 2 : 0); /* I or P slice */
	cedrus_a733_avc_ue(writer, 0); /* PPS ID */
	cedrus_a733_avc_put(writer, picture->frame_num, 8);
	if (picture->idr)
		cedrus_a733_avc_ue(writer, picture->idr_pic_id);
	cedrus_a733_avc_put(writer, picture->poc_lsb, 8);
	/* Reference marking, plus L0 list and active-count flags for P slices. */
	cedrus_a733_avc_put(writer, 0, picture->idr ? 2 : 3);
	cedrus_a733_avc_ue(writer, delta > 0 ? 2 * delta - 1 : -2 * delta);
	cedrus_a733_avc_ue(writer, 0); /* Deblocking enabled */
	cedrus_a733_avc_ue(writer, 0); /* Deblocking alpha/beta offsets */
	cedrus_a733_avc_ue(writer, 0);
}

int cedrus_a733_enc_avc_alloc(struct device *dev,
			      struct cedrus_a733_enc_avc_workspace *ws,
			      u32 width, u32 height, bool hevc)
{
	struct cedrus_a733_enc_avc_workspace new = {
		.dev = dev, .width = width, .height = height, .hevc = hevc,
	};
	u32 wmb = width / 16, hmb = height / 16;
	u32 rec_stride, rec_chroma, subpix_width, subpix_height;

	if (ws->cpu)
		return -EBUSY;
	if (!wmb || !hmb || width > A733_ENC_AVC_MAX_DIM || height > A733_ENC_AVC_MAX_DIM ||
	    !IS_ALIGNED(width | height, 16))
		return -EINVAL;

	if (hevc) {
		new.rec_luma = ALIGN(width * height + SZ_8K, SZ_4K);
		rec_chroma = ALIGN(width * height / 2 + SZ_8K, SZ_4K);
		new.rec_size = new.rec_luma + rec_chroma;
		new.subpix_size = ALIGN(width * height / 4, SZ_4K);
	} else {
		rec_stride = ALIGN(wmb, 2) * 16;
		new.rec_luma = rec_stride * ALIGN(hmb + 1, 4) * 16;
		rec_chroma = rec_stride * ALIGN(DIV_ROUND_UP(hmb, 2), 4) * 16;
		new.rec_size = ALIGN(new.rec_luma + rec_chroma, SZ_4K);
		subpix_width = ALIGN_DOWN((wmb + 47) * 2 / 3, 32) + ALIGN(wmb, 32) * 2;
		subpix_height = (height + 72) / 8;
		/* A733 writes a quarter-resolution surface in this buffer. */
		new.subpix_size = ALIGN(max(subpix_width * subpix_height,
					    width * height / 4 + SZ_16K), SZ_4K);
	}
	new.mb_info_size = DIV_ROUND_UP(wmb, 32) * SZ_4K;
	new.size = 2 * (new.rec_size + new.subpix_size) + new.mb_info_size +
		   (hevc ? A733_ENC_HEVC_AUX_SIZE : SZ_512K);
	new.cpu = dma_alloc_coherent(dev, new.size, &new.dma, GFP_KERNEL);
	if (!new.cpu)
		return -ENOMEM;
	if (!IS_ALIGNED(new.dma, SZ_256) || new.dma > U32_MAX ||
	    new.size - 1 > U32_MAX - new.dma) {
		dma_free_coherent(dev, new.size, new.cpu, new.dma);
		return -ERANGE;
	}

	*ws = new;
	return 0;
}

int cedrus_a733_enc_avc_free(struct cedrus_a733_enc_avc_workspace *ws)
{
	if (ws->active)
		return -EBUSY;
	if (ws->cpu) {
		dma_free_coherent(ws->dev, ws->size, ws->cpu, ws->dma);
		*ws = (struct cedrus_a733_enc_avc_workspace){};
	}
	return 0;
}

static bool cedrus_a733_enc_avc_dma_overlap(const struct cedrus_a733_enc_avc_workspace *ws,
					    dma_addr_t addr, u32 size)
{
	if (addr >= ws->dma)
		return addr - ws->dma < ws->size;
	return ws->dma - addr < size;
}

static int cedrus_a733_enc_avc_program_frame(void __iomem *base,
					    struct cedrus_a733_enc_avc_workspace *ws,
					    const struct cedrus_a733_enc_frame *frame,
					    const struct cedrus_a733_enc_avc_picture *picture)
{
	u32 rec, ref, subpix, last_subpix, mb_info, aux;
	bool intra = picture->idr;
	u8 slot;
	int ret;

	if (ws->active)
		return -EBUSY;
	if (!ws->cpu || frame->width != ws->width || frame->height != ws->height ||
	    (!intra && !ws->ref_valid) ||
	    cedrus_a733_enc_avc_dma_overlap(ws, frame->input_dma, frame->input_size) ||
	    cedrus_a733_enc_avc_dma_overlap(ws, frame->output_dma, frame->output_size))
		return -EINVAL;

	ret = cedrus_a733_enc_program_dma(base, frame);
	if (ret)
		return ret;

	slot = ws->ref_valid ? ws->ref_index ^ 1 : 0;
	rec = ws->dma + slot * ws->rec_size;
	ref = intra ? rec : ws->dma + ws->ref_index * ws->rec_size;
	subpix = ws->dma + 2 * ws->rec_size + slot * ws->subpix_size;
	last_subpix = ws->ref_valid && !(ws->hevc && intra) ? ws->dma + 2 * ws->rec_size +
		      ws->ref_index * ws->subpix_size : subpix;
	mb_info = ws->dma + 2 * (ws->rec_size + ws->subpix_size);
	aux = mb_info + ws->mb_info_size;

	writel(rec >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_REC_Y);
	writel((rec + ws->rec_luma) >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_REC_C);
	writel(ref >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_REF0_Y);
	writel((ref + ws->rec_luma) >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_REF0_C);
	writel(subpix >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_SUBPIX_NEW);
	writel(last_subpix >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_SUBPIX_LAST);
	writel(mb_info >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_MB_INFO);
	writel(aux >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_DEBLK);
	if (ws->hevc) {
		bool odd_poc = picture->poc_lsb & 1;
		u32 next_mv = odd_poc ? A733_ENC_HEVC_MV_SECOND : A733_ENC_HEVC_MV_FIRST;
		u32 last_mv = intra || odd_poc ? A733_ENC_HEVC_MV_FIRST : A733_ENC_HEVC_MV_SECOND;

		writel((aux + next_mv) >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_MV);
		writel((aux + last_mv) >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_HEVC_MV_REF);
		writel((aux + A733_ENC_HEVC_AUX_REG_9C) >> A733_ENC_AVC_ADDR_SHIFT,
		       base + A733_ENC_AVC_AUX);
		writel((aux + A733_ENC_HEVC_REF1_OFFSET) >> A733_ENC_AVC_ADDR_SHIFT,
		       base + A733_ENC_HEVC_REF1);
	} else {
		writel((aux + SZ_64K) >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_AUX);
		writel((aux + SZ_128K) >> A733_ENC_AVC_ADDR_SHIFT, base + A733_ENC_AVC_MV);
	}
	ws->active_index = slot;
	ws->pending_headers = false;
	return 0;
}

void cedrus_a733_enc_avc_finish(struct cedrus_a733_enc_avc_workspace *ws, bool success)
{
	if (!ws->active)
		return;

	ws->ref_index = ws->active_index;
	ws->ref_valid = success;
	ws->last_headers = success && ws->pending_headers;
	if (ws->last_headers)
		ws->last_picture = ws->pending_picture;
	ws->active = false;
}

int cedrus_a733_enc_avc_prepare(void __iomem *base)
{
	writel(0, base + A733_ENC_AVC_IRQ_ENABLE);
	writel(A733_ENC_AVC_EVENTS, base + A733_ENC_AVC_STATUS);
	if (readl(base + A733_ENC_AVC_STATUS) & A733_ENC_AVC_EVENTS)
		return -EIO;

	return 0;
}

static int cedrus_a733_enc_avc_start(void __iomem *base, struct cedrus_a733_enc_avc_workspace *ws)
{
	u32 status;
	int ret;

	/* Synchronize the preceding put-bits header operations. */
	ret = readl_poll_timeout(base + A733_ENC_TOP_RESET, status,
				 (status & A733_ENC_TOP_HEADER_SYNC) == A733_ENC_TOP_HEADER_SYNC,
				 10, 1000);
	if (ret)
		return ret;

	if (readl(base + A733_ENC_AVC_STATUS) & A733_ENC_AVC_EVENTS)
		return -EIO;

	return cedrus_a733_avc_issue(base, ws, A733_ENC_AVC_IRQ_ENABLE,
				     A733_ENC_AVC_STALL | A733_ENC_AVC_FINISH,
				     A733_ENC_AVC_START | (ws->hevc ? A733_ENC_AVC_MODE_HEVC : 0));
}

int cedrus_a733_enc_avc_submit(void __iomem *base,
			       struct cedrus_a733_enc_avc_workspace *ws,
			       const struct cedrus_a733_enc_frame *frame,
			       const struct cedrus_a733_enc_avc_picture *picture)
{
	struct cedrus_a733_avc_writer writer = {
		.base = base,
		.ws = ws,
		.para0 = (picture->idr ? 0 : A733_ENC_AVC_P_SLICE) | (ws->hevc ? BIT(8) : 0),
	};
	const struct cedrus_a733_enc_avc_picture *last = &ws->last_picture;
	unsigned int level;
	u32 stride, size;
	int ret;

	if (ws->active)
		return -EBUSY;
	if (!ws->cpu || frame->width != ws->width || frame->height != ws->height ||
	    !picture->visible_width || !picture->visible_height ||
	    ((picture->visible_width | picture->visible_height) & 1) ||
	    picture->visible_width > frame->width || picture->visible_height > frame->height ||
	    !picture->interval_num || !picture->interval_den ||
	    picture->interval_den > U32_MAX / 2 ||
	    picture->qp > 51 || frame->output_size < SZ_1K)
		return -EINVAL;
	if (picture->idr) {
		if (picture->frame_num || picture->poc_lsb)
			return -EINVAL;
	} else if (!ws->last_headers || picture->frame_num != (u8)(last->frame_num + 1) ||
		   picture->poc_lsb != (u8)(last->poc_lsb + (ws->hevc ? 1 : 2)) ||
		   picture->visible_width != last->visible_width ||
		   picture->visible_height != last->visible_height ||
		   picture->interval_num != last->interval_num ||
		   picture->interval_den != last->interval_den) {
		return -EINVAL;
	}
	level = cedrus_a733_enc_avc_level(frame->width, frame->height,
					  picture->interval_num, picture->interval_den, ws->hevc);
	if (!level || frame->stride > CEDRUS_A733_ENC_MAX_STRIDE)
		return -ERANGE;

	/* This write selects the register mode without setting a trigger bit. */
	if (ws->hevc)
		writel(A733_ENC_AVC_MODE_HEVC, base + A733_ENC_AVC_TRIGGER);
	ret = cedrus_a733_enc_avc_program_frame(base, ws, frame, picture);
	if (ret)
		return ret;
	ret = cedrus_a733_enc_avc_prepare(base);
	if (ret)
		return ret;

	stride = DIV_ROUND_UP(frame->stride / 16, 48);
	size = ((frame->width / 8) << 16) | (frame->height / 8);
	writel(0, base + A733_ENC_ISP_CONTROL); /* NV12, no rotation, BT.601 */
	writel(0x03ff03ff, base + A733_ENC_ISP_REG_90);
	writel(0x00000200, base + A733_ENC_ISP_REG_F0);
	writel(size, base + A733_ENC_AVC_PIC_SIZE);
	writel((ws->hevc ? 0x1c << 16 : A733_ENC_AVC_NO_8X8_TRANSFORM) |
	       FIELD_PREP(A733_ENC_AVC_STRIDE_DIV48, stride) |
	       FIELD_PREP(A733_ENC_AVC_FIXED_QP, picture->qp), base + A733_ENC_AVC_PARA1);
	writel(0, base + A733_ENC_AVC_PARA2);
	if (ws->hevc) {
		writel(writer.para0, base + A733_ENC_AVC_PARA0);
		writel(picture->idr ? 0x08c00000 : 0x08400000, base + A733_ENC_AVC_ME);
		writel(picture->idr ? 0x3cc80020 : 0x3cc80072, base + A733_ENC_HEVC_LOOP_FILTER);
		writel(picture->idr ? 0x20 : 0x72, base + A733_ENC_HEVC_SLICE_FLAGS);
	} else {
		writel(A733_ENC_AVC_NO_MV_WRITEBACK | FIELD_PREP(A733_ENC_AVC_FME_SEARCH, 2),
		       base + A733_ENC_AVC_ME);
	}
	writel(0, base + A733_ENC_AVC_INTRA_REFRESH);
	writel(0, base + A733_ENC_AVC_RC_INIT);
	writel(0, base + A733_ENC_AVC_RC_MAD_TH0);
	writel(0, base + A733_ENC_AVC_RC_MAD_TH1);
	writel(0, base + A733_ENC_AVC_RC_MAD_TH2);
	writel(0, base + A733_ENC_AVC_RC_MAD_TH3);
	writel(ws->hevc ? 0x18000014 : 0x74000014, base + A733_ENC_AVC_RC_MAD_SUM);
	writel(ws->hevc ? 0x0c1e0084 : 0x0c1e0000, base + A733_ENC_AVC_TEMPORAL_FILTER);
	writel(ws->hevc && !picture->idr ? 0x00180004 : 0, base + A733_ENC_AVC_ME_THRESHOLDS0);
	writel(ws->hevc && !picture->idr ? 0x00800068 : 0, base + A733_ENC_AVC_ME_THRESHOLDS1);
	writel(0, base + A733_ENC_AVC_MAD);
	writel(0, base + A733_ENC_AVC_OVERTIME_MB);
	writel(0, base + A733_ENC_AVC_ME_INFO);
	writel(0, base + A733_ENC_AVC_HEADER_BITS);
	writel(0, base + A733_ENC_AVC_RESIDUAL_BITS);

	if (ws->hevc) {
		if (picture->idr) {
			cedrus_a733_hevc_vps(&writer, level);
			cedrus_a733_hevc_sps(&writer, frame, picture, level);
			cedrus_a733_hevc_pps(&writer);
		}
		cedrus_a733_hevc_slice(&writer, picture);
	} else {
		if (picture->idr) {
			cedrus_a733_avc_sps(&writer, frame, picture, level);
			cedrus_a733_avc_pps(&writer);
		}
		cedrus_a733_avc_slice(&writer, picture);
	}
	cedrus_a733_avc_wait_put(&writer);
	if (writer.error)
		return writer.error;

	ws->pending_picture = *picture;
	ws->pending_headers = true;
	ret = cedrus_a733_enc_avc_start(base, ws);
	if (ret)
		ws->pending_headers = false;
	return ret;
}

int cedrus_a733_enc_avc_irq(void __iomem *base)
{
	u32 status = readl(base + A733_ENC_AVC_STATUS) & A733_ENC_AVC_EVENTS;

	if (!status)
		return 0;

	writel(0, base + A733_ENC_AVC_IRQ_ENABLE);
	writel(status, base + A733_ENC_AVC_STATUS);
	status |= readl(base + A733_ENC_AVC_STATUS);
	if (status & A733_ENC_AVC_ERRORS)
		return -EIO;

	return 1;
}
