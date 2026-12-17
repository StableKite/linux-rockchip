/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CEDRUS_A733_ENC_AVC_H
#define __CEDRUS_A733_ENC_AVC_H

#include <linux/io.h>

#define CEDRUS_A733_ENC_MAX_STRIDE	(15 * 48 * 16)

struct cedrus_a733_enc_frame;
struct device;

struct cedrus_a733_enc_avc_picture {
	u32 visible_width;
	u32 visible_height;
	u32 interval_num;
	u32 interval_den;
	u8 qp;
	u8 frame_num;
	u8 poc_lsb;
	u8 idr_pic_id;
	bool idr;
};

struct cedrus_a733_enc_avc_workspace {
	struct device *dev;
	void *cpu;
	dma_addr_t dma;
	size_t size;
	u32 width;
	u32 height;
	u32 rec_luma;
	u32 rec_size;
	u32 subpix_size;
	u32 mb_info_size;
	struct cedrus_a733_enc_avc_picture pending_picture;
	struct cedrus_a733_enc_avc_picture last_picture;
	u8 ref_index;
	u8 active_index;
	bool ref_valid;
	bool active;
	bool pending_headers;
	bool last_headers;
	bool hevc;
};

unsigned int cedrus_a733_enc_avc_level(u32 width, u32 height, u32 interval_num, u32 interval_den,
				     bool hevc);
int cedrus_a733_enc_avc_alloc(struct device *dev,
			      struct cedrus_a733_enc_avc_workspace *ws,
			      u32 width, u32 height, bool hevc);
int cedrus_a733_enc_avc_free(struct cedrus_a733_enc_avc_workspace *ws);

/* Prepare an idle encoder before programming buffers and emitting headers. */
int cedrus_a733_enc_avc_prepare(void __iomem *base);

/* A failed submission may still own DMA if header output has begun. */
int cedrus_a733_enc_avc_submit(void __iomem *base,
			       struct cedrus_a733_enc_avc_workspace *ws,
			       const struct cedrus_a733_enc_frame *frame,
			       const struct cedrus_a733_enc_avc_picture *picture);

/* The caller must have confirmed that DMA has stopped for this frame. */
void cedrus_a733_enc_avc_finish(struct cedrus_a733_enc_avc_workspace *ws,
				bool success);

/* Returns 0 for no event, 1 for AVC finish or -EIO for an AVC error. */
int cedrus_a733_enc_avc_irq(void __iomem *base);

#endif
