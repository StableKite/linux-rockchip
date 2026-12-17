/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CEDRUS_A733_ENC_VIDEO_H
#define __CEDRUS_A733_ENC_VIDEO_H

#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>

struct cedrus_a733_enc_avc_picture;
struct cedrus_a733_enc_frame;

struct cedrus_a733_enc_video {
	struct v4l2_fh fh;
	struct device *dev;
	/* Serializes format changes and vb2 queue operations. */
	struct mutex *lock;
	/* Serializes encoder drain with worker completion and queue changes. */
	struct mutex *state_lock;
	struct v4l2_pix_format source;
	struct v4l2_rect crop;
	struct v4l2_fract interval;
	u32 capture_size;
	u32 capture_format;
	bool aborted;
	bool force_idr;
};

extern const struct v4l2_ioctl_ops cedrus_a733_enc_video_ioctl_ops;

/* The video node and both vb2 queues share the ioctl lock supplied here. */
void cedrus_a733_enc_video_init(struct cedrus_a733_enc_video *ctx,
				struct device *dev, struct mutex *lock, struct mutex *state_lock);
int cedrus_a733_enc_video_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst);
u32 cedrus_a733_enc_capture_size(const struct cedrus_a733_enc_video *ctx);

/* Copy from vb2 into driver-owned storage before exposing it to the encoder. */
int cedrus_a733_enc_video_stage(struct cedrus_a733_enc_video *ctx, struct vb2_buffer *src,
				void *input, struct cedrus_a733_enc_frame *frame,
				struct cedrus_a733_enc_avc_picture *picture);

/* The hardware must have finished writing the private bitstream buffer. */
int cedrus_a733_enc_video_publish(struct vb2_v4l2_buffer *src, struct vb2_v4l2_buffer *dst,
				  const void *bitstream, u32 capacity, u32 bits, bool idr);
void cedrus_a733_enc_video_job_finish(struct cedrus_a733_enc_video *ctx, struct vb2_v4l2_buffer *src,
				      struct vb2_v4l2_buffer *dst, bool done);

#endif
