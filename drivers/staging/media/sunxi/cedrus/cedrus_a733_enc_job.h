/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CEDRUS_A733_ENC_JOB_H
#define __CEDRUS_A733_ENC_JOB_H

#include <linux/completion.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>

#include "cedrus_a733_enc_video.h"

struct cedrus_a733_enc_buffers;
struct cedrus_a733_enc_power;

struct cedrus_a733_enc_engine {
	struct device *dev;
	void __iomem *base;
	struct cedrus_a733_enc_power *power;
	int irq;
	struct v4l2_m2m_dev *m2m;
	struct mutex state_lock;
	struct work_struct work;
	struct completion finished;
	int irq_result;
	/* An unresolved bus master owns these allocations and a runtime-PM ref. */
	struct cedrus_a733_enc_buffers *held;
};

struct cedrus_a733_enc_session {
	struct cedrus_a733_enc_video video;
	struct cedrus_a733_enc_engine *engine;
	struct cedrus_a733_enc_buffers *buffers;
	struct list_head entry;
};

/* The caller must provide initialized power resources and the encoder's dedicated IRQ. */
int cedrus_a733_enc_engine_init(struct cedrus_a733_enc_engine *engine,
				struct cedrus_a733_enc_power *power, int irq);
/* Call after closing admission. Mem2mem remains alive until the last session. */
void cedrus_a733_enc_engine_stop(struct cedrus_a733_enc_engine *engine);
/* The video node's caller initializes video.fh before initializing the session. */
int cedrus_a733_enc_session_init(struct cedrus_a733_enc_session *session,
				 struct cedrus_a733_enc_engine *engine, struct mutex *lock);
/* The mem2mem core must join the entire job-finish path before freeing the context. */
void cedrus_a733_enc_session_cleanup(struct cedrus_a733_enc_session *session);
void cedrus_a733_enc_session_release_buffers(struct cedrus_a733_enc_session *session);

#endif
