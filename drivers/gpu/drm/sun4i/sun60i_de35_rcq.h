/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2026 Alastair D'Silva <alastair@d-silva.org>
 */
#ifndef _SUN60I_DE35_RCQ_H_
#define _SUN60I_DE35_RCQ_H_

#include <linux/types.h>

struct device;
struct regmap;
struct regmap_config;
struct sun60i_de35_rcq;
struct sun60i_de35_rcq_queue;

struct sun60i_de35_rcq_block_desc {
	u32 offset;
	u32 size;
};

struct regmap *
sun60i_de35_rcq_regmap_init(struct device *dev, u32 window_size, u32 de_base_offset,
			   const struct sun60i_de35_rcq_block_desc *descs,
			   unsigned int num_blocks, const struct regmap_config *config,
			   struct sun60i_de35_rcq **rcq_out);

struct sun60i_de35_rcq_queue *
sun60i_de35_rcq_queue_init(struct device *dev, struct regmap *top,
			  struct sun60i_de35_rcq *display, struct sun60i_de35_rcq *planes);

int sun60i_de35_rcq_commit(struct sun60i_de35_rcq_queue *queue);
bool sun60i_de35_rcq_pending(struct sun60i_de35_rcq_queue *queue);

/*
 * Drain while clocks and the power domain are still active. If drain fails,
 * the caller must reset the DMA engine before releasing its buffers.
 */
int sun60i_de35_rcq_drain(struct sun60i_de35_rcq_queue *queue);
void sun60i_de35_rcq_retain_dma(struct sun60i_de35_rcq_queue *queue);

#endif /* _SUN60I_DE35_RCQ_H_ */
