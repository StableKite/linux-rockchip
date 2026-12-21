// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2026 Alastair D'Silva <alastair@d-silva.org>
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "sun60i_de35_rcq.h"

#define SUN60I_DE35_TOP_GLB_STS		0x104
#define SUN60I_DE35_TOP_RCQ_FINISH	BIT(2)
#define SUN60I_DE35_TOP_RCQ_BUSY	BIT(4)
#define SUN60I_DE35_TOP_RCQ_CTL		0x110
#define SUN60I_DE35_TOP_RCQ_UPDATE	BIT(0)
#define SUN60I_DE35_TOP_RCQ_HADDR_L	0x114
#define SUN60I_DE35_TOP_RCQ_HADDR_H	0x118
#define SUN60I_DE35_TOP_RCQ_LEN		0x11c

#define SUN60I_DE35_RCQ_LEN_MASK		GENMASK(23, 0)
#define SUN60I_DE35_RCQ_HI_MASK		GENMASK(31, 24)
#define SUN60I_DE35_RCQ_HEAD_DIRTY	BIT(0)
#define SUN60I_DE35_RCQ_ALIGNMENT	32
#define SUN60I_DE35_RCQ_TIMEOUT_US	50000

struct sun60i_de35_rcq_head {
	__le32 low_addr;
	__le32 dw0;
	__le32 dirty;
	__le32 reg_offset;
};

struct sun60i_de35_rcq_block {
	u32 offset;
	u32 size;
	size_t slab_offset;
	bool dirty;
};

struct sun60i_de35_rcq_dma {
	struct device *dev;
	void *area;
	dma_addr_t address;
	size_t size;
	bool retained;
};

struct sun60i_de35_rcq {
	struct device *dev;
	u32 de_base_offset;
	void *shadow;
	struct sun60i_de35_rcq_dma backing;
	spinlock_t lock;
	unsigned int num_blocks;
	struct sun60i_de35_rcq_block blocks[];
};

struct sun60i_de35_rcq_queue {
	struct mutex lock;
	struct regmap *top;
	struct sun60i_de35_rcq *display;
	struct sun60i_de35_rcq *planes;
	struct sun60i_de35_rcq_head *heads;
	struct sun60i_de35_rcq_dma backing;
	bool in_flight;
};

static void sun60i_de35_rcq_free_dma(void *data)
{
	struct sun60i_de35_rcq_dma *dma = data;

	if (!dma->retained)
		dma_free_coherent(dma->dev, dma->size, dma->area, dma->address);
}

static int sun60i_de35_rcq_alloc_dma(struct device *dev,
				    struct sun60i_de35_rcq_dma *dma, size_t size)
{
	dma->dev = dev;
	dma->size = size;
	dma->area = dma_alloc_coherent(dev, size, &dma->address, GFP_KERNEL);
	if (!dma->area)
		return -ENOMEM;

	return devm_add_action_or_reset(dev, sun60i_de35_rcq_free_dma, dma);
}

void sun60i_de35_rcq_retain_dma(struct sun60i_de35_rcq_queue *queue)
{
	queue->backing.retained = true;
	queue->display->backing.retained = true;
	queue->planes->backing.retained = true;
}

static bool sun60i_de35_rcq_dma_valid(dma_addr_t addr, size_t size)
{
	return size && IS_ALIGNED(addr, SUN60I_DE35_RCQ_ALIGNMENT) &&
	       addr <= DMA_BIT_MASK(40) && size - 1 <= DMA_BIT_MASK(40) - addr;
}

static struct sun60i_de35_rcq_block *
sun60i_de35_rcq_find_block(struct sun60i_de35_rcq *rcq, unsigned int reg)
{
	unsigned int i;

	if (!IS_ALIGNED(reg, sizeof(u32)))
		return NULL;

	for (i = 0; i < rcq->num_blocks; i++) {
		struct sun60i_de35_rcq_block *block = &rcq->blocks[i];

		if (reg >= block->offset && reg - block->offset < block->size)
			return block;
	}

	return NULL;
}

static int sun60i_de35_rcq_reg_write(void *context, unsigned int reg,
				     unsigned int val)
{
	struct sun60i_de35_rcq *rcq = context;
	struct sun60i_de35_rcq_block *block = sun60i_de35_rcq_find_block(rcq, reg);
	unsigned long flags;
	__le32 *slot;

	if (!block)
		return -EINVAL;

	slot = rcq->shadow + block->slab_offset + (reg - block->offset);
	spin_lock_irqsave(&rcq->lock, flags);
	*slot = cpu_to_le32(val);
	block->dirty = true;
	spin_unlock_irqrestore(&rcq->lock, flags);

	return 0;
}

static int sun60i_de35_rcq_reg_read(void *context, unsigned int reg,
				    unsigned int *val)
{
	struct sun60i_de35_rcq *rcq = context;
	struct sun60i_de35_rcq_block *block = sun60i_de35_rcq_find_block(rcq, reg);
	unsigned long flags;
	const __le32 *slot;

	if (!block)
		return -EINVAL;

	slot = rcq->shadow + block->slab_offset + (reg - block->offset);
	spin_lock_irqsave(&rcq->lock, flags);
	*val = le32_to_cpu(*slot);
	spin_unlock_irqrestore(&rcq->lock, flags);

	return 0;
}

static const struct regmap_bus sun60i_de35_rcq_regmap_bus = {
	.reg_write = sun60i_de35_rcq_reg_write,
	.reg_read = sun60i_de35_rcq_reg_read,
};

struct regmap *
sun60i_de35_rcq_regmap_init(struct device *dev, u32 window_size, u32 de_base_offset,
			   const struct sun60i_de35_rcq_block_desc *descs,
			   unsigned int num_blocks, const struct regmap_config *config,
			   struct sun60i_de35_rcq **rcq_out)
{
	struct sun60i_de35_rcq *rcq;
	struct regmap *map;
	size_t slab_size = 0;
	u32 previous_end = 0;
	unsigned int i;
	int ret;

	if (!num_blocks || de_base_offset > U32_MAX - window_size)
		return ERR_PTR(-EINVAL);

	rcq = devm_kzalloc(dev, struct_size(rcq, blocks, num_blocks), GFP_KERNEL);
	if (!rcq)
		return ERR_PTR(-ENOMEM);

	rcq->dev = dev;
	rcq->de_base_offset = de_base_offset;
	rcq->num_blocks = num_blocks;
	spin_lock_init(&rcq->lock);

	for (i = 0; i < num_blocks; i++) {
		struct sun60i_de35_rcq_block *block = &rcq->blocks[i];
		u32 offset = descs[i].offset;
		u32 size = descs[i].size;

		if (!size || !FIELD_FIT(SUN60I_DE35_RCQ_LEN_MASK, size) ||
		    !IS_ALIGNED(size | offset, sizeof(u32)) ||
		    offset < previous_end || offset > window_size ||
		    size > window_size - offset)
			return ERR_PTR(-EINVAL);

		block->offset = offset;
		block->size = size;
		block->slab_offset = slab_size;
		block->dirty = true;
		previous_end = offset + size;
		if (check_add_overflow(slab_size, (size_t)ALIGN(size, SUN60I_DE35_RCQ_ALIGNMENT),
				       &slab_size))
			return ERR_PTR(-EOVERFLOW);
	}

	/* DE3.5 register SRAM has undefined values after reset. */
	rcq->shadow = devm_kzalloc(dev, slab_size, GFP_KERNEL);
	if (!rcq->shadow)
		return ERR_PTR(-ENOMEM);

	ret = sun60i_de35_rcq_alloc_dma(dev, &rcq->backing, slab_size);
	if (ret)
		return ERR_PTR(ret);
	if (!sun60i_de35_rcq_dma_valid(rcq->backing.address, slab_size))
		return ERR_PTR(-ERANGE);

	map = devm_regmap_init(dev, &sun60i_de35_rcq_regmap_bus, rcq, config);
	if (!IS_ERR(map))
		*rcq_out = rcq;

	return map;
}

struct sun60i_de35_rcq_queue *
sun60i_de35_rcq_queue_init(struct device *dev, struct regmap *top,
			  struct sun60i_de35_rcq *display, struct sun60i_de35_rcq *planes)
{
	struct sun60i_de35_rcq_queue *queue;
	size_t count, bytes;
	int ret;

	/* All DMA source addresses belong to the controller that submits them. */
	if (display == planes || display->dev != dev || planes->dev != dev)
		return ERR_PTR(-EINVAL);
	if (check_add_overflow((size_t)display->num_blocks, (size_t)planes->num_blocks, &count) ||
	    count > U32_MAX / sizeof(*queue->heads) - 1)
		return ERR_PTR(-EOVERFLOW);

	queue = devm_kzalloc(dev, sizeof(*queue), GFP_KERNEL);
	if (!queue)
		return ERR_PTR(-ENOMEM);

	bytes = ALIGN(count, 2) * sizeof(*queue->heads);
	ret = sun60i_de35_rcq_alloc_dma(dev, &queue->backing, bytes);
	if (ret)
		return ERR_PTR(ret);
	queue->heads = queue->backing.area;
	if (!sun60i_de35_rcq_dma_valid(queue->backing.address, bytes))
		return ERR_PTR(-ERANGE);

	mutex_init(&queue->lock);
	queue->top = top;
	queue->display = display;
	queue->planes = planes;

	return queue;
}

static struct sun60i_de35_rcq_head *
sun60i_de35_rcq_collect(struct sun60i_de35_rcq *rcq, struct sun60i_de35_rcq_head *head)
{
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&rcq->lock, flags);
	for (i = 0; i < rcq->num_blocks; i++) {
		struct sun60i_de35_rcq_block *block = &rcq->blocks[i];
		dma_addr_t addr = rcq->backing.address + block->slab_offset;

		if (!block->dirty)
			continue;

		memcpy(rcq->backing.area + block->slab_offset,
		       rcq->shadow + block->slab_offset, block->size);
		head->low_addr = cpu_to_le32(lower_32_bits(addr));
		head->dw0 = cpu_to_le32(FIELD_PREP(SUN60I_DE35_RCQ_LEN_MASK, block->size) |
					FIELD_PREP(SUN60I_DE35_RCQ_HI_MASK, upper_32_bits(addr)));
		head->dirty = cpu_to_le32(SUN60I_DE35_RCQ_HEAD_DIRTY);
		head->reg_offset = cpu_to_le32(rcq->de_base_offset + block->offset);
		block->dirty = false;
		head++;
	}
	spin_unlock_irqrestore(&rcq->lock, flags);

	return head;
}

static void sun60i_de35_rcq_redirty(struct sun60i_de35_rcq *rcq)
{
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&rcq->lock, flags);
	for (i = 0; i < rcq->num_blocks; i++)
		rcq->blocks[i].dirty = true;
	spin_unlock_irqrestore(&rcq->lock, flags);
}

static int sun60i_de35_rcq_wait_idle(struct sun60i_de35_rcq_queue *queue)
{
	unsigned int status;
	int ret;

	if (!queue->in_flight)
		return regmap_read_poll_timeout(queue->top, SUN60I_DE35_TOP_GLB_STS,
						status, !(status & SUN60I_DE35_TOP_RCQ_BUSY),
						50, SUN60I_DE35_RCQ_TIMEOUT_US);

	/* UPDATE requests a fetch. FINISH confirms the DMA window is reusable. */
	ret = regmap_read_poll_timeout(queue->top, SUN60I_DE35_TOP_GLB_STS, status,
				       (status & (SUN60I_DE35_TOP_RCQ_FINISH |
						  SUN60I_DE35_TOP_RCQ_BUSY)) ==
						SUN60I_DE35_TOP_RCQ_FINISH,
				       50, SUN60I_DE35_RCQ_TIMEOUT_US);
	if (ret)
		return ret;

	queue->in_flight = false;
	return 0;
}

int sun60i_de35_rcq_commit(struct sun60i_de35_rcq_queue *queue)
{
	struct sun60i_de35_rcq_head *end;
	size_t count;
	int ret;

	mutex_lock(&queue->lock);
	ret = sun60i_de35_rcq_wait_idle(queue);
	if (ret)
		goto out;

	ret = regmap_write(queue->top, SUN60I_DE35_TOP_GLB_STS, SUN60I_DE35_TOP_RCQ_FINISH);
	if (ret)
		goto out;

	end = sun60i_de35_rcq_collect(queue->display, queue->heads);
	end = sun60i_de35_rcq_collect(queue->planes, end);
	count = end - queue->heads;
	if (!count)
		goto out;

	/* Hardware fetches descriptor pairs. The padding entry is inert. */
	if (count & 1) {
		memset(end, 0, sizeof(*end));
		count++;
	}

	dma_wmb();
	ret = regmap_write(queue->top, SUN60I_DE35_TOP_RCQ_HADDR_L,
			   lower_32_bits(queue->backing.address));
	if (ret)
		goto err_redirty;
	ret = regmap_write(queue->top, SUN60I_DE35_TOP_RCQ_HADDR_H,
			   upper_32_bits(queue->backing.address));
	if (ret)
		goto err_redirty;
	ret = regmap_write(queue->top, SUN60I_DE35_TOP_RCQ_LEN, count * sizeof(*end));
	if (ret)
		goto err_redirty;

	/* A failed write cannot prove that the request did not reach hardware. */
	queue->in_flight = true;
	ret = regmap_write(queue->top, SUN60I_DE35_TOP_RCQ_CTL, SUN60I_DE35_TOP_RCQ_UPDATE);
	if (!ret)
		goto out;

err_redirty:
	sun60i_de35_rcq_redirty(queue->display);
	sun60i_de35_rcq_redirty(queue->planes);
out:
	mutex_unlock(&queue->lock);
	return ret;
}

bool sun60i_de35_rcq_pending(struct sun60i_de35_rcq_queue *queue)
{
	bool pending;

	mutex_lock(&queue->lock);
	pending = queue->in_flight;
	mutex_unlock(&queue->lock);

	return pending;
}

int sun60i_de35_rcq_drain(struct sun60i_de35_rcq_queue *queue)
{
	int ret;

	mutex_lock(&queue->lock);
	ret = sun60i_de35_rcq_wait_idle(queue);
	mutex_unlock(&queue->lock);

	return ret;
}
