// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A733 IOMMU v2, 4 KiB translation tables.
 *
 * The entry encoding follows Allwinner's GPL sunxi-iommu-pgtable.c.
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/log2.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "sun60i-iommu-pgtable.h"

#define SUN60I_PT_SHIFT		12
#define SUN60I_PD_SHIFT		22
#define SUN60I_PTES		BIT(SUN60I_PD_SHIFT - SUN60I_PT_SHIFT)
#define SUN60I_DTES		BIT(SUN60I_IOMMU_IOVA_BITS - SUN60I_PD_SHIFT)
#define SUN60I_ROOT_SIZE	(SUN60I_DTES * sizeof(__le32))
#define SUN60I_ADDR_LIMIT	BIT_ULL(SUN60I_IOMMU_IOVA_BITS)

#define SUN60I_ENTRY_HIGH	GENMASK(9, 8)
#define SUN60I_DTE_VALID	BIT(0)
#define SUN60I_PTE_VALID	BIT(1)
#define SUN60I_PTE_READ		BIT(2)
#define SUN60I_PTE_WRITE	BIT(3)

struct sun60i_iommu_leaf {
	__le32 *entries;
	dma_addr_t dma;
};

struct sun60i_iommu_pgtable {
	struct device *dev;
	struct dma_pool *pool;
	__le32 *root;
	dma_addr_t root_dma;
	raw_spinlock_t lock; /* Protects the software leaf array and its entries. */
	struct sun60i_iommu_leaf leaves[SUN60I_DTES];
};

static bool sun60i_ram_range(phys_addr_t addr, size_t size)
{
	/*
	 * Accept the identity-mapped part of the controller's DRAM aperture.
	 * The low bus window aliases upper DRAM and cannot be used for MMIO.
	 */
	return addr >= SZ_1G && addr < SUN60I_ADDR_LIMIT &&
	       size <= SUN60I_ADDR_LIMIT - addr;
}

static bool sun60i_iova_range(unsigned long iova, size_t size)
{
	return size && IS_ALIGNED(size | iova, SUN60I_IOMMU_PAGE_SIZE) &&
	       iova < SUN60I_ADDR_LIMIT && size <= SUN60I_ADDR_LIMIT - iova;
}

static __le32 sun60i_entry(u64 addr, u32 flags)
{
	return cpu_to_le32(lower_32_bits(addr) |
			   FIELD_PREP(SUN60I_ENTRY_HIGH, upper_32_bits(addr)) |
			   flags);
}

struct sun60i_iommu_pgtable *sun60i_iommu_pgtable_alloc(struct device *dev)
{
	struct sun60i_iommu_pgtable *table;
	int ret = -ENOMEM;

	table = kvzalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return ERR_PTR(-ENOMEM);

	table->dev = dev;
	raw_spin_lock_init(&table->lock);

	table->root = dma_alloc_coherent(dev, SUN60I_ROOT_SIZE,
					 &table->root_dma, GFP_KERNEL);
	if (!table->root)
		goto err_table;

	if (!IS_ALIGNED(table->root_dma, SUN60I_ROOT_SIZE) ||
	    !sun60i_ram_range(table->root_dma, SUN60I_ROOT_SIZE)) {
		ret = -ERANGE;
		goto err_root;
	}

	table->pool = dma_pool_create("sun60i-iommu-leaf", dev,
				      SUN60I_IOMMU_PAGE_SIZE,
				      SUN60I_IOMMU_PAGE_SIZE, 0);
	if (!table->pool)
		goto err_root;

	/* The controller may publish the root immediately after this call. */
	dma_wmb();
	return table;

err_root:
	dma_free_coherent(dev, SUN60I_ROOT_SIZE, table->root, table->root_dma);
err_table:
	kvfree(table);
	return ERR_PTR(ret);
}

void sun60i_iommu_pgtable_free(struct sun60i_iommu_pgtable *table)
{
	unsigned int i;

	for (i = 0; i < SUN60I_DTES; i++) {
		struct sun60i_iommu_leaf *leaf = &table->leaves[i];

		if (leaf->entries)
			dma_pool_free(table->pool, leaf->entries, leaf->dma);
	}

	dma_pool_destroy(table->pool);
	dma_free_coherent(table->dev, SUN60I_ROOT_SIZE, table->root,
			  table->root_dma);
	kvfree(table);
}

u32 sun60i_iommu_pgtable_ttb(const struct sun60i_iommu_pgtable *table)
{
	return table->root_dma >> ilog2(SUN60I_ROOT_SIZE);
}

static int sun60i_map_leaf(struct sun60i_iommu_pgtable *table,
			   unsigned long iova, phys_addr_t paddr,
			   unsigned int count, u32 flags, gfp_t gfp)
{
	unsigned int first = (iova >> SUN60I_PT_SHIFT) % SUN60I_PTES;
	unsigned int dir = iova >> SUN60I_PD_SHIFT;
	struct sun60i_iommu_leaf *leaf = &table->leaves[dir];
	struct sun60i_iommu_leaf new = {};
	unsigned long irq_flags;
	__le32 *entries;
	unsigned int i;
	int ret = 0;

	raw_spin_lock_irqsave(&table->lock, irq_flags);
	if (!leaf->entries) {
		raw_spin_unlock_irqrestore(&table->lock, irq_flags);
		new.entries = dma_pool_zalloc(table->pool, gfp, &new.dma);
		if (!new.entries)
			return -ENOMEM;
		if (!IS_ALIGNED(new.dma, SUN60I_IOMMU_PAGE_SIZE) ||
		    !sun60i_ram_range(new.dma, SUN60I_IOMMU_PAGE_SIZE)) {
			ret = -ERANGE;
			goto out_free;
		}
		raw_spin_lock_irqsave(&table->lock, irq_flags);
	}

	entries = leaf->entries ? leaf->entries : new.entries;
	for (i = 0; i < count; i++) {
		if (le32_to_cpu(entries[first + i]) & SUN60I_PTE_VALID) {
			ret = -EEXIST;
			goto out_unlock;
		}
	}

	for (i = 0; i < count; i++, paddr += SUN60I_IOMMU_PAGE_SIZE)
		WRITE_ONCE(entries[first + i], sun60i_entry(paddr, flags));

	if (!leaf->entries) {
		/* Do not expose a directory entry ahead of the initialized leaf. */
		dma_wmb();
		WRITE_ONCE(table->root[dir], sun60i_entry(new.dma, SUN60I_DTE_VALID));
		*leaf = new;
		new.entries = NULL;
	}

	dma_wmb();
out_unlock:
	raw_spin_unlock_irqrestore(&table->lock, irq_flags);
out_free:
	if (new.entries)
		dma_pool_free(table->pool, new.entries, new.dma);
	return ret;
}

int sun60i_iommu_pgtable_map(struct sun60i_iommu_pgtable *table,
			    unsigned long iova, phys_addr_t paddr,
			    size_t size, int prot, gfp_t gfp, size_t *mapped)
{
	u32 flags = SUN60I_PTE_VALID;

	if (!sun60i_iova_range(iova, size) ||
	    !IS_ALIGNED(paddr, SUN60I_IOMMU_PAGE_SIZE) ||
	    !sun60i_ram_range(paddr, size))
		return -ERANGE;

	if (!(prot & (IOMMU_READ | IOMMU_WRITE)) ||
	    (prot & (IOMMU_MMIO | IOMMU_PRIV | IOMMU_CACHE)))
		return -EINVAL;

	if (prot & IOMMU_READ)
		flags |= SUN60I_PTE_READ;
	if (prot & IOMMU_WRITE)
		flags |= SUN60I_PTE_WRITE;

	while (size) {
		size_t bytes = min(size, BIT(SUN60I_PD_SHIFT) -
				   (iova % BIT(SUN60I_PD_SHIFT)));
		int ret;

		ret = sun60i_map_leaf(table, iova, paddr,
				      bytes >> SUN60I_PT_SHIFT, flags, gfp);
		if (ret)
			return ret;

		*mapped += bytes;
		iova += bytes;
		paddr += bytes;
		size -= bytes;
	}

	return 0;
}

size_t sun60i_iommu_pgtable_unmap(struct sun60i_iommu_pgtable *table,
				 unsigned long iova, size_t size)
{
	size_t done = 0;

	if (!sun60i_iova_range(iova, size))
		return 0;

	/*
	 * Retain empty leaves until the root is unreachable. The intermediate
	 * walker cache may still hold their addresses after a leaf unmap.
	 */
	while (done < size) {
		unsigned int first = (iova >> SUN60I_PT_SHIFT) % SUN60I_PTES;
		unsigned int count = min_t(size_t, (size - done) >> SUN60I_PT_SHIFT,
					   SUN60I_PTES - first);
		struct sun60i_iommu_leaf *leaf = &table->leaves[iova >> SUN60I_PD_SHIFT];
		unsigned long irq_flags;
		unsigned int i = 0;

		raw_spin_lock_irqsave(&table->lock, irq_flags);
		if (leaf->entries) {
			for (; i < count; i++) {
				__le32 *entry = &leaf->entries[first + i];

				if (!(le32_to_cpu(*entry) & SUN60I_PTE_VALID))
					break;
				WRITE_ONCE(*entry, 0);
			}
			dma_wmb();
		}
		raw_spin_unlock_irqrestore(&table->lock, irq_flags);

		done += i * SUN60I_IOMMU_PAGE_SIZE;
		iova += i * SUN60I_IOMMU_PAGE_SIZE;
		if (i != count)
			break;
	}
	return done;
}

phys_addr_t sun60i_iommu_pgtable_iova_to_phys(struct sun60i_iommu_pgtable *table,
					    unsigned long iova)
{
	struct sun60i_iommu_leaf *leaf;
	unsigned long irq_flags;
	u32 entry = 0;

	if (iova >= SUN60I_ADDR_LIMIT)
		return 0;

	leaf = &table->leaves[iova >> SUN60I_PD_SHIFT];
	raw_spin_lock_irqsave(&table->lock, irq_flags);
	if (leaf->entries)
		entry = le32_to_cpu(leaf->entries[(iova >> SUN60I_PT_SHIFT) % SUN60I_PTES]);
	raw_spin_unlock_irqrestore(&table->lock, irq_flags);

	if (!(entry & SUN60I_PTE_VALID))
		return 0;

	return (u64)FIELD_GET(SUN60I_ENTRY_HIGH, entry) << 32 |
	       (entry & GENMASK(31, SUN60I_PT_SHIFT)) |
	       (iova % SUN60I_IOMMU_PAGE_SIZE);
}
