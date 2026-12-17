/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SUN60I_IOMMU_PGTABLE_H
#define __SUN60I_IOMMU_PGTABLE_H

#include <linux/gfp_types.h>
#include <linux/types.h>

struct device;
struct sun60i_iommu_pgtable;

#define SUN60I_IOMMU_IOVA_BITS	34
#define SUN60I_IOMMU_PAGE_SIZE	4096UL

struct sun60i_iommu_pgtable *sun60i_iommu_pgtable_alloc(struct device *dev);
/* The controller must have stopped all walks before freeing the tables. */
void sun60i_iommu_pgtable_free(struct sun60i_iommu_pgtable *table);
u32 sun60i_iommu_pgtable_ttb(const struct sun60i_iommu_pgtable *table);

int sun60i_iommu_pgtable_map(struct sun60i_iommu_pgtable *table,
			    unsigned long iova, phys_addr_t paddr,
			    size_t size, int prot, gfp_t gfp, size_t *mapped);
/* The controller must synchronize its translation caches before IOVA reuse. */
size_t sun60i_iommu_pgtable_unmap(struct sun60i_iommu_pgtable *table,
				 unsigned long iova, size_t size);
phys_addr_t sun60i_iommu_pgtable_iova_to_phys(struct sun60i_iommu_pgtable *table,
					    unsigned long iova);

#endif
