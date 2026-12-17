// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2016-2018 Etnaviv Project
 */

#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "etnaviv_cmdbuf.h"
#include "etnaviv_gpu.h"
#include "etnaviv_mmu.h"
#include "state.xml.h"
#include "state_hi.xml.h"

#define MMUv2_PTE_PRESENT		BIT(0)
#define MMUv2_PTE_EXCEPTION		BIT(1)
#define MMUv2_PTE_WRITEABLE		BIT(2)

#define MMUv2_MTLB_MASK			0xffc00000
#define MMUv2_MTLB_SHIFT		22
#define MMUv2_STLB_MASK			0x003ff000
#define MMUv2_STLB_SHIFT		12

#define MMUv2_MAX_STLB_ENTRIES		1024
#define MMUv2_MODE1K_MTLB_ENTRIES	256
#define MMUv2_MODE1K_MTLB_SHIFT		24
#define MMUv2_MODE1K_STLB_MASK		0x00fff000
#define MMUv2_MTLB_PAGE_1M		BIT(3)
#define MMUv2_VIP_SRAM_SIZE		SZ_512K
#define VIVS_MMUv2_PD_ENTRY		0x003b4
#define VIVS_MMUv2_SEC_CONTROL_PD_MODE	BIT(5)

struct etnaviv_iommuv2_context {
	struct etnaviv_iommu_context base;
	unsigned short id;
	/* M(aster) TLB aka first level pagetable */
	u32 *mtlb_cpu;
	dma_addr_t mtlb_dma;
	/* S(lave) TLB aka second level pagetable */
	u32 *stlb_cpu[MMUv2_MAX_STLB_ENTRIES];
	dma_addr_t stlb_dma[MMUv2_MAX_STLB_ENTRIES];
};

static struct etnaviv_iommuv2_context *
to_v2_context(struct etnaviv_iommu_context *context)
{
	return container_of(context, struct etnaviv_iommuv2_context, base);
}

static size_t etnaviv_iommuv2_stlb_size(bool pdmode, unsigned int mtlb)
{
	/* The first PDMODE entry uses 1 MiB pages for on-chip VIP SRAM. */
	return pdmode && mtlb ? SZ_16K : SZ_4K;
}

static unsigned int etnaviv_iommuv2_mtlb_entries(bool pdmode)
{
	return pdmode ? MMUv2_MODE1K_MTLB_ENTRIES : MMUv2_MAX_STLB_ENTRIES;
}

static void etnaviv_iommuv2_free(struct etnaviv_iommu_context *context)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	bool pdmode = context->global->v2.is_pdmode;
	unsigned int i;

	drm_mm_takedown(&context->mm);

	for (i = 0; i < etnaviv_iommuv2_mtlb_entries(pdmode); i++) {
		if (v2_context->stlb_cpu[i])
			dma_free_wc(context->global->dev,
				    etnaviv_iommuv2_stlb_size(pdmode, i),
				    v2_context->stlb_cpu[i],
				    v2_context->stlb_dma[i]);
	}

	dma_free_wc(context->global->dev, SZ_4K, v2_context->mtlb_cpu,
		    v2_context->mtlb_dma);

	clear_bit(v2_context->id, context->global->v2.pta_alloc);

	vfree(v2_context);
}

static u32 etnaviv_iommuv2_pte(u64 paddr, unsigned int flags)
{
	return lower_32_bits(paddr) | ((upper_32_bits(paddr) & 0xff) << 4) | flags;
}

static u32 etnaviv_iommuv2_unmapped_pte(struct etnaviv_iommu_global *global)
{
	if (global->v2.is_pdmode)
		return etnaviv_iommuv2_pte(global->bad_page_dma,
					 MMUv2_PTE_PRESENT | MMUv2_PTE_EXCEPTION |
					 MMUv2_PTE_WRITEABLE);

	return MMUv2_PTE_EXCEPTION;
}

static int etnaviv_iommuv2_ensure_stlb(struct etnaviv_iommuv2_context *v2_context,
				      unsigned int mtlb)
{
	struct etnaviv_iommu_global *global = v2_context->base.global;
	bool pdmode = global->v2.is_pdmode;
	size_t bytes = etnaviv_iommuv2_stlb_size(pdmode, mtlb);
	dma_addr_t dma;
	u32 *table;
	u32 flags = MMUv2_PTE_PRESENT;

	if (v2_context->stlb_cpu[mtlb])
		return 0;

	table = dma_alloc_wc(global->dev, bytes, &dma, GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	/* MTLB entries only have room for a 32-bit STLB address. */
	if (pdmode && (upper_32_bits(dma) || !IS_ALIGNED(dma, bytes))) {
		dma_free_wc(global->dev, bytes, table, dma);
		return -ERANGE;
	}

	if (pdmode && mtlb == 0) {
		/* Match the VIPLite aperture, including its trailing guard page. */
		unsigned int pages = ETNAVIV_VIP_SRAM_VA / SZ_1M +
				     DIV_ROUND_UP(MMUv2_VIP_SRAM_SIZE, SZ_1M) + 1;

		memset32(table, MMUv2_PTE_EXCEPTION, bytes / sizeof(*table));
		memset32(table, MMUv2_PTE_PRESENT | MMUv2_PTE_WRITEABLE, pages);
		flags |= MMUv2_MTLB_PAGE_1M;
	} else {
		memset32(table, etnaviv_iommuv2_unmapped_pte(global), bytes / sizeof(*table));
	}

	v2_context->stlb_cpu[mtlb] = table;
	v2_context->stlb_dma[mtlb] = dma;
	dma_wmb();
	v2_context->mtlb_cpu[mtlb] = lower_32_bits(dma) | flags;

	return 0;
}

static int etnaviv_iommuv2_indices(struct etnaviv_iommu_global *global,
				 unsigned long iova, size_t size,
				 unsigned int *mtlb, unsigned int *stlb)
{
	if (size != SZ_4K)
		return -EINVAL;

	if (global->v2.is_pdmode) {
		if (iova < SZ_16M || upper_32_bits(iova) || !IS_ALIGNED(iova, SZ_4K))
			return -EINVAL;

		*mtlb = iova >> MMUv2_MODE1K_MTLB_SHIFT;
		*stlb = (iova & MMUv2_MODE1K_STLB_MASK) >> MMUv2_STLB_SHIFT;
	} else {
		*mtlb = (iova & MMUv2_MTLB_MASK) >> MMUv2_MTLB_SHIFT;
		*stlb = (iova & MMUv2_STLB_MASK) >> MMUv2_STLB_SHIFT;
	}

	return 0;
}

static int etnaviv_iommuv2_map(struct etnaviv_iommu_context *context,
			      unsigned long iova, phys_addr_t paddr,
			      size_t size, int prot)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	bool pdmode = context->global->v2.is_pdmode;
	unsigned int mtlb, stlb;
	u32 flags = MMUv2_PTE_PRESENT;
	int ret;

	ret = etnaviv_iommuv2_indices(context->global, iova, size, &mtlb, &stlb);
	if (ret)
		return ret;

	if (pdmode) {
		if (upper_32_bits(paddr) > 0xff || !IS_ALIGNED(paddr, SZ_4K))
			return -EINVAL;
		flags |= MMUv2_PTE_EXCEPTION;
	}
	if (prot & ETNAVIV_PROT_WRITE)
		flags |= MMUv2_PTE_WRITEABLE;

	ret = etnaviv_iommuv2_ensure_stlb(v2_context, mtlb);
	if (ret)
		return ret;

	v2_context->stlb_cpu[mtlb][stlb] = etnaviv_iommuv2_pte(paddr, flags);
	dma_wmb();

	return 0;
}

static size_t etnaviv_iommuv2_unmap(struct etnaviv_iommu_context *context,
				       unsigned long iova, size_t size)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	unsigned int mtlb, stlb;

	if (etnaviv_iommuv2_indices(context->global, iova, size, &mtlb, &stlb) ||
	    !v2_context->stlb_cpu[mtlb])
		return 0;

	v2_context->stlb_cpu[mtlb][stlb] = etnaviv_iommuv2_unmapped_pte(context->global);
	dma_wmb();

	return SZ_4K;
}

static size_t etnaviv_iommuv2_dump_size(struct etnaviv_iommu_context *context)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	bool pdmode = context->global->v2.is_pdmode;
	size_t dump_size = SZ_4K;
	unsigned int i;

	for (i = 0; i < etnaviv_iommuv2_mtlb_entries(pdmode); i++)
		if (v2_context->mtlb_cpu[i] & MMUv2_PTE_PRESENT)
			dump_size += etnaviv_iommuv2_stlb_size(pdmode, i);

	return dump_size;
}

static void etnaviv_iommuv2_dump(struct etnaviv_iommu_context *context, void *buf)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	bool pdmode = context->global->v2.is_pdmode;
	unsigned int i;

	memcpy(buf, v2_context->mtlb_cpu, SZ_4K);
	buf += SZ_4K;
	for (i = 0; i < etnaviv_iommuv2_mtlb_entries(pdmode); i++) {
		if (v2_context->mtlb_cpu[i] & MMUv2_PTE_PRESENT) {
			size_t bytes = etnaviv_iommuv2_stlb_size(pdmode, i);

			memcpy(buf, v2_context->stlb_cpu[i], bytes);
			buf += bytes;
		}
	}
}

static void etnaviv_iommuv2_restore_nonsec(struct etnaviv_gpu *gpu,
	struct etnaviv_iommu_context *context)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	u16 prefetch;

	/* If the MMU is already enabled the state is still there. */
	if (gpu_read(gpu, VIVS_MMUv2_CONTROL) & VIVS_MMUv2_CONTROL_ENABLE)
		return;

	if (gpu->mmu_context)
		etnaviv_iommu_context_put(gpu->mmu_context);
	gpu->mmu_context = etnaviv_iommu_context_get(context);

	prefetch = etnaviv_buffer_config_mmuv2(gpu,
				(u32)v2_context->mtlb_dma,
				(u32)context->global->bad_page_dma);
	etnaviv_gpu_start_fe(gpu, (u32)etnaviv_cmdbuf_get_pa(&gpu->buffer),
			     prefetch);
	etnaviv_gpu_wait_idle(gpu, 100);

	gpu_write(gpu, VIVS_MMUv2_CONTROL, VIVS_MMUv2_CONTROL_ENABLE);
}

static void etnaviv_iommuv2_restore_pdmode(struct etnaviv_gpu *gpu,
					  struct etnaviv_iommuv2_context *context)
{
	u32 pd_entry = (context->mtlb_dma >> 8) | VIVS_MMUv2_CONFIGURATION_MODE_MODE1_K;

	gpu_write(gpu, VIVS_MC_L2_CACHE_CONFIG, 0x00ffffff);
	gpu_write(gpu, VIVS_HI_COMPRESSION_FLAGS,
		  gpu_read(gpu, VIVS_HI_COMPRESSION_FLAGS) | VIVS_HI_COMPRESSION_FLAGS_DEC300);
	dma_wmb();
	gpu_write(gpu, VIVS_MMUv2_PD_ENTRY, pd_entry);
	gpu_write(gpu, VIVS_MMUv2_SEC_CONTROL,
		  VIVS_MMUv2_SEC_CONTROL_PD_MODE | VIVS_MMUv2_SEC_CONTROL_ENABLE);
}

static void etnaviv_iommuv2_restore_sec(struct etnaviv_gpu *gpu,
	struct etnaviv_iommu_context *context)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);
	u16 prefetch;

	/* If the MMU is already enabled the state is still there. */
	if (gpu_read(gpu, VIVS_MMUv2_SEC_CONTROL) & VIVS_MMUv2_SEC_CONTROL_ENABLE)
		return;

	if (gpu->mmu_context)
		etnaviv_iommu_context_put(gpu->mmu_context);
	gpu->mmu_context = etnaviv_iommu_context_get(context);

	if (!context->global->v2.is_pdmode) {
		gpu_write(gpu, VIVS_MMUv2_PTA_ADDRESS_LOW,
			  lower_32_bits(context->global->v2.pta_dma));
		gpu_write(gpu, VIVS_MMUv2_PTA_ADDRESS_HIGH,
			  upper_32_bits(context->global->v2.pta_dma));
		gpu_write(gpu, VIVS_MMUv2_PTA_CONTROL, VIVS_MMUv2_PTA_CONTROL_ENABLE);
	}

	gpu_write(gpu, VIVS_MMUv2_NONSEC_SAFE_ADDR_LOW,
		  lower_32_bits(context->global->bad_page_dma));
	gpu_write(gpu, VIVS_MMUv2_SEC_SAFE_ADDR_LOW,
		  lower_32_bits(context->global->bad_page_dma));
	gpu_write(gpu, VIVS_MMUv2_SAFE_ADDRESS_CONFIG,
		  VIVS_MMUv2_SAFE_ADDRESS_CONFIG_NON_SEC_SAFE_ADDR_HIGH(
		  upper_32_bits(context->global->bad_page_dma)) |
		  VIVS_MMUv2_SAFE_ADDRESS_CONFIG_SEC_SAFE_ADDR_HIGH(
		  upper_32_bits(context->global->bad_page_dma)));

	if (context->global->v2.is_pdmode) {
		etnaviv_iommuv2_restore_pdmode(gpu, v2_context);
		return;
	}

	context->global->v2.pta_cpu[v2_context->id] = v2_context->mtlb_dma |
				 	 VIVS_MMUv2_CONFIGURATION_MODE_MODE4_K;

	/* trigger a PTA load through the FE */
	prefetch = etnaviv_buffer_config_pta(gpu, v2_context->id);
	etnaviv_gpu_start_fe(gpu, (u32)etnaviv_cmdbuf_get_pa(&gpu->buffer),
			     prefetch);
	etnaviv_gpu_wait_idle(gpu, 100);

	gpu_write(gpu, VIVS_MMUv2_SEC_CONTROL, VIVS_MMUv2_SEC_CONTROL_ENABLE);
}

u32 etnaviv_iommuv2_get_mtlb_addr(struct etnaviv_iommu_context *context)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);

	return v2_context->mtlb_dma;
}

unsigned short etnaviv_iommuv2_get_pta_id(struct etnaviv_iommu_context *context)
{
	struct etnaviv_iommuv2_context *v2_context = to_v2_context(context);

	return v2_context->id;
}
static void etnaviv_iommuv2_restore(struct etnaviv_gpu *gpu,
				    struct etnaviv_iommu_context *context)
{
	switch (gpu->sec_mode) {
	case ETNA_SEC_NONE:
		etnaviv_iommuv2_restore_nonsec(gpu, context);
		break;
	case ETNA_SEC_KERNEL:
		etnaviv_iommuv2_restore_sec(gpu, context);
		break;
	default:
		WARN(1, "unhandled GPU security mode\n");
		break;
	}
}

const struct etnaviv_iommu_ops etnaviv_iommuv2_ops = {
	.free = etnaviv_iommuv2_free,
	.map = etnaviv_iommuv2_map,
	.unmap = etnaviv_iommuv2_unmap,
	.dump_size = etnaviv_iommuv2_dump_size,
	.dump = etnaviv_iommuv2_dump,
	.restore = etnaviv_iommuv2_restore,
};

struct etnaviv_iommu_context *
etnaviv_iommuv2_context_alloc(struct etnaviv_iommu_global *global)
{
	struct etnaviv_iommuv2_context *v2_context;
	struct etnaviv_iommu_context *context;
	u64 start = global->v2.is_pdmode ? SZ_16M : SZ_4K;

	v2_context = vzalloc(sizeof(*v2_context));
	if (!v2_context)
		return NULL;

	mutex_lock(&global->lock);
	v2_context->id = find_first_zero_bit(global->v2.pta_alloc,
					     ETNAVIV_PTA_ENTRIES);
	if (v2_context->id < ETNAVIV_PTA_ENTRIES) {
		set_bit(v2_context->id, global->v2.pta_alloc);
	} else {
		mutex_unlock(&global->lock);
		goto out_free;
	}
	mutex_unlock(&global->lock);

	v2_context->mtlb_cpu = dma_alloc_wc(global->dev, SZ_4K,
					    &v2_context->mtlb_dma, GFP_KERNEL);
	if (!v2_context->mtlb_cpu)
		goto out_free_id;

	context = &v2_context->base;
	context->global = global;
	if (global->v2.is_pdmode) {
		if (!IS_ALIGNED(v2_context->mtlb_dma, SZ_4K) ||
		    upper_32_bits(v2_context->mtlb_dma) > 0xff)
			goto out_free_mtlb;

		memset32(v2_context->mtlb_cpu, 0, SZ_4K / sizeof(u32));
		if (etnaviv_iommuv2_ensure_stlb(v2_context, 0))
			goto out_free_mtlb;
	} else {
		memset32(v2_context->mtlb_cpu, MMUv2_PTE_EXCEPTION,
			 MMUv2_MAX_STLB_ENTRIES);
	}

	global->v2.pta_cpu[v2_context->id] = v2_context->mtlb_dma;
	kref_init(&context->refcount);
	mutex_init(&context->lock);
	INIT_LIST_HEAD(&context->mappings);
	drm_mm_init(&context->mm, start, (u64)SZ_1G * 4 - start);

	return context;

out_free_mtlb:
	dma_free_wc(global->dev, SZ_4K, v2_context->mtlb_cpu, v2_context->mtlb_dma);
out_free_id:
	clear_bit(v2_context->id, global->v2.pta_alloc);
out_free:
	vfree(v2_context);
	return NULL;
}
