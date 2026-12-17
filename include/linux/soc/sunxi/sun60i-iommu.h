/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_SUNXI_SUN60I_IOMMU_H
#define _LINUX_SOC_SUNXI_SUN60I_IOMMU_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct device;

#if IS_ENABLED(CONFIG_SUN60I_IOMMU)
bool sun60i_iommu_dma_ready(struct device *dev);
/* Publish a bounded, non-sleeping MMIO operation while the bank admits DMA. */
bool sun60i_iommu_dma_trigger(struct device *dev, void (*trigger)(void *), void *data);
/* Keep the current translation context when the client cannot prove DMA stopped. */
void sun60i_iommu_dma_quarantine(struct device *dev);
#else
static inline bool sun60i_iommu_dma_ready(struct device *dev)
{
	return false;
}
static inline bool sun60i_iommu_dma_trigger(struct device *dev,
					   void (*trigger)(void *), void *data)
{
	return false;
}
static inline void sun60i_iommu_dma_quarantine(struct device *dev) {}
#endif

#endif
