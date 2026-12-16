/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SUN60I_IOMMU_BANK_H
#define __SUN60I_IOMMU_BANK_H

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/spinlock.h>

#define SUN60I_IOMMU_BANK_MAX_MASTERS	6

struct device;

struct sun60i_iommu_bank {
	void __iomem *base;
	spinlock_t lock;
	struct clk_bulk_data clocks[4];
	struct clk *ports[SUN60I_IOMMU_BANK_MAX_MASTERS];
	unsigned int masters;
	unsigned long ports_on;
	unsigned long translating;
	bool table_live;
	bool ready;
	bool faulted;
};

/* Platform bus users must hold any clocks they need while running in bypass. */
int sun60i_iommu_bank_init(struct sun60i_iommu_bank *bank, struct device *dev,
			  void __iomem *base, unsigned int masters);
/* No client or IRQ handler can access the bank once cleanup begins. */
int sun60i_iommu_bank_cleanup(struct sun60i_iommu_bank *bank);

/* The provider must own the bank and know that all unmanaged masters are in bypass. */
/* A failed enable may still leave TTB programmed. Keep the table until disable succeeds. */
int sun60i_iommu_bank_enable(struct sun60i_iommu_bank *bank, u32 ttb);
int sun60i_iommu_bank_disable(struct sun60i_iommu_bank *bank);
/* A timeout closes admission until teardown; the caller must retain DMA ownership. */
int sun60i_iommu_bank_flush(struct sun60i_iommu_bank *bank);
bool sun60i_iommu_bank_ready(struct sun60i_iommu_bank *bank);
void sun60i_iommu_bank_quarantine(struct sun60i_iommu_bank *bank);
u32 sun60i_iommu_bank_fault(struct sun60i_iommu_bank *bank);

/* The caller must stop DMA before changing a master's address space. */
int sun60i_iommu_bank_attach_master(struct sun60i_iommu_bank *bank, unsigned int master);
/* Detachment closes admission for the entire bank before touching any port. */
int sun60i_iommu_bank_detach_master(struct sun60i_iommu_bank *bank, unsigned int master);

#endif
