// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/iopoll.h>
#include <linux/reset.h>

#include "sun60i-iommu-bank.h"

#define SUN60I_BANK_VERSION		0x000
#define SUN60I_BANK_VERSION_A733	0x16
#define SUN60I_BANK_ENABLE		0x014
#define SUN60I_BANK_TTB			0x020
#define SUN60I_BANK_TTB_MASK		GENMASK(19, 0)
#define SUN60I_BANK_PREFETCH		0x02c
#define SUN60I_BANK_TLB_FLUSH		0x030
#define SUN60I_BANK_FLUSH_GLOBAL	(BIT(1) | BIT(0))
#define SUN60I_BANK_TLB_MODE		0x040
#define SUN60I_BANK_PTW_MODE		0x060
#define SUN60I_BANK_INT_ENABLE		0x080
#define SUN60I_BANK_INT_CLEAR		0x084
#define SUN60I_BANK_INT_STATUS		0x088
#define SUN60I_BANK_INT_PAGE_FAULTS	(BIT(1) | BIT(0))
#define SUN60I_BANK_INT_PAGE_STATUS	GENMASK(17, 16)
#define SUN60I_BANK_INT_MASTER_STATUS	GENMASK(14, 0)

#define SUN60I_MASTER_BASE(n)		(0x400 + 0x200 * (n))
#define SUN60I_MASTER_BYPASS		0x004
#define SUN60I_MASTER_TLB_FLUSH		0x018
#define SUN60I_MASTER_INT_ENABLE	0x030
#define SUN60I_FLUSH_TIMEOUT_US		1000

static int sun60i_iommu_flush_command(void __iomem *reg, u32 mask)
{
	u32 value;
	int ret;

	/* Finish a previous command before sending another one to the register. */
	ret = readl_poll_timeout_atomic(reg, value, !(value & mask), 10, SUN60I_FLUSH_TIMEOUT_US);
	if (ret)
		return ret;
	writel(mask, reg);
	return readl_poll_timeout_atomic(reg, value, !(value & mask), 10, SUN60I_FLUSH_TIMEOUT_US);
}

static int sun60i_iommu_bank_flush_locked(struct sun60i_iommu_bank *bank)
{
	unsigned int master;
	int ret;

	lockdep_assert_held(&bank->lock);
	/* Publish page-table writes before invalidating cached translations. */
	dma_wmb();
	ret = sun60i_iommu_flush_command(bank->base + SUN60I_BANK_TLB_FLUSH, SUN60I_BANK_FLUSH_GLOBAL);
	if (ret)
		return ret;
	for_each_set_bit(master, &bank->translating, bank->masters) {
		ret = sun60i_iommu_flush_command(bank->base + SUN60I_MASTER_BASE(master) +
						 SUN60I_MASTER_TLB_FLUSH, BIT(0));
		if (ret)
			return ret;
	}
	return 0;
}

int sun60i_iommu_bank_flush(struct sun60i_iommu_bank *bank)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&bank->lock, flags);
	ret = bank->ready ? sun60i_iommu_bank_flush_locked(bank) : -EIO;
	if (ret)
		bank->ready = false;
	spin_unlock_irqrestore(&bank->lock, flags);
	return ret;
}

bool sun60i_iommu_bank_ready(struct sun60i_iommu_bank *bank)
{
	unsigned long flags;
	bool ready;

	spin_lock_irqsave(&bank->lock, flags);
	ready = bank->ready;
	spin_unlock_irqrestore(&bank->lock, flags);
	return ready;
}

static void sun60i_iommu_quarantine_locked(struct sun60i_iommu_bank *bank)
{
	unsigned int master;

	lockdep_assert_held(&bank->lock);
	bank->ready = false;
	bank->faulted = true;
	writel(0, bank->base + SUN60I_BANK_INT_ENABLE);
	for_each_set_bit(master, &bank->translating, bank->masters)
		writel(0, bank->base + SUN60I_MASTER_BASE(master) + SUN60I_MASTER_INT_ENABLE);
}

void sun60i_iommu_bank_quarantine(struct sun60i_iommu_bank *bank)
{
	unsigned long flags;

	spin_lock_irqsave(&bank->lock, flags);
	if (bank->table_live) {
		sun60i_iommu_quarantine_locked(bank);
		readl(bank->base + SUN60I_BANK_INT_ENABLE);
	}
	spin_unlock_irqrestore(&bank->lock, flags);
}

u32 sun60i_iommu_bank_fault(struct sun60i_iommu_bank *bank)
{
	unsigned long flags;
	u32 status = 0;

	spin_lock_irqsave(&bank->lock, flags);
	if (!bank->table_live)
		goto unlock;
	status = readl(bank->base + SUN60I_BANK_INT_STATUS);
	status &= SUN60I_BANK_INT_PAGE_STATUS | SUN60I_BANK_INT_MASTER_STATUS;
	if (!status)
		goto unlock;

	sun60i_iommu_quarantine_locked(bank);
	writel((status & SUN60I_BANK_INT_PAGE_STATUS) >> 16,
	       bank->base + SUN60I_BANK_INT_CLEAR);
	readl(bank->base + SUN60I_BANK_INT_ENABLE);
unlock:
	spin_unlock_irqrestore(&bank->lock, flags);
	return status;
}

static int sun60i_iommu_bank_check_bypass(struct sun60i_iommu_bank *bank)
{
	unsigned int master;

	for (master = 0; master < bank->masters; master++) {
		struct clk *clk = bank->ports[master];
		u32 bypass;
		int ret;

		/* Global translation changes the behavior of every port. */
		if (!clk)
			return -ENODEV;
		ret = clk_enable(clk);
		if (ret)
			return ret;
		bypass = readl(bank->base + SUN60I_MASTER_BASE(master) + SUN60I_MASTER_BYPASS);
		clk_disable(clk);
		if (!(bypass & BIT(0)))
			return -EBUSY;
	}
	return 0;
}

int sun60i_iommu_bank_enable(struct sun60i_iommu_bank *bank, u32 ttb)
{
	void __iomem *base = bank->base;
	unsigned long flags;
	int ret;

	if (!ttb || (ttb & ~SUN60I_BANK_TTB_MASK))
		return -EINVAL;
	spin_lock_irqsave(&bank->lock, flags);
	if (bank->faulted || bank->table_live || bank->ports_on ||
	    (readl(base + SUN60I_BANK_ENABLE) & BIT(0)) || readl(base + SUN60I_BANK_TTB)) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = sun60i_iommu_bank_check_bypass(bank);
	if (ret)
		goto unlock;
	bank->table_live = true;
	writel(ttb, base + SUN60I_BANK_TTB);
	if (readl(base + SUN60I_BANK_TTB) != ttb) {
		ret = -EIO;
		goto unlock;
	}
	writel(0, base + SUN60I_BANK_PREFETCH);
	writel(1, base + SUN60I_BANK_TLB_MODE);
	writel(1, base + SUN60I_BANK_PTW_MODE);
	ret = sun60i_iommu_bank_flush_locked(bank);
	if (ret)
		goto unlock;
	writel(BIT(0), base + SUN60I_BANK_ENABLE);
	if (!(readl(base + SUN60I_BANK_ENABLE) & BIT(0))) {
		ret = -EIO;
		goto unlock;
	}
	writel(SUN60I_BANK_INT_PAGE_FAULTS, base + SUN60I_BANK_INT_ENABLE);
	bank->ready = true;
unlock:
	spin_unlock_irqrestore(&bank->lock, flags);
	return ret;
}

int sun60i_iommu_bank_disable(struct sun60i_iommu_bank *bank)
{
	void __iomem *base = bank->base;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&bank->lock, flags);
	if (bank->faulted) {
		ret = -EIO;
		goto unlock;
	}
	if (bank->ports_on) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = 0;
	if (!bank->table_live)
		goto unlock;
	bank->ready = false;
	writel(0, base + SUN60I_BANK_INT_ENABLE);
	writel(0, base + SUN60I_BANK_ENABLE);
	if (readl(base + SUN60I_BANK_ENABLE) & BIT(0)) {
		ret = -EIO;
		goto unlock;
	}
	ret = sun60i_iommu_bank_flush_locked(bank);
	if (ret)
		goto unlock;
	writel(0, base + SUN60I_BANK_TTB);
	if (readl(base + SUN60I_BANK_TTB)) {
		ret = -EIO;
		goto unlock;
	}
	bank->table_live = false;
unlock:
	spin_unlock_irqrestore(&bank->lock, flags);
	return ret;
}

int sun60i_iommu_bank_attach_master(struct sun60i_iommu_bank *bank, unsigned int master)
{
	unsigned long flags;
	void __iomem *port;
	int ret = 0;

	if (master >= bank->masters || !bank->ports[master])
		return -ENODEV;
	spin_lock_irqsave(&bank->lock, flags);
	if (!bank->ready) {
		ret = -EIO;
		goto unlock;
	}
	if (bank->translating & BIT(master))
		goto unlock;
	if (!(bank->ports_on & BIT(master))) {
		ret = clk_enable(bank->ports[master]);
		if (ret)
			goto unlock;
		bank->ports_on |= BIT(master);
	}
	port = bank->base + SUN60I_MASTER_BASE(master);
	if (!(readl(port + SUN60I_MASTER_BYPASS) & BIT(0))) {
		/* Do not claim or reconfigure a port already translating. */
		clk_disable(bank->ports[master]);
		bank->ports_on &= ~BIT(master);
		ret = -EBUSY;
		goto unlock;
	}
	ret = sun60i_iommu_flush_command(port + SUN60I_MASTER_TLB_FLUSH, BIT(0));
	if (ret)
		goto unlock;
	writel(0, port + SUN60I_MASTER_BYPASS);
	if (readl(port + SUN60I_MASTER_BYPASS) & BIT(0)) {
		ret = -EIO;
		goto unlock;
	}
	writel(BIT(0), port + SUN60I_MASTER_INT_ENABLE);
	bank->translating |= BIT(master);
unlock:
	spin_unlock_irqrestore(&bank->lock, flags);
	return ret;
}

int sun60i_iommu_bank_detach_master(struct sun60i_iommu_bank *bank, unsigned int master)
{
	unsigned long flags;
	void __iomem *port;
	int ret = 0;

	if (master >= bank->masters)
		return -ENODEV;
	spin_lock_irqsave(&bank->lock, flags);
	/* Teardown starts here. A BYPASS or flush failure must leave admission closed. */
	bank->ready = false;
	if (bank->faulted) {
		ret = -EIO;
		goto unlock;
	}
	if (!(bank->ports_on & BIT(master)))
		goto unlock;
	port = bank->base + SUN60I_MASTER_BASE(master);
	writel(BIT(0), port + SUN60I_MASTER_BYPASS);
	if (!(readl(port + SUN60I_MASTER_BYPASS) & BIT(0))) {
		ret = -EIO;
		goto unlock;
	}
	bank->translating &= ~BIT(master);
	writel(0, port + SUN60I_MASTER_INT_ENABLE);
	ret = sun60i_iommu_flush_command(port + SUN60I_MASTER_TLB_FLUSH, BIT(0));
	if (ret)
		goto unlock;
	clk_disable(bank->ports[master]);
	bank->ports_on &= ~BIT(master);
unlock:
	spin_unlock_irqrestore(&bank->lock, flags);
	return ret;
}

int sun60i_iommu_bank_init(struct sun60i_iommu_bank *bank, struct device *dev,
			  void __iomem *base, unsigned int masters)
{
	struct reset_control *reset;
	unsigned int master;
	int ret;

	if (masters != 4 && masters != SUN60I_IOMMU_BANK_MAX_MASTERS)
		return -EINVAL;
	*bank = (struct sun60i_iommu_bank){
		.base = base, .masters = masters,
		.clocks = { { .id = "mbus" }, { .id = "apb" }, { .id = "ahb" }, { .id = "matrix" } },
	};
	spin_lock_init(&bank->lock);
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(bank->clocks), bank->clocks);
	if (ret)
		return ret;
	reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(reset))
		return PTR_ERR(reset);
	for (master = 0; master < masters; master++) {
		char name[] = "master0";

		name[6] += master;
		bank->ports[master] = devm_clk_get_optional(dev, name);
		if (IS_ERR(bank->ports[master])) {
			ret = PTR_ERR(bank->ports[master]);
			goto unprepare_ports;
		}
		ret = clk_prepare(bank->ports[master]);
		if (ret)
			goto unprepare_ports;
	}
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(bank->clocks), bank->clocks);
	if (ret)
		goto unprepare_ports;
	ret = reset_control_deassert(reset);
	if (ret)
		goto disable_clocks;
	ret = reset_control_status(reset);
	if (ret) {
		ret = ret < 0 ? ret : -EIO;
		goto disable_clocks;
	}
	if (readl(base + SUN60I_BANK_VERSION) != SUN60I_BANK_VERSION_A733) {
		ret = -ENODEV;
		goto disable_clocks;
	}
	if ((readl(base + SUN60I_BANK_ENABLE) & BIT(0)) || readl(base + SUN60I_BANK_TTB)) {
		/* This bank was already configured by another owner. */
		ret = -EBUSY;
		goto disable_clocks;
	}
	if (readl(base + SUN60I_BANK_INT_ENABLE)) {
		writel(0, base + SUN60I_BANK_INT_ENABLE);
		readl(base + SUN60I_BANK_INT_ENABLE);
	}
	return 0;

disable_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(bank->clocks), bank->clocks);
unprepare_ports:
	while (master)
		clk_unprepare(bank->ports[--master]);
	return ret;
}

int sun60i_iommu_bank_cleanup(struct sun60i_iommu_bank *bank)
{
	unsigned int master = bank->masters;

	if (bank->table_live || bank->ports_on)
		return -EBUSY;
	clk_bulk_disable_unprepare(ARRAY_SIZE(bank->clocks), bank->clocks);
	while (master)
		clk_unprepare(bank->ports[--master]);
	return 0;
}
