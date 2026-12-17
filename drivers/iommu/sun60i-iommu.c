// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/sunxi/sun60i-iommu.h>

#include "dma-iommu.h"
#include "sun60i-iommu-bank.h"
#include "sun60i-iommu-pgtable.h"

struct sun60i_iommu {
	struct device *dev;
	struct iommu_device iommu;
	struct sun60i_iommu_bank bank;
	struct mutex lock; /* Serializes client and hardware lifetime. */
	unsigned long ports;
	struct device *client;
	struct sun60i_domain *active;
	struct sun60i_iommu_pgtable *retained_table;
	bool failed;
	bool suspending;
};

struct sun60i_domain {
	struct iommu_domain domain;
	struct mutex lock; /* Protects first attachment across the two banks. */
	struct sun60i_iommu *iommu;
	struct sun60i_iommu_pgtable *table;
};

static const struct iommu_ops sun60i_iommu_ops;
static DEFINE_MUTEX(sun60i_providers_lock);

static struct sun60i_domain *to_sun60i_domain(struct iommu_domain *domain)
{
	return container_of(domain, struct sun60i_domain, domain);
}

static struct sun60i_iommu *sun60i_iommu_from_client(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct sun60i_domain *dom;

	if (!domain || domain->type != IOMMU_DOMAIN_DMA ||
	    domain->ops != sun60i_iommu_ops.default_domain_ops)
		return NULL;

	dom = to_sun60i_domain(domain);
	return dev_iommu_priv_get(dev) == dom->iommu ? dom->iommu : NULL;
}

bool sun60i_iommu_dma_ready(struct device *dev)
{
	struct sun60i_iommu *iommu = sun60i_iommu_from_client(dev);

	/* A DMA domain may exist even when dma-iommu initialization failed. */
	return iommu && iommu_dma_ops_active(dev) && sun60i_iommu_bank_ready(&iommu->bank);
}
EXPORT_SYMBOL_GPL(sun60i_iommu_dma_ready);

bool sun60i_iommu_dma_trigger(struct device *dev, void (*trigger)(void *), void *data)
{
	struct sun60i_iommu *iommu = sun60i_iommu_from_client(dev);
	struct sun60i_iommu_bank *bank;
	unsigned long flags;
	bool ready;

	if (!iommu || !iommu_dma_ops_active(dev))
		return false;

	bank = &iommu->bank;
	spin_lock_irqsave(&bank->lock, flags);
	ready = bank->ready;
	if (ready)
		trigger(data);
	spin_unlock_irqrestore(&bank->lock, flags);
	return ready;
}
EXPORT_SYMBOL_GPL(sun60i_iommu_dma_trigger);

void sun60i_iommu_dma_quarantine(struct device *dev)
{
	struct sun60i_iommu *iommu = sun60i_iommu_from_client(dev);

	if (iommu)
		sun60i_iommu_bank_quarantine(&iommu->bank);
}
EXPORT_SYMBOL_GPL(sun60i_iommu_dma_quarantine);

static struct iommu_domain *sun60i_domain_alloc(unsigned int type)
{
	struct sun60i_domain *dom;

	if (type != IOMMU_DOMAIN_DMA)
		return NULL;
	dom = kzalloc(sizeof(*dom), GFP_KERNEL);
	if (!dom)
		return NULL;
	mutex_init(&dom->lock);
	dom->domain.geometry.aperture_end = DMA_BIT_MASK(SUN60I_IOMMU_IOVA_BITS);
	dom->domain.geometry.force_aperture = true;
	return &dom->domain;
}

/* A published TTB pins the entire table if teardown cannot be proved. */
static void sun60i_retain_table(struct sun60i_iommu *iommu,
				struct sun60i_iommu_pgtable *table)
{
	lockdep_assert_held(&iommu->lock);
	iommu->failed = true;
	iommu->retained_table = table;
	dev_err(iommu->dev, "translation bank quarantined; keeping its DMA page tables\n");
}

static int sun60i_stop_translation(struct sun60i_iommu *iommu)
{
	unsigned int master;
	int ret;

	for_each_set_bit(master, &iommu->ports, iommu->bank.masters) {
		ret = sun60i_iommu_bank_detach_master(&iommu->bank, master);
		if (ret)
			return ret;
	}
	return sun60i_iommu_bank_disable(&iommu->bank);
}

static int sun60i_attach(struct iommu_domain *domain, struct device *dev)
{
	struct sun60i_iommu *iommu = dev_iommu_priv_get(dev);
	struct sun60i_domain *dom = to_sun60i_domain(domain);
	struct sun60i_iommu_pgtable *table;
	struct reset_control *reset;
	unsigned int master;
	int ret;

	if (!iommu)
		return -ENODEV;
	mutex_lock(&dom->lock);
	mutex_lock(&iommu->lock);
	if (iommu->failed || iommu->suspending) {
		ret = -EBUSY;
		goto unlock;
	}
	if (iommu->client != dev || (dom->iommu && dom->iommu != iommu) ||
	    (iommu->active && iommu->active != dom)) {
		ret = -EINVAL;
		goto unlock;
	}
	if (iommu->active == dom) {
		ret = sun60i_iommu_bank_ready(&iommu->bank) ? 0 : -EIO;
		goto unlock;
	}

	/*
	 * The core can attach the DMA domain before the codec driver probes.
	 * Require the codec to be held in reset and keep the reset exclusive
	 * while publishing or rolling back the table. Leave firmware's reset
	 * state untouched.
	 */
	reset = reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(reset)) {
		ret = PTR_ERR(reset);
		goto unlock;
	}
	ret = reset_control_status(reset);
	if (ret <= 0) {
		if (!ret)
			ret = -EBUSY;
		goto put_reset;
	}

	table = dom->table;
	if (!table) {
		table = sun60i_iommu_pgtable_alloc(iommu->dev);
		if (IS_ERR(table)) {
			ret = PTR_ERR(table);
			goto put_reset;
		}
	}
	ret = sun60i_iommu_bank_enable(&iommu->bank, sun60i_iommu_pgtable_ttb(table));
	if (ret)
		goto rollback;
	for_each_set_bit(master, &iommu->ports, iommu->bank.masters) {
		ret = sun60i_iommu_bank_attach_master(&iommu->bank, master);
		if (ret)
			goto rollback;
	}
	if (!sun60i_iommu_bank_ready(&iommu->bank)) {
		ret = -EIO;
		goto rollback;
	}
	dom->table = table;
	dom->iommu = iommu;
	iommu->active = dom;
	goto put_reset;

rollback:
	/* No DMA handle was issued for this attachment. */
	if (sun60i_stop_translation(iommu)) {
		sun60i_retain_table(iommu, table);
		dom->table = NULL;
	} else if (!dom->table) {
		sun60i_iommu_pgtable_free(table);
	}
put_reset:
	reset_control_put(reset);
unlock:
	mutex_unlock(&iommu->lock);
	mutex_unlock(&dom->lock);
	return ret;
}

static void sun60i_detach_locked(struct sun60i_iommu *iommu, struct sun60i_domain *dom)
{
	lockdep_assert_held(&iommu->lock);
	if (iommu->active != dom)
		return;

	/*
	 * On a fault, leave the master translating. In particular do not expose
	 * untranslated physical DMA by switching a possibly live master to bypass.
	 * On normal removal DMA must already be stopped by the video driver.
	 */
	if (!sun60i_iommu_bank_ready(&iommu->bank) || sun60i_stop_translation(iommu)) {
		sun60i_retain_table(iommu, dom->table);
		dom->table = NULL;
	}
	iommu->active = NULL;
}

static void sun60i_detach(struct iommu_domain *domain, struct device *dev)
{
	struct sun60i_iommu *iommu = dev_iommu_priv_get(dev);

	mutex_lock(&iommu->lock);
	sun60i_detach_locked(iommu, to_sun60i_domain(domain));
	mutex_unlock(&iommu->lock);
}

static void sun60i_domain_free(struct iommu_domain *domain)
{
	struct sun60i_domain *dom = to_sun60i_domain(domain);
	struct sun60i_iommu *iommu = dom->iommu;

	if (iommu) {
		mutex_lock(&iommu->lock);
		if (WARN_ON(iommu->active == dom)) {
			sun60i_retain_table(iommu, dom->table);
			dom->table = NULL;
			iommu->active = NULL;
		}
		mutex_unlock(&iommu->lock);
	}
	if (dom->table)
		sun60i_iommu_pgtable_free(dom->table);
	kfree(dom);
}

static int sun60i_map_pages(struct iommu_domain *domain, unsigned long iova,
			    phys_addr_t paddr, size_t pgsize, size_t pgcount,
			    int prot, gfp_t gfp, size_t *mapped)
{
	struct sun60i_domain *dom = to_sun60i_domain(domain);
	size_t size, done = 0;
	int ret, sync;

	if (pgsize != SUN60I_IOMMU_PAGE_SIZE || check_mul_overflow(pgsize, pgcount, &size))
		return -EINVAL;
	if (!dom->table || !sun60i_iommu_bank_ready(&dom->iommu->bank))
		return -EIO;
	ret = sun60i_iommu_pgtable_map(dom->table, iova, paddr, size, prot, gfp, &done);
	if (ret && done)
		sun60i_iommu_pgtable_unmap(dom->table, iova, done);
	if (!done)
		return ret;

	/*
	 * The core's post-map synchronization hook cannot return an error.
	 * Publish bytes mapped only after both global and master caches agree.
	 * A failed strict unmap flush closes this same admission path before
	 * the DMA API can recycle the IOVA.
	 */
	sync = sun60i_iommu_bank_flush(&dom->iommu->bank);
	if (ret)
		return ret;
	if (sync) {
		sun60i_iommu_pgtable_unmap(dom->table, iova, done);
		dev_err_ratelimited(dom->iommu->dev, "map invalidation failed: %d\n", sync);
		return sync;
	}
	*mapped = done;
	return 0;
}

static size_t sun60i_unmap_pages(struct iommu_domain *domain, unsigned long iova,
				 size_t pgsize, size_t pgcount,
				 struct iommu_iotlb_gather *gather)
{
	struct sun60i_domain *dom = to_sun60i_domain(domain);
	size_t size, done;

	if (!dom->table || pgsize != SUN60I_IOMMU_PAGE_SIZE ||
	    check_mul_overflow(pgsize, pgcount, &size))
		return 0;
	done = sun60i_iommu_pgtable_unmap(dom->table, iova, size);
	if (done)
		iommu_iotlb_gather_add_range(gather, iova, done);
	return done;
}

static void sun60i_flush(struct iommu_domain *domain)
{
	struct sun60i_domain *dom = to_sun60i_domain(domain);
	int ret;

	if (!dom->table)
		return;
	ret = sun60i_iommu_bank_flush(&dom->iommu->bank);
	if (ret)
		dev_err_ratelimited(dom->iommu->dev, "unmap invalidation failed: %d\n", ret);
}

static void sun60i_sync(struct iommu_domain *domain, struct iommu_iotlb_gather *gather)
{
	sun60i_flush(domain);
}

static phys_addr_t sun60i_iova_to_phys(struct iommu_domain *domain, dma_addr_t iova)
{
	struct sun60i_domain *dom = to_sun60i_domain(domain);

	return dom->table ? sun60i_iommu_pgtable_iova_to_phys(dom->table, iova) : 0;
}

static struct sun60i_iommu *sun60i_find_provider(struct device_node *node)
{
	struct platform_device *pdev = of_find_device_by_node(node);
	struct sun60i_iommu *iommu;

	if (!pdev)
		return NULL;
	mutex_lock(&sun60i_providers_lock);
	iommu = platform_get_drvdata(pdev);
	mutex_unlock(&sun60i_providers_lock);
	put_device(&pdev->dev);
	return iommu;
}

static int sun60i_of_xlate(struct device *dev, struct of_phandle_args *args)
{
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	int ret;

	if (args->args_count != 1 || args->args[0] >= SUN60I_IOMMU_BANK_MAX_MASTERS ||
	    fwspec->iommu_fwnode != of_fwnode_handle(args->np)) {
		ret = -EINVAL;
	} else if (!sun60i_find_provider(args->np)) {
		ret = -EPROBE_DEFER;
	} else {
		ret = iommu_fwspec_add_ids(dev, args->args, 1);
	}
	if (ret)
		iommu_fwspec_free(dev);
	return ret;
}

static struct iommu_device *sun60i_probe_device(struct device *dev)
{
	const struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct sun60i_iommu *iommu;
	unsigned long ports = 0;
	const char *compatible;
	unsigned int i;
	int ret = -ENODEV;

	if (!fwspec || fwspec->ops != &sun60i_iommu_ops || !dev->of_node)
		return ERR_PTR(-ENODEV);
	iommu = sun60i_find_provider(to_of_node(fwspec->iommu_fwnode));
	if (!iommu)
		return ERR_PTR(-ENODEV);
	compatible = iommu->ports == BIT(3) ? "allwinner,sun60i-a733-video-engine-enc" :
					      "allwinner,sun60i-a733-video-engine";
	if (!of_device_is_compatible(dev->of_node, compatible))
		return ERR_PTR(-ENODEV);
	for (i = 0; i < fwspec->num_ids; i++) {
		unsigned int master = fwspec->ids[i];

		if (master >= iommu->bank.masters || !iommu->bank.ports[master] ||
		    (ports & BIT(master)))
			return ERR_PTR(-EINVAL);
		ports |= BIT(master);
	}
	if (ports != iommu->ports)
		return ERR_PTR(-EINVAL);

	mutex_lock(&iommu->lock);
	if (iommu->client || iommu->failed) {
		ret = -EBUSY;
	} else {
		iommu->client = dev;
		dev_iommu_priv_set(dev, iommu);
		ret = 0;
	}
	mutex_unlock(&iommu->lock);
	return ret ? ERR_PTR(ret) : &iommu->iommu;
}

static void sun60i_release_device(struct device *dev)
{
	struct sun60i_iommu *iommu = dev_iommu_priv_get(dev);

	mutex_lock(&iommu->lock);
	if (iommu->active)
		sun60i_detach_locked(iommu, iommu->active);
	iommu->client = NULL;
	dev_iommu_priv_set(dev, NULL);
	mutex_unlock(&iommu->lock);
}

static int sun60i_default_domain(struct device *dev)
{
	return IOMMU_DOMAIN_DMA;
}

static const struct iommu_ops sun60i_iommu_ops = {
	.domain_alloc = sun60i_domain_alloc,
	.probe_device = sun60i_probe_device,
	.release_device = sun60i_release_device,
	.device_group = generic_device_group,
	.of_xlate = sun60i_of_xlate,
	.def_domain_type = sun60i_default_domain,
	.pgsize_bitmap = SUN60I_IOMMU_PAGE_SIZE,
	.default_domain_ops = &(const struct iommu_domain_ops) {
		.attach_dev = sun60i_attach,
		.detach_dev = sun60i_detach,
		.map_pages = sun60i_map_pages,
		.unmap_pages = sun60i_unmap_pages,
		.flush_iotlb_all = sun60i_flush,
		.iotlb_sync = sun60i_sync,
		.iova_to_phys = sun60i_iova_to_phys,
		.free = sun60i_domain_free,
	},
};

static irqreturn_t sun60i_fault_thread(int irq, void *data)
{
	struct sun60i_iommu *iommu = data;
	u32 status = sun60i_iommu_bank_fault(&iommu->bank);

	if (!status)
		return IRQ_NONE;

	/* An unacknowledged permission fault must not retrigger a level IRQ. */
	disable_irq_nosync(irq);
	mutex_lock(&iommu->lock);
	iommu->failed = true;
	mutex_unlock(&iommu->lock);
	dev_err(iommu->dev, "fault status %#x; DMA mapping disabled\n", status);
	return IRQ_HANDLED;
}

static int sun60i_suspend(struct device *dev)
{
	struct sun60i_iommu *iommu = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&iommu->lock);
	if (iommu->active || iommu->retained_table)
		ret = -EBUSY;
	else
		iommu->suspending = true;
	mutex_unlock(&iommu->lock);
	return ret;
}

static int sun60i_resume(struct device *dev)
{
	struct sun60i_iommu *iommu = dev_get_drvdata(dev);

	mutex_lock(&iommu->lock);
	iommu->suspending = false;
	mutex_unlock(&iommu->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sun60i_pm_ops, sun60i_suspend, sun60i_resume);

static int sun60i_iommu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun60i_iommu *iommu;
	struct resource *res;
	unsigned int masters;
	void __iomem *base;
	int irq, ret;

	iommu = devm_kzalloc(dev, sizeof(*iommu), GFP_KERNEL);
	if (!iommu)
		return -ENOMEM;
	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);
	switch (res->start) {
	case 0x03900000:
		masters = 4;
		iommu->ports = BIT(3);
		break;
	case 0x03910000:
		masters = 6;
		iommu->ports = BIT(0) | BIT(1);
		break;
	default:
		return -EINVAL;
	}
	if (resource_size(res) < SZ_64K)
		return -EINVAL;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(SUN60I_IOMMU_IOVA_BITS));
	if (ret)
		return ret;
	ret = sun60i_iommu_bank_init(&iommu->bank, dev, base, masters);
	if (ret)
		return dev_err_probe(dev, ret, "initializing translation bank\n");

	iommu->dev = dev;
	mutex_init(&iommu->lock);
	ret = devm_request_threaded_irq(dev, irq, NULL, sun60i_fault_thread,
					IRQF_ONESHOT, dev_name(dev), iommu);
	if (ret)
		goto cleanup;
	ret = iommu_device_sysfs_add(&iommu->iommu, dev, NULL, dev_name(dev));
	if (ret)
		goto free_irq;
	ret = iommu_device_register(&iommu->iommu, &sun60i_iommu_ops, dev);
	if (ret)
		goto remove_sysfs;
	mutex_lock(&sun60i_providers_lock);
	platform_set_drvdata(pdev, iommu);
	mutex_unlock(&sun60i_providers_lock);
	return 0;

remove_sysfs:
	iommu_device_sysfs_remove(&iommu->iommu);
free_irq:
	devm_free_irq(dev, irq, iommu);
cleanup:
	sun60i_iommu_bank_cleanup(&iommu->bank);
	return ret;
}

static const struct of_device_id sun60i_iommu_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-iommu" },
	{ }
};

static struct platform_driver sun60i_iommu_driver = {
	.probe = sun60i_iommu_probe,
	.driver = {
		.name = "sun60i-a733-iommu",
		.of_match_table = sun60i_iommu_of_match,
		.pm = pm_sleep_ptr(&sun60i_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(sun60i_iommu_driver);

MODULE_DESCRIPTION("Allwinner A733 video engine IOMMU");
MODULE_LICENSE("GPL");
