// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe host controller driver for the Allwinner A733
 *
 * Copyright (C) 2026 Jernej Skrabec <jernej.skrabec@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>

#include "../../pci.h"
#include "pcie-designware.h"

/* Application registers */
#define PCIE_LTSSM_CTRL			0xc00
#define   DEVICE_TYPE			GENMASK(7, 4)
#define   DEVICE_TYPE_RC		4
#define   LTSSM_ENABLE			BIT(0)
#define PCIE_SII_INT_MASK0		0xe00
#define PCIE_SII_INT0			0xe08
#define   SII_BW_MGT_INT		BIT(18)
#define   SII_LINK_AUTO_BW_INT		BIT(16)
#define   SII_HP_INT			BIT(14)
#define   SII_INTX_DEASSERTED		GENMASK(12, 9)
#define   SII_INTX_ASSERTED		GENMASK(8, 5)
#define   SII_PME_INT			BIT(3)
#define   SII_AER_RC_ERR_INT		BIT(1)

/* The events of the Root Port itself, which it signals on INTA */
#define SII_RP_INT	(SII_BW_MGT_INT | SII_LINK_AUTO_BW_INT | SII_HP_INT | \
			 SII_PME_INT | SII_AER_RC_ERR_INT)

static const char * const sun60i_pcie_clk_names[] = {
	"dbi", "mstr", "slv", "aux", "pcie_inbound_axi",
};

struct sun60i_pcie {
	struct dw_pcie pci;
	void __iomem *app;
	struct clk_bulk_data clks[ARRAY_SIZE(sun60i_pcie_clk_names)];
	struct clk *ref_clk;
	struct reset_control *rsts;
	struct phy *phy;
	struct gpio_desc *perst;
	struct gpio_desc *power_enable;
	struct regulator *vpcie;
	struct irq_domain *intx_domain;
	int app_irq;
	/* Protects the INTx state and the SII interrupt mask */
	raw_spinlock_t intx_lock;
	unsigned long intx_level;
	unsigned long intx_masked;
	u32 sii_mask;
};

#define to_sun60i_pcie(x) dev_get_drvdata((x)->dev)

static int sun60i_pcie_start_link(struct dw_pcie *pci)
{
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);

	writel(readl(pcie->app + PCIE_LTSSM_CTRL) | LTSSM_ENABLE,
	       pcie->app + PCIE_LTSSM_CTRL);

	return 0;
}

static void sun60i_pcie_stop_link(struct dw_pcie *pci)
{
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);

	writel(readl(pcie->app + PCIE_LTSSM_CTRL) & ~LTSSM_ENABLE,
	       pcie->app + PCIE_LTSSM_CTRL);
}

static const struct dw_pcie_ops sun60i_pcie_ops = {
	.start_link	= sun60i_pcie_start_link,
	.stop_link	= sun60i_pcie_stop_link,
};

/*
 * The controller only latches the Assert_INTx and Deassert_INTx messages,
 * so the level of each virtual wire is tracked here. A wire which is still
 * asserted when it is unmasked sends no new message, so the interrupt is
 * injected again. The Root Port events stay latched until they are handled,
 * so they are masked in the hardware together with INTA.
 */
static void sun60i_pcie_write_sii_mask(struct sun60i_pcie *pcie)
{
	pcie->sii_mask = SII_INTX_ASSERTED | SII_INTX_DEASSERTED;
	if (!test_bit(0, &pcie->intx_masked))
		pcie->sii_mask |= SII_RP_INT;

	writel(pcie->sii_mask, pcie->app + PCIE_SII_INT_MASK0);
}

static irqreturn_t sun60i_pcie_app_irq_handler(int irq, void *data)
{
	struct sun60i_pcie *pcie = data;
	unsigned long asserted, deasserted, pending, hwirq;
	u32 status;

	raw_spin_lock(&pcie->intx_lock);
	status = readl(pcie->app + PCIE_SII_INT0) & pcie->sii_mask;
	writel(status, pcie->app + PCIE_SII_INT0);

	asserted = FIELD_GET(SII_INTX_ASSERTED, status);
	deasserted = FIELD_GET(SII_INTX_DEASSERTED, status);

	/* Both events latched means that the wire went back to its level */
	pcie->intx_level |= asserted & ~deasserted;
	pcie->intx_level &= ~(deasserted & ~asserted);
	pending = (asserted | pcie->intx_level) & ~pcie->intx_masked;

	/* The Root Port services clear these in their handlers */
	if (status & SII_RP_INT)
		pending |= BIT(0);
	raw_spin_unlock(&pcie->intx_lock);

	for_each_set_bit(hwirq, &pending, PCI_NUM_INTX)
		generic_handle_domain_irq(pcie->intx_domain, hwirq);

	return (status || pending) ? IRQ_HANDLED : IRQ_NONE;
}

static void sun60i_pcie_intx_mask(struct irq_data *data)
{
	struct sun60i_pcie *pcie = irq_data_get_irq_chip_data(data);
	unsigned long flags;

	raw_spin_lock_irqsave(&pcie->intx_lock, flags);
	__set_bit(data->hwirq, &pcie->intx_masked);
	if (!data->hwirq)
		sun60i_pcie_write_sii_mask(pcie);
	raw_spin_unlock_irqrestore(&pcie->intx_lock, flags);
}

static void sun60i_pcie_intx_unmask(struct irq_data *data)
{
	struct sun60i_pcie *pcie = irq_data_get_irq_chip_data(data);
	unsigned long flags;
	bool asserted;

	raw_spin_lock_irqsave(&pcie->intx_lock, flags);
	__clear_bit(data->hwirq, &pcie->intx_masked);
	if (!data->hwirq)
		sun60i_pcie_write_sii_mask(pcie);
	asserted = test_bit(data->hwirq, &pcie->intx_level);
	raw_spin_unlock_irqrestore(&pcie->intx_lock, flags);

	if (asserted)
		irq_set_irqchip_state(pcie->app_irq, IRQCHIP_STATE_PENDING, true);
}

static const struct irq_chip sun60i_pcie_intx_chip = {
	.name		= "INTx",
	.irq_mask	= sun60i_pcie_intx_mask,
	.irq_unmask	= sun60i_pcie_intx_unmask,
	.flags		= IRQCHIP_SKIP_SET_WAKE | IRQCHIP_MASK_ON_SUSPEND,
};

/* The unmask callback takes the descriptor lock of the parent interrupt */
static struct lock_class_key sun60i_pcie_intx_lock_class;
static struct lock_class_key sun60i_pcie_intx_request_class;

static int sun60i_pcie_intx_map(struct irq_domain *domain, unsigned int irq,
				irq_hw_number_t hwirq)
{
	irq_set_lockdep_class(irq, &sun60i_pcie_intx_lock_class,
			      &sun60i_pcie_intx_request_class);
	irq_set_chip_and_handler(irq, &sun60i_pcie_intx_chip, handle_level_irq);
	irq_set_chip_data(irq, domain->host_data);

	return 0;
}

static const struct irq_domain_ops sun60i_pcie_intx_domain_ops = {
	.map = sun60i_pcie_intx_map,
};

static void sun60i_pcie_remove_intx_domain(void *data)
{
	struct sun60i_pcie *pcie = data;

	irq_domain_remove(pcie->intx_domain);
}

static int sun60i_pcie_init_intx(struct sun60i_pcie *pcie)
{
	struct device *dev = pcie->pci.dev;
	struct device_node *intc =
		of_get_child_by_name(dev->of_node, "legacy-interrupt-controller");

	if (!intc)
		return dev_err_probe(dev, -EINVAL, "missing the INTx controller node\n");

	raw_spin_lock_init(&pcie->intx_lock);
	pcie->intx_masked = GENMASK(PCI_NUM_INTX - 1, 0);

	pcie->intx_domain = irq_domain_create_linear(of_fwnode_handle(intc),
						     PCI_NUM_INTX,
						     &sun60i_pcie_intx_domain_ops,
						     pcie);
	of_node_put(intc);
	if (!pcie->intx_domain)
		return dev_err_probe(dev, -ENOMEM, "failed to create the INTx domain\n");

	return devm_add_action_or_reset(dev, sun60i_pcie_remove_intx_domain, pcie);
}

static int sun60i_pcie_slot_on(struct sun60i_pcie *pcie)
{
	int ret;

	gpiod_set_value_cansleep(pcie->perst, 1);
	if (pcie->vpcie) {
		ret = regulator_enable(pcie->vpcie);
		if (ret)
			return ret;
	}

	gpiod_set_value_cansleep(pcie->power_enable, 1);
	return 0;
}

static void sun60i_pcie_slot_off(struct sun60i_pcie *pcie)
{
	gpiod_set_value_cansleep(pcie->perst, 1);
	gpiod_set_value_cansleep(pcie->power_enable, 0);
	if (pcie->vpcie)
		regulator_disable(pcie->vpcie);
}

static int sun60i_pcie_power_on(struct sun60i_pcie *pcie)
{
	struct device *dev = pcie->pci.dev;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(pcie->clks), pcie->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the clocks\n");

	ret = reset_control_deassert(pcie->rsts);
	if (ret) {
		dev_err_probe(dev, ret, "failed to deassert the resets\n");
		goto err_disable_clks;
	}

	/* The PHY only becomes ready with the power-up reset and AUX clock */
	ret = phy_init(pcie->phy);
	if (ret) {
		dev_err_probe(dev, ret, "failed to initialize the PHY\n");
		goto err_assert_rsts;
	}

	ret = phy_power_on(pcie->phy);
	if (ret) {
		dev_err_probe(dev, ret, "failed to power on the PHY\n");
		goto err_exit_phy;
	}

	/* The PHY derives the slot reference clock from its PLL */
	ret = clk_prepare_enable(pcie->ref_clk);
	if (ret) {
		dev_err_probe(dev, ret, "failed to enable the reference clock\n");
		goto err_power_off_phy;
	}

	return 0;

err_power_off_phy:
	phy_power_off(pcie->phy);
err_exit_phy:
	phy_exit(pcie->phy);
err_assert_rsts:
	reset_control_assert(pcie->rsts);
err_disable_clks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(pcie->clks), pcie->clks);
	return ret;
}

static void sun60i_pcie_power_off(struct sun60i_pcie *pcie)
{
	clk_disable_unprepare(pcie->ref_clk);
	phy_power_off(pcie->phy);
	phy_exit(pcie->phy);
	reset_control_assert(pcie->rsts);
	clk_bulk_disable_unprepare(ARRAY_SIZE(pcie->clks), pcie->clks);
}

/* VPD requests never complete on this controller. */
static void sun60i_pcie_remove_vpd(struct dw_pcie *pci)
{
	u8 prev = PCI_CAPABILITY_LIST;
	u8 pos = dw_pcie_readb_dbi(pci, prev) & ~3;
	unsigned int i;

	for (i = 0; i < (PCI_CFG_SPACE_SIZE - 0x40) / 4 && pos >= 0x40; i++) {
		u8 next = dw_pcie_readb_dbi(pci, pos + PCI_CAP_LIST_NEXT);

		if (dw_pcie_readb_dbi(pci, pos + PCI_CAP_LIST_ID) == PCI_CAP_ID_VPD) {
			dw_pcie_dbi_ro_wr_en(pci);
			dw_pcie_writeb_dbi(pci, prev, next);
			dw_pcie_dbi_ro_wr_dis(pci);
			return;
		}

		prev = pos + PCI_CAP_LIST_NEXT;
		pos = next & ~3;
	}
}

static int sun60i_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);
	struct device *dev = pci->dev;
	int ret;

	ret = sun60i_pcie_slot_on(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on the slot\n");

	ret = sun60i_pcie_power_on(pcie);
	if (ret)
		goto err_power_off_slot;

	writel(FIELD_PREP(DEVICE_TYPE, DEVICE_TYPE_RC), pcie->app + PCIE_LTSSM_CTRL);
	sun60i_pcie_remove_vpd(pci);

	raw_spin_lock_irq(&pcie->intx_lock);
	pcie->intx_level = 0;
	pcie->sii_mask = 0;
	writel(0, pcie->app + PCIE_SII_INT_MASK0);
	writel(~0, pcie->app + PCIE_SII_INT0);
	readl(pcie->app + PCIE_SII_INT0);
	raw_spin_unlock_irq(&pcie->intx_lock);

	ret = devm_request_irq(dev, pcie->app_irq, sun60i_pcie_app_irq_handler,
			       IRQF_NO_THREAD, dev_name(dev), pcie);
	if (ret)
		goto err_power_off;

	raw_spin_lock_irq(&pcie->intx_lock);
	sun60i_pcie_write_sii_mask(pcie);
	raw_spin_unlock_irq(&pcie->intx_lock);

	/* PERST# is held since before enabling slot power and REFCLK. */
	msleep(100);
	gpiod_set_value_cansleep(pcie->perst, 0);

	return 0;

err_power_off:
	sun60i_pcie_power_off(pcie);
err_power_off_slot:
	sun60i_pcie_slot_off(pcie);
	return ret;
}

static void sun60i_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct sun60i_pcie *pcie = to_sun60i_pcie(pci);

	gpiod_set_value_cansleep(pcie->perst, 1);
	sun60i_pcie_stop_link(pci);
	devm_free_irq(pci->dev, pcie->app_irq, pcie);
	writel(0, pcie->app + PCIE_SII_INT_MASK0);
	readl(pcie->app + PCIE_SII_INT_MASK0);
	sun60i_pcie_power_off(pcie);
	sun60i_pcie_slot_off(pcie);
}

static const struct dw_pcie_host_ops sun60i_pcie_host_ops = {
	.host_init = sun60i_pcie_host_init,
	.host_deinit = sun60i_pcie_host_deinit,
};

static int sun60i_pcie_get_phy(struct sun60i_pcie *pcie)
{
	struct device *dev = pcie->pci.dev;
	struct device_node *port =
		of_get_child_by_name(dev->of_node, "pcie");

	if (!port)
		return dev_err_probe(dev, -EINVAL, "missing the Root Port node\n");

	pcie->phy = devm_of_phy_get(dev, port, NULL);
	of_node_put(port);
	if (IS_ERR(pcie->phy))
		return dev_err_probe(dev, PTR_ERR(pcie->phy), "failed to get the PHY\n");

	return 0;
}

static int sun60i_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun60i_pcie *pcie;
	struct dw_pcie_rp *pp;
	int i, ret;

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie)
		return -ENOMEM;

	pcie->pci.dev = dev;
	pcie->pci.ops = &sun60i_pcie_ops;
	pp = &pcie->pci.pp;
	pp->ops = &sun60i_pcie_host_ops;
	platform_set_drvdata(pdev, pcie);

	pcie->app = devm_platform_ioremap_resource_byname(pdev, "app");
	if (IS_ERR(pcie->app))
		return PTR_ERR(pcie->app);

	pcie->app_irq = platform_get_irq_byname(pdev, "app");
	if (pcie->app_irq < 0)
		return pcie->app_irq;

	for (i = 0; i < ARRAY_SIZE(pcie->clks); i++)
		pcie->clks[i].id = sun60i_pcie_clk_names[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(pcie->clks), pcie->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	pcie->ref_clk = devm_clk_get_optional(dev, "ref");
	if (IS_ERR(pcie->ref_clk))
		return dev_err_probe(dev, PTR_ERR(pcie->ref_clk),
				     "failed to get the reference clock\n");

	pcie->rsts = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(pcie->rsts))
		return dev_err_probe(dev, PTR_ERR(pcie->rsts), "failed to get the resets\n");

	pcie->perst = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pcie->perst))
		return dev_err_probe(dev, PTR_ERR(pcie->perst), "failed to get PERST#\n");

	pcie->power_enable = devm_gpiod_get_optional(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(pcie->power_enable))
		return dev_err_probe(dev, PTR_ERR(pcie->power_enable), "failed to get power enable\n");

	pcie->vpcie = devm_regulator_get_optional(dev, "vpcie3v3");
	if (IS_ERR(pcie->vpcie)) {
		ret = PTR_ERR(pcie->vpcie);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "failed to get slot supply\n");
		pcie->vpcie = NULL;
	}

	ret = sun60i_pcie_get_phy(pcie);
	if (ret)
		return ret;

	ret = sun60i_pcie_init_intx(pcie);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power the controller domain\n");

	ret = dw_pcie_host_init(pp);
	if (ret)
		pm_runtime_put_sync(dev);

	return ret;
}

static int sun60i_pcie_remove(struct platform_device *pdev)
{
	struct sun60i_pcie *pcie = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&pcie->pci.pp);
	pm_runtime_put_sync(&pdev->dev);

	return 0;
}

static const struct of_device_id sun60i_pcie_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-pcie" },
	{ }
};

MODULE_DEVICE_TABLE(of, sun60i_pcie_of_match);

static struct platform_driver sun60i_pcie_driver = {
	.probe	= sun60i_pcie_probe,
	.remove	= sun60i_pcie_remove,
	.driver	= {
		.name			= "sun60i-a733-pcie",
		.of_match_table		= sun60i_pcie_of_match,
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(sun60i_pcie_driver);

MODULE_DESCRIPTION("Allwinner A733 PCIe host controller");
MODULE_AUTHOR("Jernej Skrabec <jernej.skrabec@gmail.com>");
MODULE_LICENSE("GPL");
