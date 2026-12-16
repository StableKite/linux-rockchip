// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/soc/sunxi/sun60i-iommu.h>

#include "cedrus_a733_enc_power.h"

#define A733_ENC_TOP_MODE		0x800
#define A733_ENC_TOP_RESET		0x804
#define A733_ENC_MODE_SRAM_POWER_DOWN	GENMASK(31, 30)
#define A733_ENC_MODE_AVC_ISP		(BIT(7) | BIT(6))
#define A733_ENC_MODE_DEC_DISABLED	GENMASK(2, 0)
#define A733_ENC_RESET_VCU		(BIT(4) | BIT(0))
#define A733_ENC_RESET_AVC		BIT(24)
#define A733_ENC_RATE_LIMIT		400000000
#define A733_ENC_MODULE_CLK		4

static int cedrus_a733_enc_pulse_reset(void __iomem *base, u32 mask)
{
	void __iomem *reg = base + A733_ENC_TOP_RESET;
	bool asserted;
	u32 value;

	writel(readl(reg) | mask, reg);
	value = readl(reg);
	asserted = (value & mask) == mask;
	writel(value & ~mask, reg);
	value = readl(reg);
	return !asserted || (value & mask) ? -EIO : 0;
}

static int cedrus_a733_enc_top_init(void __iomem *base)
{
	void __iomem *mode = base + A733_ENC_TOP_MODE;
	u32 expected = A733_ENC_MODE_AVC_ISP | A733_ENC_MODE_DEC_DISABLED;
	u32 mask = A733_ENC_MODE_SRAM_POWER_DOWN | expected;
	u32 value;
	int ret;

	/* The A733 BSP pulses the VCU with the running clocks before using it. */
	ret = cedrus_a733_enc_pulse_reset(base, A733_ENC_RESET_VCU);
	if (ret)
		return ret;

	/* Wake the local SRAM and keep the encoder disabled during the AVC reset. */
	value = readl(mode);
	writel((value & ~mask) | A733_ENC_MODE_DEC_DISABLED, mode);
	if ((readl(mode) & mask) != A733_ENC_MODE_DEC_DISABLED)
		return -EIO;
	ret = cedrus_a733_enc_pulse_reset(base, A733_ENC_RESET_AVC);
	if (ret)
		return ret;
	writel((readl(mode) & ~mask) | expected, mode);
	return (readl(mode) & mask) == expected ? 0 : -EIO;
}

static int cedrus_a733_enc_assert_reset(struct cedrus_a733_enc_power *power)
{
	int ret = reset_control_assert(power->reset);

	if (ret)
		return ret;
	ret = reset_control_status(power->reset);
	return ret > 0 ? 0 : ret ?: -EIO;
}

int cedrus_a733_enc_power_set_format(struct cedrus_a733_enc_power *power, u32 format)
{
	int ret;

	if (power->capture_format && power->capture_format != format) {
		/* The two codecs interpret shared registers and local SRAM differently. */
		ret = cedrus_a733_enc_top_init(power->base);
		if (ret) {
			WRITE_ONCE(power->ready, false);
			return ret;
		}
	}
	power->capture_format = format;
	return 0;
}

static int cedrus_a733_enc_runtime_resume(struct device *dev)
{
	struct cedrus_a733_enc_power *power = dev_get_drvdata(dev);
	struct clk *mod = power->clocks[A733_ENC_MODULE_CLK].clk;
	unsigned long rate;
	int ret;

	if (WARN_ON(power->clocks_on))
		return -EBUSY;
	ret = pm_runtime_resume_and_get(power->domain);
	if (ret < 0)
		return ret;
	ret = clk_set_rate_exclusive(mod, A733_ENC_RATE_LIMIT);
	if (ret)
		goto put_domain;
	rate = clk_get_rate(mod);
	if (!rate || rate > A733_ENC_RATE_LIMIT) {
		ret = -ERANGE;
		goto put_rate;
	}
	ret = reset_control_reset(power->reset);
	if (ret)
		goto assert_reset;
	ret = reset_control_status(power->reset);
	if (ret) {
		ret = ret < 0 ? ret : -EIO;
		goto assert_reset;
	}
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(power->clocks), power->clocks);
	if (ret)
		goto assert_reset;
	power->clocks_on = true;
	ret = cedrus_a733_enc_top_init(power->base);
	if (ret)
		goto assert_reset;
	power->capture_format = 0;
	WRITE_ONCE(power->ready, true);
	return 0;

assert_reset:
	/* No job has been admitted in this power cycle. */
	if (cedrus_a733_enc_assert_reset(power))
		dev_err(dev, "failed to restore encoder reset after startup error\n");
	if (power->clocks_on) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(power->clocks), power->clocks);
		power->clocks_on = false;
	}
put_rate:
	clk_rate_exclusive_put(mod);
put_domain:
	pm_runtime_put(power->domain);
	return ret;
}

static int cedrus_a733_enc_runtime_suspend(struct device *dev)
{
	struct cedrus_a733_enc_power *power = dev_get_drvdata(dev);
	int ret;

	/* A reset acknowledgement does not prove that outstanding DMA has drained. */
	if (READ_ONCE(power->dma_uncertain))
		return -EBUSY;
	if (!power->clocks_on)
		return 0;
	WRITE_ONCE(power->ready, false);
	ret = cedrus_a733_enc_assert_reset(power);
	if (ret)
		return ret;
	clk_bulk_disable_unprepare(ARRAY_SIZE(power->clocks), power->clocks);
	clk_rate_exclusive_put(power->clocks[A733_ENC_MODULE_CLK].clk);
	power->clocks_on = false;
	pm_runtime_put(power->domain);
	return 0;
}

static int __maybe_unused cedrus_a733_enc_system_suspend(struct device *dev)
{
	/* Translation is not yet restorable across system sleep. */
	return -EBUSY;
}

const struct dev_pm_ops cedrus_a733_enc_pm_ops = {
	RUNTIME_PM_OPS(cedrus_a733_enc_runtime_suspend, cedrus_a733_enc_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(cedrus_a733_enc_system_suspend, NULL)
};

int cedrus_a733_enc_power_init(struct cedrus_a733_enc_power *power, struct device *dev,
			       void __iomem *base)
{
	int ret;

	if (!IS_ENABLED(CONFIG_PM) || !dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "missing encoder power domain\n");
	if (!sun60i_iommu_dma_ready(dev))
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for encoder DMA translation\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	*power = (struct cedrus_a733_enc_power){
		.dev = dev,
		.base = base,
		.clocks = { { .id = "ahb-master" }, { .id = "mbus-master" }, { .id = "ram" },
			    { .id = "ahb" }, { .id = "mod" } },
	};
	ret = clk_bulk_get(dev, ARRAY_SIZE(power->clocks), power->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get encoder clocks\n");
	power->reset = reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(power->reset)) {
		ret = dev_err_probe(dev, PTR_ERR(power->reset), "failed to get encoder reset\n");
		goto put_clocks;
	}

	/* Keep an independent domain attachment for an unresolved DMA fault. */
	power->domain = genpd_dev_pm_attach_by_id(dev, 0);
	if (IS_ERR_OR_NULL(power->domain)) {
		ret = dev_err_probe(dev, PTR_ERR_OR_ZERO(power->domain) ?: -ENODEV,
				    "failed to retain encoder power domain\n");
		goto put_reset;
	}
	dev_set_drvdata(dev, power);
	return 0;

put_reset:
	reset_control_put(power->reset);
put_clocks:
	clk_bulk_put(ARRAY_SIZE(power->clocks), power->clocks);
	return ret;
}

void cedrus_a733_enc_power_cleanup(struct cedrus_a733_enc_power *power)
{
	pm_runtime_disable(power->domain);
	dev_pm_domain_detach(power->domain, true);
	reset_control_put(power->reset);
	clk_bulk_put(ARRAY_SIZE(power->clocks), power->clocks);
}
