// SPDX-License-Identifier: GPL-2.0
/*
 * Allwinner CE v5 True Random Number Generator driver
 *
 * Copyright (C) 2026 Alastair D'Silva <alastair@d-silva.org>
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/hw_random.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/string.h>

#define CE_REG_TSK0			0x00
#define CE_REG_TSK1			0x04
#define CE_REG_ICR			0x08
#define CE_REG_ISR			0x0c
#define CE_REG_TLR			0x10
#define CE_REG_TSR			0x14
#define CE_REG_ERR			0x18
#define CE_REG_LPC			0xd0

#define CE_MAX_SG			8
#define CE_TRNG_FLOW			2
#define CE_ISR_FLOW_MASK(flow)		(GENMASK(1, 0) << ((flow) * 2))
#define CE_ICR_FLOW_EN(flow)		BIT(flow)
#define CE_TLR_HASH_RBG_START		BIT(10)
#define CE_TSR_BUSY_MASK		GENMASK(7, 0)
#define CE_ERR_FLOW_MASK(flow)		(GENMASK(7, 0) << ((flow) * 8))
#define CE_LPC_DBL_ENT_SRC_EN		BIT(1)

#define CE_COMM_LPKG			BIT(12)
#define CE_COMM_IE			BIT(16)
#define CE_CMD_HASH_SHA256		3
#define CE_CMD_RNG_TRNG			2
#define CE_CMD_RNG_SHIFT		8

#define CE_TRNG_CHUNK_BYTES		32
#define CE_TRNG_TIMEOUT_MS		100
#define CE_AUTOSUSPEND_DELAY_MS		100

struct sun55i_ce_sg {
	u8 src_addr[5];
	u8 dst_addr[5];
	u8 pad[2];
	__le32 src_len;
	__le32 dst_len;
} __packed;

struct sun55i_ce_task {
	__le32 comm_ctl;
	__le32 main_cmd;
	u8 data_len[5];
	u8 key_addr[5];
	u8 iv_addr[5];
	u8 pad;
	struct sun55i_ce_sg sg[CE_MAX_SG];
	u8 next_sg_addr[5];
	u8 next_task_addr[5];
	u8 pad2[2];
	__le32 reserved[3];
} __packed;

static_assert(sizeof(struct sun55i_ce_sg) == 20);
static_assert(sizeof(struct sun55i_ce_task) == 208);

struct sun55i_ce_variant {
	bool has_lpc;
};

static const char * const sun55i_ce_clk_names[] = {
	"bus", "mod", "ram", "trng",
};

struct sun55i_ce_trng {
	struct device *dev;
	void __iomem *base;
	const struct sun55i_ce_variant *variant;
	struct clk_bulk_data clks[ARRAY_SIZE(sun55i_ce_clk_names)];
	struct reset_control *reset;
	struct mutex lock; /* serializes hardware access and system suspend */
	struct completion done;
	struct sun55i_ce_task *task;
	dma_addr_t task_dma;
	u8 *rng_buf;
	dma_addr_t buf_dma;
	struct hwrng rng;
	int irq;
	bool hw_on;
	bool irq_enabled;
	bool dma_pending;
	bool system_suspended;
};

static void sun55i_ce_set_addr40(u8 dst[5], dma_addr_t addr)
{
	dst[0] = lower_32_bits(addr) & 0xff;
	dst[1] = (lower_32_bits(addr) >> 8) & 0xff;
	dst[2] = (lower_32_bits(addr) >> 16) & 0xff;
	dst[3] = (lower_32_bits(addr) >> 24) & 0xff;
	dst[4] = upper_32_bits(addr) & 0xff;
}

static irqreturn_t sun55i_ce_trng_irq(int irq, void *data)
{
	struct sun55i_ce_trng *priv = data;
	u32 isr;

	isr = readl(priv->base + CE_REG_ISR);
	if (!(isr & CE_ISR_FLOW_MASK(CE_TRNG_FLOW)))
		return IRQ_NONE;

	writel(isr & CE_ISR_FLOW_MASK(CE_TRNG_FLOW), priv->base + CE_REG_ISR);
	readl(priv->base + CE_REG_ISR);
	complete(&priv->done);

	return IRQ_HANDLED;
}

static void sun55i_ce_mask_trng_irq(struct sun55i_ce_trng *priv)
{
	writel(readl(priv->base + CE_REG_ICR) & ~CE_ICR_FLOW_EN(CE_TRNG_FLOW),
	       priv->base + CE_REG_ICR);
	readl(priv->base + CE_REG_ICR);
}

static int sun55i_ce_hw_init(struct sun55i_ce_trng *priv)
{
	int ret;

	if (priv->hw_on)
		return priv->irq_enabled ? 0 : -EIO;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return ret;

	ret = reset_control_assert(priv->reset);
	if (!ret)
		ret = reset_control_deassert(priv->reset);
	if (ret) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);
		return ret;
	}

	if (priv->variant->has_lpc)
		writel(readl(priv->base + CE_REG_LPC) | CE_LPC_DBL_ENT_SRC_EN,
		       priv->base + CE_REG_LPC);

	sun55i_ce_mask_trng_irq(priv);
	writel(CE_ISR_FLOW_MASK(CE_TRNG_FLOW), priv->base + CE_REG_ISR);
	readl(priv->base + CE_REG_ISR);
	priv->hw_on = true;
	enable_irq(priv->irq);
	priv->irq_enabled = true;
	return 0;
}

static int sun55i_ce_hw_fini(struct sun55i_ce_trng *priv)
{
	int ret;

	if (!priv->hw_on)
		return 0;

	if (priv->irq_enabled) {
		sun55i_ce_mask_trng_irq(priv);
		disable_irq(priv->irq);
		priv->irq_enabled = false;
	}

	ret = reset_control_assert(priv->reset);
	if (ret)
		return ret;

	priv->dma_pending = false;
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);
	priv->hw_on = false;
	return 0;
}

static void sun55i_ce_hw_fini_action(void *data)
{
	struct sun55i_ce_trng *priv = data;

	if (sun55i_ce_hw_fini(priv))
		dev_err(priv->dev, "Failed to reset CE on teardown\n");
}

static void sun55i_ce_free_buffers(void *data)
{
	struct sun55i_ce_trng *priv = data;

	/* A failed reset can leave CE with the descriptor and output address. */
	if (priv->dma_pending) {
		dev_err(priv->dev, "Retaining CE buffers after failed reset\n");
		return;
	}

	if (priv->rng_buf) {
		memzero_explicit(priv->rng_buf, CE_TRNG_CHUNK_BYTES);
		dma_free_coherent(priv->dev, CE_TRNG_CHUNK_BYTES, priv->rng_buf,
				  priv->buf_dma);
	}
	dma_free_coherent(priv->dev, sizeof(*priv->task), priv->task, priv->task_dma);
}

static int sun55i_ce_trng_read_chunk(struct sun55i_ce_trng *priv)
{
	u32 status, esr;
	int ret;

	if (!priv->irq_enabled || priv->dma_pending)
		return -EIO;
	memset(priv->task, 0, sizeof(*priv->task));
	priv->task->comm_ctl = cpu_to_le32(CE_TRNG_FLOW | CE_COMM_LPKG |
					   CE_COMM_IE);
	priv->task->main_cmd = cpu_to_le32(CE_CMD_HASH_SHA256 |
					   (CE_CMD_RNG_TRNG << CE_CMD_RNG_SHIFT));
	sun55i_ce_set_addr40(priv->task->sg[0].dst_addr, priv->buf_dma);
	priv->task->sg[0].dst_len = cpu_to_le32(CE_TRNG_CHUNK_BYTES);

	reinit_completion(&priv->done);

	writel(CE_ISR_FLOW_MASK(CE_TRNG_FLOW), priv->base + CE_REG_ISR);
	writel(readl(priv->base + CE_REG_ICR) | CE_ICR_FLOW_EN(CE_TRNG_FLOW),
	       priv->base + CE_REG_ICR);
	writel(lower_32_bits(priv->task_dma), priv->base + CE_REG_TSK0);
	writel(upper_32_bits(priv->task_dma), priv->base + CE_REG_TSK1);
	priv->dma_pending = true;
	dma_wmb();
	writel(CE_TLR_HASH_RBG_START, priv->base + CE_REG_TLR);

	ret = -ETIMEDOUT;
	if (wait_for_completion_timeout(&priv->done,
					msecs_to_jiffies(CE_TRNG_TIMEOUT_MS)))
		ret = readl_poll_timeout(priv->base + CE_REG_TSR, status,
					 !(status & CE_TSR_BUSY_MASK), 10, 1000);
	if (ret) {
		dev_err_ratelimited(priv->dev, "TRNG timeout\n");
		if (!sun55i_ce_hw_fini(priv))
			memzero_explicit(priv->rng_buf, CE_TRNG_CHUNK_BYTES);
		return ret;
	}

	dma_rmb();
	priv->dma_pending = false;
	sun55i_ce_mask_trng_irq(priv);

	esr = readl(priv->base + CE_REG_ERR) & CE_ERR_FLOW_MASK(CE_TRNG_FLOW);
	if (esr) {
		memzero_explicit(priv->rng_buf, CE_TRNG_CHUNK_BYTES);
		dev_err_ratelimited(priv->dev, "CE error status: 0x%x\n", esr);
		return -EIO;
	}

	return 0;
}

static int sun55i_ce_trng_read(struct hwrng *rng, void *buf, size_t max,
			       bool wait)
{
	struct sun55i_ce_trng *priv = container_of(rng, struct sun55i_ce_trng,
						   rng);
	u8 *dst = buf;
	size_t read = 0;
	int ret;

	if (!wait || !max)
		return 0;
	if (READ_ONCE(priv->system_suspended))
		return -EAGAIN;
	max = min_t(size_t, max, INT_MAX);

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0)
		return ret;
	mutex_lock(&priv->lock);

	if (priv->system_suspended) {
		ret = -EAGAIN;
		goto unlock;
	}

	ret = sun55i_ce_hw_init(priv);
	while (!ret && read < max) {
		size_t chunk = min_t(size_t, max - read, CE_TRNG_CHUNK_BYTES);

		ret = sun55i_ce_trng_read_chunk(priv);
		if (ret)
			break;

		memcpy(dst + read, priv->rng_buf, chunk);
		memzero_explicit(priv->rng_buf, CE_TRNG_CHUNK_BYTES);
		read += chunk;
	}

unlock:
	mutex_unlock(&priv->lock);
	pm_runtime_mark_last_busy(priv->dev);

	pm_runtime_put_autosuspend(priv->dev);

	if (read)
		return read;
	return ret;
}

static int sun55i_ce_trng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun55i_ce_trng *priv;
	int irq, ret, i;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->variant = device_get_match_data(dev);
	if (!priv->variant)
		return -EINVAL;

	mutex_init(&priv->lock);
	init_completion(&priv->done);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set DMA mask\n");

	priv->task = dma_alloc_coherent(dev, sizeof(*priv->task),
					&priv->task_dma, GFP_KERNEL);
	if (!priv->task)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, sun55i_ce_free_buffers, priv);
	if (ret)
		return ret;

	priv->rng_buf = dma_alloc_coherent(dev, CE_TRNG_CHUNK_BYTES,
					  &priv->buf_dma, GFP_KERNEL);
	if (!priv->rng_buf)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(sun55i_ce_clk_names); i++)
		priv->clks[i].id = sun55i_ce_clk_names[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get clocks\n");

	priv->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(priv->reset))
		return dev_err_probe(dev, PTR_ERR(priv->reset),
				     "Failed to get reset\n");

	platform_set_drvdata(pdev, priv);
	priv->irq = irq;

	ret = devm_request_irq(dev, irq, sun55i_ce_trng_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request IRQ\n");

	ret = devm_add_action_or_reset(dev, sun55i_ce_hw_fini_action, priv);
	if (ret)
		return ret;

	ret = sun55i_ce_hw_init(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize hardware\n");

	pm_runtime_get_noresume(dev);
	ret = pm_runtime_set_active(dev);
	if (ret) {
		pm_runtime_put_noidle(dev);
		return ret;
	}
	pm_runtime_set_autosuspend_delay(dev, CE_AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret) {
		pm_runtime_put_noidle(dev);
		return ret;
	}

	priv->rng.name = dev_name(dev);
	priv->rng.read = sun55i_ce_trng_read;

	ret = devm_hwrng_register(dev, &priv->rng);
	if (ret) {
		pm_runtime_put_noidle(dev);
		return dev_err_probe(dev, ret, "Failed to register hwrng\n");
	}

	pm_runtime_put_autosuspend(dev);

	return 0;
}

static int sun55i_ce_trng_suspend(struct device *dev)
{
	struct sun55i_ce_trng *priv = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&priv->lock);
	ret = sun55i_ce_hw_fini(priv);
	mutex_unlock(&priv->lock);
	return ret;
}

static int sun55i_ce_trng_resume(struct device *dev)
{
	struct sun55i_ce_trng *priv = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&priv->lock);
	ret = sun55i_ce_hw_init(priv);
	mutex_unlock(&priv->lock);
	return ret;
}

static void sun55i_ce_trng_set_sleep(struct sun55i_ce_trng *priv, bool suspended)
{
	mutex_lock(&priv->lock);
	WRITE_ONCE(priv->system_suspended, suspended);
	mutex_unlock(&priv->lock);
}

static int sun55i_ce_trng_system_suspend(struct device *dev)
{
	struct sun55i_ce_trng *priv = dev_get_drvdata(dev);
	int ret;

	/* Force suspend can ignore runtime PM references. Drain any active read. */
	sun55i_ce_trng_set_sleep(priv, true);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		sun55i_ce_trng_set_sleep(priv, false);
	return ret;
}

static int sun55i_ce_trng_system_resume(struct device *dev)
{
	struct sun55i_ce_trng *priv = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (!ret)
		sun55i_ce_trng_set_sleep(priv, false);
	return ret;
}

static const struct dev_pm_ops sun55i_ce_trng_pm_ops = {
	RUNTIME_PM_OPS(sun55i_ce_trng_suspend, sun55i_ce_trng_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(sun55i_ce_trng_system_suspend, sun55i_ce_trng_system_resume)
};

static const struct sun55i_ce_variant sun55i_a523_variant = {
	.has_lpc = false,
};

static const struct sun55i_ce_variant sun60i_a733_variant = {
	.has_lpc = true,
};

static const struct of_device_id sun55i_ce_trng_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-crypto",
	  .data = &sun60i_a733_variant },
	{ .compatible = "allwinner,sun55i-a523-crypto",
	  .data = &sun55i_a523_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, sun55i_ce_trng_of_match);

static struct platform_driver sun55i_ce_trng_driver = {
	.probe = sun55i_ce_trng_probe,
	.driver = {
		.name = "sun55i-ce-trng",
		.pm = pm_ptr(&sun55i_ce_trng_pm_ops),
		.of_match_table = sun55i_ce_trng_of_match,
	},
};
module_platform_driver(sun55i_ce_trng_driver);

MODULE_AUTHOR("Alastair D'Silva <alastair@d-silva.org>");
MODULE_DESCRIPTION("Allwinner CE v5 True Random Number Generator driver");
MODULE_LICENSE("GPL");
