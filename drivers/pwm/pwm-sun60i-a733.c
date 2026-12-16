// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A733 main-domain PWM controller.
 *
 * Register layout based on the A733 User Manual, section 18.7, and
 * the DockSeed A733 PWM driver.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/time.h>

#define A733_PWM_CHANNELS	10
#define A733_PWM_PCCR(ch)	(0x20 + (ch) / 2 * 4)
#define A733_PWM_SOURCE		GENMASK(8, 7)
#define A733_PWM_DIV		GENMASK(3, 0)
#define A733_PWM_PAIR_MASK	(A733_PWM_SOURCE | A733_PWM_DIV)
#define A733_PWM_PCGR		0x40
#define A733_PWM_BYPASS(ch)	BIT((ch) + 16)
#define A733_PWM_PER		0x80
#define A733_PWM_PCR(ch)	(0x100 + (ch) * 0x40)
#define A733_PWM_PRESCALE	GENMASK(7, 0)
#define A733_PWM_ACTIVE_HIGH	BIT(8)
#define A733_PWM_PULSE_MODE	BIT(9)
#define A733_PWM_PERIOD_BUSY	BIT(11)
#define A733_PWM_PPR(ch)	(A733_PWM_PCR(ch) + 4)
#define A733_PWM_PERIOD		GENMASK(31, 16)
#define A733_PWM_ACTIVE		GENMASK(15, 0)

#define A733_PWM_MAX_DIV	8
#define A733_PWM_MAX_PRESCALE	256
#define A733_PWM_MAX_TICKS	65536

static const char * const a733_pwm_sources[] = { "sys24m", "apb" };

struct a733_pwm {
	struct pwm_chip chip;
	void __iomem *base;
	struct clk *source[ARRAY_SIZE(a733_pwm_sources)];
	struct mutex lock;
};

struct a733_pwm_config {
	unsigned int source;
	unsigned int div;
	unsigned int prescale;
	unsigned int period;
	unsigned int active;
};

static u64 a733_pwm_ticks_to_ns(unsigned long rate,
			       const struct a733_pwm_config *cfg,
			       unsigned int ticks)
{
	u64 input_cycles = ((u64)ticks * cfg->prescale) << cfg->div;

	return DIV64_U64_ROUND_UP(input_cycles * NSEC_PER_SEC, rate);
}

static bool a733_pwm_calculate(unsigned long rate, unsigned long bus_rate,
			      const struct pwm_state *state,
			      struct a733_pwm_config *cfg)
{
	u64 cycles, max_cycles, prescale, divisor;

	max_cycles = (u64)A733_PWM_MAX_TICKS * A733_PWM_MAX_PRESCALE << cfg->div;
	if (!rate || !bus_rate || state->period >
	    DIV64_U64_ROUND_UP(max_cycles * NSEC_PER_SEC, rate))
		return false;

	cycles = mul_u64_u64_div_u64(state->period, rate, NSEC_PER_SEC);
	if (cycles < (1U << cfg->div))
		return false;

	/* Find the smallest prescale whose floored period fits in 16 bits. */
	prescale = div64_u64(cycles, ((u64)A733_PWM_MAX_TICKS + 1) << cfg->div) + 1;
	/* Updating PPR while running requires PCLK faster than the counter. */
	prescale = max(prescale, ((rate / bus_rate) >> cfg->div) + 1ULL);
	if (prescale > A733_PWM_MAX_PRESCALE || cycles < (prescale << cfg->div))
		return false;

	divisor = prescale << cfg->div;
	cfg->prescale = prescale;
	cfg->period = div64_u64(cycles, divisor);
	cfg->active = min_t(u64, A733_PWM_MAX_TICKS - 1,
			    div64_u64(mul_u64_u64_div_u64(state->duty_cycle, rate,
							 NSEC_PER_SEC), divisor));

	return true;
}

static int a733_pwm_choose(struct a733_pwm *pwm, const struct pwm_state *state,
			   u32 pair, bool peer_active, bool running,
			   struct a733_pwm_config *best)
{
	struct a733_pwm_config cfg = {
		.source = FIELD_GET(A733_PWM_SOURCE, pair),
		.div = FIELD_GET(A733_PWM_DIV, pair),
	};
	unsigned long rate, bus_rate = clk_get_rate(pwm->source[1]);
	u64 period, best_period = 0;

	if (!state->period || state->duty_cycle > state->period)
		return -EINVAL;

	/* Preserve the running waveform's source and the peer's pair divider. */
	if ((running || peer_active) && cfg.source < ARRAY_SIZE(pwm->source) &&
	    cfg.div <= A733_PWM_MAX_DIV &&
	    a733_pwm_calculate(clk_get_rate(pwm->source[cfg.source]), bus_rate,
			       state, &cfg)) {
		*best = cfg;
		return 0;
	}
	if (peer_active)
		return -EBUSY;

	/* Prefer the closest period, then the greatest duty resolution. */
	for (cfg.source = 0; cfg.source < ARRAY_SIZE(pwm->source); cfg.source++) {
		rate = clk_get_rate(pwm->source[cfg.source]);
		for (cfg.div = 0; cfg.div <= A733_PWM_MAX_DIV; cfg.div++) {
			if (!a733_pwm_calculate(rate, bus_rate, state, &cfg))
				continue;

			period = a733_pwm_ticks_to_ns(rate, &cfg, cfg.period);
			if (period > best_period ||
			    (period == best_period && cfg.period > best->period)) {
				*best = cfg;
				best_period = period;
			}
		}
	}

	return best_period ? 0 : -EINVAL;
}

static void a733_pwm_read_config(u32 pair, u32 control, u32 counts,
				 struct a733_pwm_config *cfg)
{
	cfg->source = FIELD_GET(A733_PWM_SOURCE, pair);
	cfg->div = FIELD_GET(A733_PWM_DIV, pair);
	cfg->prescale = FIELD_GET(A733_PWM_PRESCALE, control) + 1;
	cfg->period = FIELD_GET(A733_PWM_PERIOD, counts) + 1;
	cfg->active = FIELD_GET(A733_PWM_ACTIVE, counts);
}

static unsigned long a733_pwm_rate(struct a733_pwm *pwm,
				   const struct a733_pwm_config *cfg)
{
	if (cfg->source >= ARRAY_SIZE(pwm->source) || cfg->div > A733_PWM_MAX_DIV)
		return 0;

	return clk_get_rate(pwm->source[cfg->source]);
}

static int a733_pwm_wait(struct a733_pwm *pwm, unsigned int ch, u32 pair)
{
	void __iomem *control = pwm->base + A733_PWM_PCR(ch);
	struct a733_pwm_config cfg;
	u64 timeout_us = 1000;
	unsigned long rate;
	u32 value = readl(control);

	if (!(value & A733_PWM_PERIOD_BUSY))
		return 0;

	a733_pwm_read_config(pair, value, readl(pwm->base + A733_PWM_PPR(ch)), &cfg);
	rate = a733_pwm_rate(pwm, &cfg);
	if (rate) {
		u64 period = a733_pwm_ticks_to_ns(rate, &cfg, cfg.period);

		timeout_us = clamp_t(u64, DIV64_U64_ROUND_UP(period, NSEC_PER_USEC),
				     timeout_us, 2000000);
	}

	return readl_poll_timeout(control, value, !(value & A733_PWM_PERIOD_BUSY),
				  20, timeout_us);
}

static bool a733_pwm_bypass_active(u32 gates, unsigned int ch)
{
	u32 mask = BIT(ch) | A733_PWM_BYPASS(ch);

	return (gates & mask) == mask;
}

static int a733_pwm_apply_locked(struct a733_pwm *pwm, unsigned int ch,
				 const struct pwm_state *state)
{
	void __iomem *base = pwm->base;
	struct a733_pwm_config cfg = {};
	u32 outputs = readl(base + A733_PWM_PER);
	u32 gates = readl(base + A733_PWM_PCGR);
	u32 pair, clock, control, period;
	unsigned int peer = ch ^ 1;
	bool running = outputs & BIT(ch);
	bool peer_active;
	int ret;

	if (!state->enabled) {
		writel(outputs & ~BIT(ch), base + A733_PWM_PER);
		writel(gates & ~(BIT(ch) | A733_PWM_BYPASS(ch)), base + A733_PWM_PCGR);
		return 0;
	}

	pair = readl(base + A733_PWM_PCCR(ch));
	/* Bypass can drive the pin while the channel's PER bit is clear. */
	peer_active = (outputs & BIT(peer)) || a733_pwm_bypass_active(gates, peer);
	ret = a733_pwm_choose(pwm, state, pair, peer_active, running, &cfg);
	if (ret)
		return ret;

	/* No register changes on an unsupported setting or busy update. */
	ret = a733_pwm_wait(pwm, ch, pair);
	if (ret)
		return ret;

	writel((gates & ~A733_PWM_BYPASS(ch)) | BIT(ch), base + A733_PWM_PCGR);

	clock = FIELD_PREP(A733_PWM_SOURCE, cfg.source) |
		FIELD_PREP(A733_PWM_DIV, cfg.div);
	if ((pair & A733_PWM_PAIR_MASK) != clock) {
		if (running)
			writel(outputs & ~BIT(ch), base + A733_PWM_PER);
		writel((pair & ~A733_PWM_PAIR_MASK) | clock, base + A733_PWM_PCCR(ch));
	}

	control = FIELD_PREP(A733_PWM_PRESCALE, cfg.prescale - 1);
	if (state->polarity == PWM_POLARITY_NORMAL)
		control |= A733_PWM_ACTIVE_HIGH;

	period = FIELD_PREP(A733_PWM_PERIOD, cfg.period - 1) |
		 FIELD_PREP(A733_PWM_ACTIVE, cfg.active);
	writel(control, base + A733_PWM_PCR(ch));
	writel(period, base + A733_PWM_PPR(ch));
	writel(outputs | BIT(ch), base + A733_PWM_PER);

	return 0;
}

static int a733_pwm_apply(struct pwm_chip *chip, struct pwm_device *channel,
			  const struct pwm_state *state)
{
	struct a733_pwm *pwm = container_of(chip, struct a733_pwm, chip);
	int ret;

	mutex_lock(&pwm->lock);
	ret = a733_pwm_apply_locked(pwm, channel->hwpwm, state);
	mutex_unlock(&pwm->lock);

	return ret;
}

static int a733_pwm_get_state(struct pwm_chip *chip, struct pwm_device *channel,
			      struct pwm_state *state)
{
	struct a733_pwm *pwm = container_of(chip, struct a733_pwm, chip);
	unsigned int ch = channel->hwpwm;
	struct a733_pwm_config cfg;
	unsigned long rate;
	u32 control, gates;

	mutex_lock(&pwm->lock);
	control = readl(pwm->base + A733_PWM_PCR(ch));
	gates = readl(pwm->base + A733_PWM_PCGR);
	state->enabled = gates & readl(pwm->base + A733_PWM_PER) & BIT(ch);
	a733_pwm_read_config(readl(pwm->base + A733_PWM_PCCR(ch)), control,
			     readl(pwm->base + A733_PWM_PPR(ch)), &cfg);
	rate = a733_pwm_rate(pwm, &cfg);
	mutex_unlock(&pwm->lock);

	if (a733_pwm_bypass_active(gates, ch) ||
	    (state->enabled && (!rate || (control & A733_PWM_PULSE_MODE))))
		return -EOPNOTSUPP;

	state->period = rate ? a733_pwm_ticks_to_ns(rate, &cfg, cfg.period) : 0;
	state->duty_cycle = rate ? a733_pwm_ticks_to_ns(rate, &cfg,
						min(cfg.active, cfg.period)) : 0;
	state->polarity = control & A733_PWM_ACTIVE_HIGH ?
			  PWM_POLARITY_NORMAL : PWM_POLARITY_INVERSED;

	return 0;
}

static const struct pwm_ops a733_pwm_ops = {
	.apply = a733_pwm_apply,
	.get_state = a733_pwm_get_state,
	.owner = THIS_MODULE,
};

static void a733_pwm_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int a733_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *reset;
	struct a733_pwm *pwm;
	struct clk *bus;
	unsigned int i;
	int ret;

	pwm = devm_kzalloc(dev, sizeof(*pwm), GFP_KERNEL);
	if (!pwm)
		return -ENOMEM;

	pwm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pwm->base))
		return PTR_ERR(pwm->base);

	bus = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(bus))
		return dev_err_probe(dev, PTR_ERR(bus), "cannot enable bus clock\n");

	for (i = 0; i < ARRAY_SIZE(a733_pwm_sources); i++) {
		pwm->source[i] = devm_clk_get_enabled(dev, a733_pwm_sources[i]);
		if (IS_ERR(pwm->source[i]))
			return dev_err_probe(dev, PTR_ERR(pwm->source[i]),
					     "cannot enable %s clock\n", a733_pwm_sources[i]);
	}

	reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "cannot get reset\n");

	ret = reset_control_deassert(reset);
	if (ret)
		return dev_err_probe(dev, ret, "cannot deassert reset\n");

	ret = devm_add_action_or_reset(dev, a733_pwm_assert_reset, reset);
	if (ret)
		return ret;

	mutex_init(&pwm->lock);
	pwm->chip.dev = dev;
	pwm->chip.ops = &a733_pwm_ops;
	pwm->chip.base = -1;
	pwm->chip.npwm = A733_PWM_CHANNELS;
	pwm->chip.of_xlate = of_pwm_xlate_with_flags;
	pwm->chip.of_pwm_n_cells = 3;

	return devm_pwmchip_add(dev, &pwm->chip);
}

static const struct of_device_id a733_pwm_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, a733_pwm_of_match);

static struct platform_driver a733_pwm_driver = {
	.probe = a733_pwm_probe,
	.driver = {
		.name = "sun60i-a733-pwm",
		.of_match_table = a733_pwm_of_match,
	},
};
module_platform_driver(a733_pwm_driver);

MODULE_DESCRIPTION("Allwinner A733 main-domain PWM controller");
MODULE_LICENSE("GPL");
