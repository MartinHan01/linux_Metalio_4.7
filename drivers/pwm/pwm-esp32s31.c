// SPDX-License-Identifier: GPL-2.0
/*
 * ESP32-S31 LEDC PWM controller driver
 *
 * The LEDC block has 4 timers and 8 channels.  This driver maps each channel
 * to a fixed timer (channel % 4) and exposes the standard Linux PWM API.
 * Channels sharing a timer must use the same period.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>

#define LEDC_MAX_CHANNELS		8
#define LEDC_MAX_TIMERS			4

#define LEDC_CH_CONF0(ch)		((ch) * 0x14 + 0x00)
#define LEDC_CH_HPOINT(ch)		((ch) * 0x14 + 0x04)
#define LEDC_CH_DUTY(ch)		((ch) * 0x14 + 0x08)
#define LEDC_CH_CONF1(ch)		((ch) * 0x14 + 0x0c)
#define LEDC_CH_DUTY_R(ch)		((ch) * 0x14 + 0x10)

#define LEDC_TIMER_CONF(t)		(0xa0 + (t) * 8)
#define LEDC_TIMER_VALUE(t)		(0xa4 + (t) * 8)

#define LEDC_CONF_REG			0x170
#define LEDC_CH_POWER_UP_REG		0x174
#define LEDC_TIMER_POWER_UP_REG		0x178

#define LEDC_CH_TIMER_SEL_MASK		GENMASK(1, 0)
#define LEDC_CH_SIG_OUT_EN		BIT(2)
#define LEDC_CH_IDLE_LV			BIT(3)
#define LEDC_CH_PARA_UP			BIT(4)
#define LEDC_CH_DUTY_START		BIT(31)

#define LEDC_TIMER_DUTY_RES_MASK	GENMASK(4, 0)
#define LEDC_TIMER_CLK_DIV_MASK		GENMASK(22, 5)
#define LEDC_TIMER_PAUSE		BIT(23)
#define LEDC_TIMER_RST			BIT(24)
#define LEDC_TIMER_PARA_UP		BIT(26)

#define LEDC_CLK_EN			BIT(31)

#define LEDC_DUTY_FRAC_BITS		4
#define LEDC_DIV_FRAC_BITS		8

struct esp32s31_ledc {
	void __iomem *base;
	unsigned long clk_rate;
	struct mutex lock;
	struct pwm_state state[LEDC_MAX_CHANNELS];
};

static inline u32 ledc_read(struct esp32s31_ledc *priv, u32 off)
{
	return readl(priv->base + off);
}

static inline void ledc_write(struct esp32s31_ledc *priv, u32 off, u32 val)
{
	writel(val, priv->base + off);
}

static inline void ledc_update_bits(struct esp32s31_ledc *priv, u32 off,
				    u32 mask, u32 val)
{
	u32 tmp = ledc_read(priv, off);

	tmp &= ~mask;
	tmp |= val & mask;
	ledc_write(priv, off, tmp);
}

/*
 * Pick the highest duty resolution (1..20 bits) whose Q8.8 clock divider
 * stays in the hardware range [1.0, 1024.0).
 */
static int ledc_calc_timing(unsigned long clk_rate, u64 period_ns,
			    u32 *res, u32 *div_q8, u32 *max_duty)
{
	u32 r;

	if (!clk_rate || !period_ns)
		return -EINVAL;

	for (r = 20; r >= 1; r--) {
		u64 max = 1ULL << r;
		u64 num = (u64)clk_rate * period_ns;
		u64 div;

		div = mul_u64_u64_div_u64(num, 1ULL << LEDC_DIV_FRAC_BITS,
					  (u64)NSEC_PER_SEC * max);
		if (div < (1ULL << LEDC_DIV_FRAC_BITS))
			continue;
		if (div > 0x3ffff)
			continue;

		*res = r;
		*div_q8 = div;
		*max_duty = max;
		return 0;
	}

	return -EINVAL;
}

static void ledc_hw_disable_channel(struct esp32s31_ledc *priv, unsigned int ch)
{
	u32 conf0;

	ledc_write(priv, LEDC_CH_DUTY(ch), 0);
	conf0 = ledc_read(priv, LEDC_CH_CONF0(ch));
	conf0 &= ~(LEDC_CH_SIG_OUT_EN | LEDC_CH_IDLE_LV);
	ledc_write(priv, LEDC_CH_CONF0(ch), conf0);
	ledc_write(priv, LEDC_CH_CONF0(ch), conf0 | LEDC_CH_PARA_UP);
}

static int esp32s31_ledc_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			       const struct pwm_state *state)
{
	struct esp32s31_ledc *priv = pwmchip_get_drvdata(chip);
	unsigned int ch = pwm->hwpwm;
	unsigned int timer = ch % LEDC_MAX_TIMERS;
	u32 res, div_q8, max_duty, duty_counts;
	u32 timer_conf, conf0;
	u64 period_ns = state->period;
	u64 duty_ns = state->duty_cycle;
	int ret = 0;

	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;
	if (state->enabled && !period_ns)
		return -EINVAL;

	mutex_lock(&priv->lock);

	if (!state->enabled || !period_ns || !duty_ns) {
		ledc_hw_disable_channel(priv, ch);
		priv->state[ch] = *state;
		if (!state->enabled || !duty_ns)
			priv->state[ch].duty_cycle = 0;
		goto out;
	}

	if (duty_ns > period_ns)
		duty_ns = period_ns;

	ret = ledc_calc_timing(priv->clk_rate, period_ns, &res, &div_q8,
			       &max_duty);
	if (ret)
		goto out;

	duty_counts = DIV_ROUND_CLOSEST_ULL(duty_ns * max_duty, period_ns);
	if (duty_counts > max_duty)
		duty_counts = max_duty;

	/* Power up the timer and channel. */
	ledc_update_bits(priv, LEDC_TIMER_POWER_UP_REG, BIT(timer), BIT(timer));
	ledc_update_bits(priv, LEDC_CH_POWER_UP_REG, BIT(ch), BIT(ch));

	/* Program timer: resolution, fractional divider, no pause, reset pulse. */
	timer_conf = FIELD_PREP(LEDC_TIMER_DUTY_RES_MASK, res) |
		     FIELD_PREP(LEDC_TIMER_CLK_DIV_MASK, div_q8);
	ledc_write(priv, LEDC_TIMER_CONF(timer), timer_conf);
	ledc_write(priv, LEDC_TIMER_CONF(timer), timer_conf | LEDC_TIMER_PARA_UP);
	ledc_write(priv, LEDC_TIMER_CONF(timer), timer_conf | LEDC_TIMER_RST);
	ledc_write(priv, LEDC_TIMER_CONF(timer), timer_conf);

	/* Program channel: hpoint 0, duty, duty_start, timer select, output on. */
	ledc_write(priv, LEDC_CH_HPOINT(ch), 0);
	ledc_write(priv, LEDC_CH_DUTY(ch),
		   duty_counts << LEDC_DUTY_FRAC_BITS);
	ledc_write(priv, LEDC_CH_CONF1(ch), LEDC_CH_DUTY_START);
	conf0 = FIELD_PREP(LEDC_CH_TIMER_SEL_MASK, timer) |
		LEDC_CH_SIG_OUT_EN;
	ledc_write(priv, LEDC_CH_CONF0(ch), conf0);
	ledc_write(priv, LEDC_CH_CONF0(ch), conf0 | LEDC_CH_PARA_UP);

	priv->state[ch] = *state;
	priv->state[ch].duty_cycle = duty_ns;

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int esp32s31_ledc_get_state(struct pwm_chip *chip,
				   struct pwm_device *pwm,
				   struct pwm_state *state)
{
	struct esp32s31_ledc *priv = pwmchip_get_drvdata(chip);

	mutex_lock(&priv->lock);
	*state = priv->state[pwm->hwpwm];
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct pwm_ops esp32s31_ledc_ops = {
	.apply = esp32s31_ledc_apply,
	.get_state = esp32s31_ledc_get_state,
};

static int esp32s31_ledc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwm_chip *chip;
	struct esp32s31_ledc *priv;
	struct clk *core_clk, *apb_clk;
	struct reset_control *rst;
	unsigned int i;
	int ret;

	chip = devm_pwmchip_alloc(dev, LEDC_MAX_CHANNELS, sizeof(*priv));
	if (IS_ERR(chip))
		return dev_err_probe(dev, PTR_ERR(chip), "failed to alloc pwmchip\n");

	priv = pwmchip_get_drvdata(chip);
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return dev_err_probe(dev, PTR_ERR(priv->base), "failed to map registers\n");

	apb_clk = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(apb_clk))
		return dev_err_probe(dev, PTR_ERR(apb_clk), "failed to get apb clock\n");

	core_clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(core_clk))
		return dev_err_probe(dev, PTR_ERR(core_clk), "failed to get core clock\n");

	rst = devm_reset_control_get_optional_exclusive(dev, "ledc");
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");
	if (rst) {
		reset_control_assert(rst);
		udelay(10);
		reset_control_deassert(rst);
	}

	priv->clk_rate = clk_get_rate(core_clk);
	if (!priv->clk_rate)
		return dev_err_probe(dev, -EINVAL, "core clock rate is zero\n");

	mutex_init(&priv->lock);

	/* Keep the LEDC register clock gate open. */
	ledc_update_bits(priv, LEDC_CONF_REG, LEDC_CLK_EN, LEDC_CLK_EN);

	for (i = 0; i < LEDC_MAX_CHANNELS; i++) {
		priv->state[i].period = 50000;
		priv->state[i].duty_cycle = 0;
		priv->state[i].polarity = PWM_POLARITY_NORMAL;
		priv->state[i].enabled = false;
	}

	chip->ops = &esp32s31_ledc_ops;
	chip->atomic = false;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add pwmchip\n");

	dev_info(dev, "ESP32-S31 LEDC PWM registered, clk=%lu Hz\n",
		 priv->clk_rate);

	return 0;
}

static const struct of_device_id esp32s31_ledc_of_match[] = {
	{ .compatible = "esp,esp32s31-ledc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp32s31_ledc_of_match);

static struct platform_driver esp32s31_ledc_driver = {
	.probe = esp32s31_ledc_probe,
	.driver = {
		.name = "esp32s31-ledc",
		.of_match_table = esp32s31_ledc_of_match,
	},
};
module_platform_driver(esp32s31_ledc_driver);

MODULE_DESCRIPTION("ESP32-S31 LEDC PWM driver");
MODULE_LICENSE("GPL");
