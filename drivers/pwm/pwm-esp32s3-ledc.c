// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S3 LEDC: 8 channels on 4 timers, channels with the same period share
 * one. An "esp,esp32s3-ledc-output" child routes channel N to a pin with its
 * pinctrl-0 (GPIO matrix signal 73 + N).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>

#define LEDC_CHANNELS		8
#define LEDC_TIMERS		4

#define LEDC_CH_CONF0(ch)	((ch) * 0x14 + 0x00)
#define LEDC_CH_HPOINT(ch)	((ch) * 0x14 + 0x04)
#define LEDC_CH_DUTY(ch)	((ch) * 0x14 + 0x08)
#define LEDC_CH_CONF1(ch)	((ch) * 0x14 + 0x0c)
#define LEDC_TIMER_CONF(t)	(0xa0 + (t) * 8)
#define LEDC_INT_ENA		0xc8
#define LEDC_INT_CLR		0xcc
#define LEDC_CONF		0xd0

#define LEDC_CONF0_TIMER_SEL	GENMASK(1, 0)
#define LEDC_CONF0_SIG_OUT_EN	BIT(2)
#define LEDC_CONF0_IDLE_LV	BIT(3)
#define LEDC_CONF0_PARA_UP	BIT(4)

#define LEDC_DUTY_SHIFT		4

#define LEDC_CONF1_DUTY_SCALE	GENMASK(9, 0)
#define LEDC_CONF1_DUTY_CYCLE	GENMASK(19, 10)
#define LEDC_CONF1_DUTY_NUM	GENMASK(29, 20)
#define LEDC_CONF1_DUTY_INC	BIT(30)
#define LEDC_CONF1_DUTY_START	BIT(31)

#define LEDC_TIMER_DUTY_RES	GENMASK(3, 0)
#define LEDC_TIMER_CLK_DIV	GENMASK(21, 4)
#define LEDC_TIMER_RST		BIT(23)
#define LEDC_TIMER_PARA_UP	BIT(25)

#define LEDC_CONF_APB_CLK_SEL	GENMASK(1, 0)
#define LEDC_CONF_CLK_EN	BIT(31)

#define LEDC_RES_MAX		14
#define LEDC_DIV_ONE		256
#define LEDC_DIV_MAX		FIELD_MAX(LEDC_TIMER_CLK_DIV)

struct esp32s3_ledc_timer {
	unsigned int users;
	u32 res;
	u32 div;
};

struct esp32s3_ledc {
	void __iomem *base;
	unsigned long rate;
	struct esp32s3_ledc_timer timer[LEDC_TIMERS];
	s8 ch_timer[LEDC_CHANNELS];
};

static inline struct esp32s3_ledc *to_ledc(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static int esp32s3_ledc_calc(struct esp32s3_ledc *ledc, u64 period_ns,
			     u32 *res, u32 *div)
{
	u64 ticks, d;

	period_ns = min_t(u64, period_ns, NSEC_PER_SEC);
	ticks = mul_u64_u32_div(period_ns, ledc->rate, NSEC_PER_SEC);
	if (ticks < 2)
		return -EINVAL;

	*res = min_t(u32, ilog2(ticks), LEDC_RES_MAX);
	d = mul_u64_u64_div_u64(period_ns, (u64)ledc->rate * LEDC_DIV_ONE,
				(u64)NSEC_PER_SEC << *res);
	*div = clamp_t(u64, d, LEDC_DIV_ONE, LEDC_DIV_MAX);
	return 0;
}

static void esp32s3_ledc_timer_write(struct esp32s3_ledc *ledc, unsigned int t,
				     u32 res, u32 div, bool start)
{
	u32 v = FIELD_PREP(LEDC_TIMER_DUTY_RES, res) |
		FIELD_PREP(LEDC_TIMER_CLK_DIV, div);

	if (start)
		writel(v | LEDC_TIMER_RST | LEDC_TIMER_PARA_UP,
		       ledc->base + LEDC_TIMER_CONF(t));
	writel(v | LEDC_TIMER_PARA_UP, ledc->base + LEDC_TIMER_CONF(t));
}

static void esp32s3_ledc_timer_put(struct esp32s3_ledc *ledc, unsigned int ch)
{
	int t = ledc->ch_timer[ch];

	if (t < 0)
		return;
	/* never reset it: a channel's update latches on its timer's overflow */
	ledc->ch_timer[ch] = -1;
	ledc->timer[t].users--;
}

static int esp32s3_ledc_timer_get(struct esp32s3_ledc *ledc, unsigned int ch,
				  u32 res, u32 div)
{
	struct esp32s3_ledc_timer *timer = ledc->timer;
	int cur = ledc->ch_timer[ch];
	int t;

	for (t = 0; t < LEDC_TIMERS; t++)
		if (timer[t].users && timer[t].res == res && timer[t].div == div)
			goto found;

	if (cur >= 0 && timer[cur].users == 1) {
		esp32s3_ledc_timer_write(ledc, cur, res, div, false);
		timer[cur].res = res;
		timer[cur].div = div;
		return cur;
	}

	for (t = 0; t < LEDC_TIMERS; t++)
		if (!timer[t].users)
			break;
	if (t == LEDC_TIMERS)
		return -EBUSY;
	esp32s3_ledc_timer_write(ledc, t, res, div, true);
	timer[t].res = res;
	timer[t].div = div;

found:
	if (t != cur) {
		esp32s3_ledc_timer_put(ledc, ch);
		timer[t].users++;
		ledc->ch_timer[ch] = t;
	}
	return t;
}

static int esp32s3_ledc_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			      const struct pwm_state *state)
{
	struct esp32s3_ledc *ledc = to_ledc(chip);
	unsigned int ch = pwm->hwpwm;
	u32 res, div, conf0;
	u64 duty;
	int t, ret;

	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;

	if (!state->enabled) {
		writel(LEDC_CONF0_PARA_UP, ledc->base + LEDC_CH_CONF0(ch));
		esp32s3_ledc_timer_put(ledc, ch);
		return 0;
	}

	ret = esp32s3_ledc_calc(ledc, state->period, &res, &div);
	if (ret)
		return ret;

	t = esp32s3_ledc_timer_get(ledc, ch, res, div);
	if (t < 0)
		return t;

	duty = mul_u64_u64_div_u64(min(state->duty_cycle, state->period),
				   (u64)ledc->rate * LEDC_DIV_ONE,
				   (u64)NSEC_PER_SEC * div);
	duty = min_t(u64, duty, BIT(res));

	writel(0, ledc->base + LEDC_CH_HPOINT(ch));
	writel(duty << LEDC_DUTY_SHIFT, ledc->base + LEDC_CH_DUTY(ch));
	writel(LEDC_CONF1_DUTY_START | LEDC_CONF1_DUTY_INC |
	       FIELD_PREP(LEDC_CONF1_DUTY_NUM, 1) |
	       FIELD_PREP(LEDC_CONF1_DUTY_CYCLE, 1),
	       ledc->base + LEDC_CH_CONF1(ch));
	conf0 = FIELD_PREP(LEDC_CONF0_TIMER_SEL, t) | LEDC_CONF0_PARA_UP;
	/* full on is the idle level, 2^res may not fit the counter */
	conf0 |= duty == BIT(res) ? LEDC_CONF0_IDLE_LV : LEDC_CONF0_SIG_OUT_EN;
	writel(conf0, ledc->base + LEDC_CH_CONF0(ch));
	return 0;
}

static int esp32s3_ledc_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
				  struct pwm_state *state)
{
	struct esp32s3_ledc *ledc = to_ledc(chip);
	unsigned int ch = pwm->hwpwm;
	u32 conf0, tconf, res, div, duty;
	u64 den = (u64)ledc->rate * LEDC_DIV_ONE;

	conf0 = readl(ledc->base + LEDC_CH_CONF0(ch));
	tconf = readl(ledc->base + LEDC_TIMER_CONF(FIELD_GET(LEDC_CONF0_TIMER_SEL, conf0)));
	res = FIELD_GET(LEDC_TIMER_DUTY_RES, tconf);
	div = FIELD_GET(LEDC_TIMER_CLK_DIV, tconf);
	duty = readl(ledc->base + LEDC_CH_DUTY(ch)) >> LEDC_DUTY_SHIFT;

	state->polarity = PWM_POLARITY_NORMAL;
	state->enabled = !!(conf0 & (LEDC_CONF0_SIG_OUT_EN | LEDC_CONF0_IDLE_LV));
	if (!state->enabled || !div || tconf & LEDC_TIMER_RST) {
		state->enabled = false;
		state->period = 0;
		state->duty_cycle = 0;
		return 0;
	}
	state->period = DIV64_U64_ROUND_UP(((u64)div << res) * NSEC_PER_SEC, den);
	state->duty_cycle = DIV64_U64_ROUND_UP((u64)duty * div * NSEC_PER_SEC, den);
	return 0;
}

static const struct pwm_ops esp32s3_ledc_ops = {
	.apply = esp32s3_ledc_apply,
	.get_state = esp32s3_ledc_get_state,
};

static int esp32s3_ledc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct esp32s3_ledc *ledc;
	struct pwm_chip *chip;
	struct clk *clk;
	unsigned int i;
	int ret;

	chip = devm_pwmchip_alloc(dev, LEDC_CHANNELS, sizeof(*ledc));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	ledc = to_ledc(chip);

	ledc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ledc->base))
		return PTR_ERR(ledc->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");
	ledc->rate = clk_get_rate(clk);
	if (!ledc->rate)
		return -EINVAL;

	rst = devm_reset_control_get_optional_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "no reset\n");

	/* clock source first, nothing latches without one */
	writel(LEDC_CONF_CLK_EN | FIELD_PREP(LEDC_CONF_APB_CLK_SEL, 1),
	       ledc->base + LEDC_CONF);
	writel(0, ledc->base + LEDC_INT_ENA);
	writel(~0U, ledc->base + LEDC_INT_CLR);
	for (i = 0; i < LEDC_CHANNELS; i++) {
		writel(LEDC_CONF0_PARA_UP, ledc->base + LEDC_CH_CONF0(i));
		ledc->ch_timer[i] = -1;
	}
	for (i = 0; i < LEDC_TIMERS; i++)
		writel(LEDC_TIMER_RST | LEDC_TIMER_PARA_UP,
		       ledc->base + LEDC_TIMER_CONF(i));

	chip->ops = &esp32s3_ledc_ops;
	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "cannot add the pwm chip\n");

	return devm_of_platform_populate(dev);
}

static const struct of_device_id esp32s3_ledc_match[] = {
	{ .compatible = "esp,esp32s3-ledc" },
	{}
};
MODULE_DEVICE_TABLE(of, esp32s3_ledc_match);

static struct platform_driver esp32s3_ledc_driver = {
	.probe = esp32s3_ledc_probe,
	.driver = {
		.name = "esp32s3-ledc",
		.of_match_table = esp32s3_ledc_match,
	},
};

/* the driver core applies pinctrl-0 when this binds */
static int esp32s3_ledc_output_probe(struct platform_device *pdev)
{
	u32 ch;
	int ret;

	ret = of_property_read_u32(pdev->dev.of_node, "reg", &ch);
	if (ret)
		return ret;
	if (ch >= LEDC_CHANNELS)
		return -EINVAL;
	return 0;
}

static const struct of_device_id esp32s3_ledc_output_match[] = {
	{ .compatible = "esp,esp32s3-ledc-output" },
	{}
};
MODULE_DEVICE_TABLE(of, esp32s3_ledc_output_match);

static struct platform_driver esp32s3_ledc_output_driver = {
	.probe = esp32s3_ledc_output_probe,
	.driver = {
		.name = "esp32s3-ledc-output",
		.of_match_table = esp32s3_ledc_output_match,
	},
};

static struct platform_driver * const esp32s3_ledc_drivers[] = {
	&esp32s3_ledc_driver,
	&esp32s3_ledc_output_driver,
};

static int __init esp32s3_ledc_init(void)
{
	return platform_register_drivers(esp32s3_ledc_drivers,
					 ARRAY_SIZE(esp32s3_ledc_drivers));
}
module_init(esp32s3_ledc_init);

static void __exit esp32s3_ledc_exit(void)
{
	platform_unregister_drivers(esp32s3_ledc_drivers,
				    ARRAY_SIZE(esp32s3_ledc_drivers));
}
module_exit(esp32s3_ledc_exit);

MODULE_DESCRIPTION("ESP32-S3 LEDC PWM driver");
MODULE_LICENSE("GPL v2");
