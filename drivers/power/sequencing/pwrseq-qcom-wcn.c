// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2024 Linaro Ltd.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/pwrseq/provider.h>
#include <linux/string.h>
#include <linux/types.h>

struct pwrseq_qcom_wcn_pdata {
	const char *const *vregs;
	size_t num_vregs;
	unsigned int pwup_delay_ms;
	unsigned int gpio_enable_delay_ms;
	const struct pwrseq_target_data **targets;
	bool has_vddio; /* separate VDD IO regulator */
	int (*match)(struct pwrseq_device *pwrseq, struct device *dev);
};

struct pwrseq_qcom_wcn_ctx {
	struct pwrseq_device *pwrseq;
	struct device *dev;
	struct device_node *of_node;
	const struct pwrseq_qcom_wcn_pdata *pdata;
	struct regulator_bulk_data *regs;
	struct regulator *vddio;
	struct gpio_desc *bt_gpio;
	struct gpio_desc *wlan_gpio;
	struct gpio_desc *xo_clk_gpio;
	struct clk *clk;
	unsigned long last_gpio_enable_jf;
	/* Optional board data, all absent on boards that do not describe it. */
	struct regulator *vddasd;	/* antenna switch, enabled with the rails */
	int (*uv)[2];			/* per-supply consumer vote, 0 = none */
	int asd_uv[2];
	struct regulator *vddipa;	/* internal PA, enabled last */
	int ipa_uv[2];
	bool sequential;		/* any vote present: enable one at a time */
	unsigned int bt_off_wlan_delay_ms;
	unsigned int wlan_off_bt_delay_ms;
	unsigned long bt_off_jf;	/* BT_EN last driven low */
	unsigned long wlan_off_jf;	/* WLAN_EN last driven low */
	bool bt_on;
	bool wlan_on;
	struct pinctrl *pinctrl;
	struct pinctrl_state *wlan_active;
	struct pinctrl_state *wlan_sleep;
};

static void pwrseq_qcom_wcn_ensure_gpio_delay(struct pwrseq_qcom_wcn_ctx *ctx)
{
	unsigned long diff_jiffies;
	unsigned int diff_msecs;

	if (!ctx->pdata->gpio_enable_delay_ms)
		return;

	diff_jiffies = jiffies - ctx->last_gpio_enable_jf;
	diff_msecs = jiffies_to_msecs(diff_jiffies);

	if (diff_msecs < ctx->pdata->gpio_enable_delay_ms)
		msleep(ctx->pdata->gpio_enable_delay_ms - diff_msecs);
}

static int pwrseq_qcom_wcn_vddio_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return regulator_enable(ctx->vddio);
}

static int pwrseq_qcom_wcn_vddio_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return regulator_disable(ctx->vddio);
}

static const struct pwrseq_unit_data pwrseq_qcom_wcn_vddio_unit_data = {
	.name = "vddio-enable",
	.enable = pwrseq_qcom_wcn_vddio_enable,
	.disable = pwrseq_qcom_wcn_vddio_disable,
};

/*
 * Vote a consumer voltage, then enable. Like the downstream CNSS driver, the
 * vote exists only while the rail is enabled by this device and is released
 * after disable, so shared parent rails are not given a permanent floor.
 */
static int pwrseq_qcom_wcn_vreg_on(struct device *dev, struct regulator *reg,
				   const char *name, const int uv[2])
{
	int ret;

	if (uv[1]) {
		ret = regulator_set_voltage(reg, uv[0], uv[1]);
		if (ret) {
			dev_err(dev, "%s: %d-%d uV vote failed: %d\n",
				name, uv[0], uv[1], ret);
			return ret;
		}
	}

	ret = regulator_enable(reg);
	if (ret) {
		dev_err(dev, "%s: enable failed: %d\n", name, ret);
		if (uv[1])
			regulator_set_voltage(reg, 0, INT_MAX);
	}

	return ret;
}

static void pwrseq_qcom_wcn_vreg_off(struct regulator *reg, const int uv[2])
{
	regulator_disable(reg);
	if (uv[1])
		regulator_set_voltage(reg, 0, INT_MAX);
}

static int pwrseq_qcom_wcn_vregs_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	struct device *dev = ctx->dev;
	int i, ret;

	if (!ctx->sequential && !ctx->vddasd && !ctx->vddipa)
		return regulator_bulk_enable(ctx->pdata->num_vregs, ctx->regs);

	for (i = 0; i < ctx->pdata->num_vregs; i++) {
		ret = pwrseq_qcom_wcn_vreg_on(dev, ctx->regs[i].consumer,
					      ctx->regs[i].supply, ctx->uv[i]);
		if (ret)
			goto unwind;
	}

	if (ctx->vddasd) {
		ret = pwrseq_qcom_wcn_vreg_on(dev, ctx->vddasd, "vddasd",
					      ctx->asd_uv);
		if (ret)
			goto unwind;
	}

	if (ctx->vddipa) {
		ret = pwrseq_qcom_wcn_vreg_on(dev, ctx->vddipa, "vddipa",
					      ctx->ipa_uv);
		if (ret) {
			if (ctx->vddasd)
				pwrseq_qcom_wcn_vreg_off(ctx->vddasd,
							 ctx->asd_uv);
			goto unwind;
		}
	}

	return 0;

unwind:
	while (--i >= 0)
		pwrseq_qcom_wcn_vreg_off(ctx->regs[i].consumer, ctx->uv[i]);
	return ret;
}

static int pwrseq_qcom_wcn_vregs_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	int i;

	if (!ctx->sequential && !ctx->vddasd && !ctx->vddipa)
		return regulator_bulk_disable(ctx->pdata->num_vregs, ctx->regs);

	if (ctx->vddipa)
		pwrseq_qcom_wcn_vreg_off(ctx->vddipa, ctx->ipa_uv);

	if (ctx->vddasd)
		pwrseq_qcom_wcn_vreg_off(ctx->vddasd, ctx->asd_uv);

	for (i = ctx->pdata->num_vregs - 1; i >= 0; i--)
		pwrseq_qcom_wcn_vreg_off(ctx->regs[i].consumer, ctx->uv[i]);

	return 0;
}

static const struct pwrseq_unit_data pwrseq_qcom_wcn_vregs_unit_data = {
	.name = "regulators-enable",
	.enable = pwrseq_qcom_wcn_vregs_enable,
	.disable = pwrseq_qcom_wcn_vregs_disable,
};

static int pwrseq_qcom_wcn_clk_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return clk_prepare_enable(ctx->clk);
}

static int pwrseq_qcom_wcn_clk_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	clk_disable_unprepare(ctx->clk);

	return 0;
}

static const struct pwrseq_unit_data pwrseq_qcom_wcn_clk_unit_data = {
	.name = "clock-enable",
	.enable = pwrseq_qcom_wcn_clk_enable,
	.disable = pwrseq_qcom_wcn_clk_disable,
};

static const struct pwrseq_unit_data *pwrseq_qcom_wcn3990_unit_deps[] = {
	&pwrseq_qcom_wcn_vddio_unit_data,
	&pwrseq_qcom_wcn_vregs_unit_data,
	NULL,
};

static const struct pwrseq_unit_data pwrseq_qcom_wcn3990_unit_data = {
	.name = "clock-enable",
	.deps = pwrseq_qcom_wcn3990_unit_deps,
	.enable = pwrseq_qcom_wcn_clk_enable,
	.disable = pwrseq_qcom_wcn_clk_disable,
};

static const struct pwrseq_unit_data *pwrseq_qcom_wcn_unit_deps[] = {
	&pwrseq_qcom_wcn_vregs_unit_data,
	&pwrseq_qcom_wcn_clk_unit_data,
	NULL
};

static int pwrseq_qcom_wcn6855_clk_assert(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	if (!ctx->xo_clk_gpio)
		return 0;

	msleep(1);

	gpiod_set_value_cansleep(ctx->xo_clk_gpio, 1);
	usleep_range(100, 200);

	return 0;
}

static const struct pwrseq_unit_data pwrseq_qcom_wcn6855_xo_clk_assert = {
	.name = "xo-clk-assert",
	.enable = pwrseq_qcom_wcn6855_clk_assert,
};

static const struct pwrseq_unit_data *pwrseq_qcom_wcn6855_unit_deps[] = {
	&pwrseq_qcom_wcn_vregs_unit_data,
	&pwrseq_qcom_wcn_clk_unit_data,
	&pwrseq_qcom_wcn6855_xo_clk_assert,
	NULL
};

static int pwrseq_qcom_wcn_bt_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	pwrseq_qcom_wcn_ensure_gpio_delay(ctx);

	/*
	 * Downstream btpower waits for the PMU AON output to discharge before
	 * raising BT_EN while WLAN is off (100 ms, 500 ms when cold). Measure
	 * from the later of the two enables going low; probe counts for both.
	 */
	if (ctx->wlan_off_bt_delay_ms && !ctx->wlan_on) {
		unsigned long off = time_after(ctx->wlan_off_jf, ctx->bt_off_jf) ?
				    ctx->wlan_off_jf : ctx->bt_off_jf;
		unsigned int since = jiffies_to_msecs(jiffies - off);

		if (since < ctx->wlan_off_bt_delay_ms)
			msleep(ctx->wlan_off_bt_delay_ms - since);
	}

	gpiod_set_value_cansleep(ctx->bt_gpio, 1);
	ctx->last_gpio_enable_jf = jiffies;
	ctx->bt_on = true;

	return 0;
}

static int pwrseq_qcom_wcn_bt_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	gpiod_set_value_cansleep(ctx->bt_gpio, 0);
	ctx->bt_off_jf = jiffies;
	ctx->bt_on = false;

	return 0;
}

static bool pwrseq_qcom_wcn_bt_is_controllable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	/*
	 * The Bluetooth enable is driven through the BT_EN GPIO. When it is not
	 * wired up (e.g. hardwired to an always-on pull-up), the enable/disable
	 * callbacks are no-ops, so the host cannot gate the Bluetooth function
	 * on its own.
	 */
	return !!ctx->bt_gpio;
}

static const struct pwrseq_unit_data pwrseq_qcom_wcn_bt_unit_data = {
	.name = "bluetooth-enable",
	.deps = pwrseq_qcom_wcn_unit_deps,
	.enable = pwrseq_qcom_wcn_bt_enable,
	.disable = pwrseq_qcom_wcn_bt_disable,
};

static const struct pwrseq_unit_data pwrseq_qcom_wcn6855_bt_unit_data = {
	.name = "bluetooth-enable",
	.deps = pwrseq_qcom_wcn6855_unit_deps,
	.enable = pwrseq_qcom_wcn_bt_enable,
	.disable = pwrseq_qcom_wcn_bt_disable,
};

static int pwrseq_qcom_wcn_wlan_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	pwrseq_qcom_wcn_ensure_gpio_delay(ctx);

	/*
	 * Downstream waits after BT_EN went low before raising WLAN_EN, so
	 * the shared PMU has settled. Probe drives BT_EN low, so it counts.
	 */
	if (ctx->bt_off_wlan_delay_ms && ctx->bt_gpio && !ctx->bt_on) {
		unsigned int since = jiffies_to_msecs(jiffies - ctx->bt_off_jf);

		if (since < ctx->bt_off_wlan_delay_ms)
			msleep(ctx->bt_off_wlan_delay_ms - since);
	}

	if (ctx->wlan_active) {
		int ret = pinctrl_select_state(ctx->pinctrl, ctx->wlan_active);

		if (ret)
			return ret;
	}

	gpiod_set_value_cansleep(ctx->wlan_gpio, 1);
	ctx->last_gpio_enable_jf = jiffies;
	ctx->wlan_on = true;

	return 0;
}

static int pwrseq_qcom_wcn_wlan_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	gpiod_set_value_cansleep(ctx->wlan_gpio, 0);
	ctx->wlan_off_jf = jiffies;
	ctx->wlan_on = false;
	if (ctx->wlan_sleep)
		pinctrl_select_state(ctx->pinctrl, ctx->wlan_sleep);

	return 0;
}

static bool pwrseq_qcom_wcn_wlan_is_controllable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	/*
	 * The WLAN enable is driven through the WLAN_EN GPIO. When it is not
	 * wired up (e.g. hardwired to an always-on pull-up), the enable/disable
	 * callbacks are no-ops, so the host cannot gate the WLAN function on
	 * its own.
	 */
	return !!ctx->wlan_gpio;
}

static const struct pwrseq_unit_data pwrseq_qcom_wcn_wlan_unit_data = {
	.name = "wlan-enable",
	.deps = pwrseq_qcom_wcn_unit_deps,
	.enable = pwrseq_qcom_wcn_wlan_enable,
	.disable = pwrseq_qcom_wcn_wlan_disable,
};

static const struct pwrseq_unit_data pwrseq_qcom_wcn6855_wlan_unit_data = {
	.name = "wlan-enable",
	.deps = pwrseq_qcom_wcn6855_unit_deps,
	.enable = pwrseq_qcom_wcn_wlan_enable,
	.disable = pwrseq_qcom_wcn_wlan_disable,
};

static int pwrseq_qcom_wcn_pwup_delay(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	if (ctx->pdata->pwup_delay_ms)
		msleep(ctx->pdata->pwup_delay_ms);

	return 0;
}

static int pwrseq_qcom_wcn6855_xo_clk_deassert(struct pwrseq_device *pwrseq)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	if (ctx->xo_clk_gpio) {
		/*
		 * Downstream holds XO 2-5 ms after WLAN_EN and 4-6 ms after
		 * BT_EN; boards that describe the downstream timing get 4-5 ms,
		 * which meets both.
		 */
		if (ctx->bt_off_wlan_delay_ms || ctx->wlan_off_bt_delay_ms)
			usleep_range(4000, 5000);
		else
			usleep_range(2000, 5000);
		gpiod_set_value_cansleep(ctx->xo_clk_gpio, 0);
	}

	return pwrseq_qcom_wcn_pwup_delay(pwrseq);
}

static const struct pwrseq_target_data pwrseq_qcom_wcn_bt_target_data = {
	.name = "bluetooth",
	.unit = &pwrseq_qcom_wcn_bt_unit_data,
	.post_enable = pwrseq_qcom_wcn_pwup_delay,
	.is_controllable = pwrseq_qcom_wcn_bt_is_controllable,
};

static const struct pwrseq_target_data pwrseq_qcom_wcn_wlan_target_data = {
	.name = "wlan",
	.unit = &pwrseq_qcom_wcn_wlan_unit_data,
	.post_enable = pwrseq_qcom_wcn_pwup_delay,
	.is_controllable = pwrseq_qcom_wcn_wlan_is_controllable,
};

/* There are no separate BT and WLAN enablement pins */
static const struct pwrseq_target_data pwrseq_qcom_wcn3990_bt_target_data = {
	.name = "bluetooth",
	.unit = &pwrseq_qcom_wcn3990_unit_data,
};

static const struct pwrseq_target_data pwrseq_qcom_wcn3990_wlan_target_data = {
	.name = "wlan",
	.unit = &pwrseq_qcom_wcn3990_unit_data,
};

static const struct pwrseq_target_data pwrseq_qcom_wcn6855_bt_target_data = {
	.name = "bluetooth",
	.unit = &pwrseq_qcom_wcn6855_bt_unit_data,
	.post_enable = pwrseq_qcom_wcn6855_xo_clk_deassert,
	.is_controllable = pwrseq_qcom_wcn_bt_is_controllable,
};

static const struct pwrseq_target_data pwrseq_qcom_wcn6855_wlan_target_data = {
	.name = "wlan",
	.unit = &pwrseq_qcom_wcn6855_wlan_unit_data,
	.post_enable = pwrseq_qcom_wcn6855_xo_clk_deassert,
	.is_controllable = pwrseq_qcom_wcn_wlan_is_controllable,
};

static const struct pwrseq_target_data *pwrseq_qcom_wcn_targets[] = {
	&pwrseq_qcom_wcn_bt_target_data,
	&pwrseq_qcom_wcn_wlan_target_data,
	NULL
};

static const struct pwrseq_target_data *pwrseq_qcom_wcn3990_targets[] = {
	&pwrseq_qcom_wcn3990_bt_target_data,
	&pwrseq_qcom_wcn3990_wlan_target_data,
	NULL
};

static const struct pwrseq_target_data *pwrseq_qcom_wcn6855_targets[] = {
	&pwrseq_qcom_wcn6855_bt_target_data,
	&pwrseq_qcom_wcn6855_wlan_target_data,
	NULL
};

static const char *const pwrseq_qca6390_vregs[] = {
	"vddio",
	"vddaon",
	"vddpmu",
	"vddrfa0p95",
	"vddrfa1p3",
	"vddrfa1p9",
	"vddpcie1p3",
	"vddpcie1p9",
};

static const struct pwrseq_qcom_wcn_pdata pwrseq_qca6390_of_data = {
	.vregs = pwrseq_qca6390_vregs,
	.num_vregs = ARRAY_SIZE(pwrseq_qca6390_vregs),
	.pwup_delay_ms = 60,
	.gpio_enable_delay_ms = 100,
	.targets = pwrseq_qcom_wcn_targets,
};

static const char *const pwrseq_wcn3990_vregs[] = {
	/* vddio is handled separately */
	"vddxo",
	"vddrf",
	"vddch0",
	"vddch1",
};

static int pwrseq_qcom_wcn3990_match(struct pwrseq_device *pwrseq,
				     struct device *dev);

static const struct pwrseq_qcom_wcn_pdata pwrseq_wcn3990_of_data = {
	.vregs = pwrseq_wcn3990_vregs,
	.num_vregs = ARRAY_SIZE(pwrseq_wcn3990_vregs),
	.pwup_delay_ms = 50,
	.targets = pwrseq_qcom_wcn3990_targets,
	.has_vddio = true,
	.match = pwrseq_qcom_wcn3990_match,
};

static const char *const pwrseq_wcn6750_vregs[] = {
	"vddaon",
	"vddasd",
	"vddpmu",
	"vddrfa0p8",
	"vddrfa1p2",
	"vddrfa1p7",
	"vddrfa2p2",
};

static const struct pwrseq_qcom_wcn_pdata pwrseq_wcn6750_of_data = {
	.vregs = pwrseq_wcn6750_vregs,
	.num_vregs = ARRAY_SIZE(pwrseq_wcn6750_vregs),
	.pwup_delay_ms = 50,
	.gpio_enable_delay_ms = 5,
	.targets = pwrseq_qcom_wcn_targets,
};

static const char *const pwrseq_wcn6855_vregs[] = {
	"vddio",
	"vddaon",
	"vddpmu",
	"vddpmumx",
	"vddpmucx",
	"vddrfa0p95",
	"vddrfa1p3",
	"vddrfa1p9",
	"vddpcie1p3",
	"vddpcie1p9",
};

static const struct pwrseq_qcom_wcn_pdata pwrseq_wcn6855_of_data = {
	.vregs = pwrseq_wcn6855_vregs,
	.num_vregs = ARRAY_SIZE(pwrseq_wcn6855_vregs),
	.pwup_delay_ms = 50,
	.gpio_enable_delay_ms = 5,
	.targets = pwrseq_qcom_wcn6855_targets,
};

static const char *const pwrseq_wcn7850_vregs[] = {
	"vdd",
	"vddio",
	"vddio1p2",
	"vddaon",
	"vdddig",
	"vddrfa1p2",
	"vddrfa1p8",
};

static const struct pwrseq_qcom_wcn_pdata pwrseq_wcn7850_of_data = {
	.vregs = pwrseq_wcn7850_vregs,
	.num_vregs = ARRAY_SIZE(pwrseq_wcn7850_vregs),
	.pwup_delay_ms = 100,
	.targets = pwrseq_qcom_wcn_targets,
};

static int pwrseq_qcom_wcn_match_regulator(struct pwrseq_device *pwrseq,
					   struct device *dev,
					   const char *name)
{
	struct pwrseq_qcom_wcn_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	struct device_node *dev_node = dev->of_node;

	/*
	 * The PMU supplies power to the Bluetooth and WLAN modules. both
	 * consume the PMU AON output so check the presence of the
	 * 'vddaon-supply' property and whether it leads us to the right
	 * device.
	 */
	if (!of_property_present(dev_node, name))
		return PWRSEQ_NO_MATCH;

	struct device_node *reg_node __free(device_node) =
			of_parse_phandle(dev_node, name, 0);
	if (!reg_node)
		return PWRSEQ_NO_MATCH;

	/*
	 * `reg_node` is the PMU AON regulator, its parent is the `regulators`
	 * node and finally its grandparent is the PMU device node that we're
	 * looking for.
	 */
	if (!reg_node->parent || !reg_node->parent->parent ||
	    reg_node->parent->parent != ctx->of_node)
		return PWRSEQ_NO_MATCH;

	return PWRSEQ_MATCH_OK;
}

static int pwrseq_qcom_wcn_match(struct pwrseq_device *pwrseq,
				 struct device *dev)
{
	return pwrseq_qcom_wcn_match_regulator(pwrseq, dev, "vddaon-supply");
}

static int pwrseq_qcom_wcn3990_match(struct pwrseq_device *pwrseq,
				     struct device *dev)
{
	int ret;

	/* BT device */
	ret = pwrseq_qcom_wcn_match_regulator(pwrseq, dev, "vddio-supply");
	if (ret == PWRSEQ_MATCH_OK)
		return ret;

	/* WiFi device match */
	return pwrseq_qcom_wcn_match_regulator(pwrseq, dev, "vdd-1.8-xo-supply");
}

/*
 * Optional "qcom,<supply>-microvolt = <min max>" consumer votes, taken from the
 * board's downstream power configuration. Absent: no vote, bulk enable as before.
 */
static int pwrseq_qcom_wcn_read_uv(struct device *dev, const char *supply,
				   int uv[2])
{
	char prop[48];
	u32 val[2];
	int ret;

	snprintf(prop, sizeof(prop), "qcom,%s-microvolt", supply);
	ret = device_property_read_u32_array(dev, prop, val, 2);
	if (ret == -EINVAL)
		return 0;
	if (ret)
		return dev_err_probe(dev, ret, "invalid %s\n", prop);
	if (!val[0] || val[0] > val[1] || val[1] > INT_MAX)
		return dev_err_probe(dev, -EINVAL, "invalid %s range\n", prop);

	uv[0] = val[0];
	uv[1] = val[1];
	return 1;
}

static int pwrseq_qcom_wcn_board_data(struct device *dev,
				      struct pwrseq_qcom_wcn_ctx *ctx)
{
	int i, ret;

	ctx->uv = devm_kcalloc(dev, ctx->pdata->num_vregs, sizeof(*ctx->uv),
			       GFP_KERNEL);
	if (!ctx->uv)
		return -ENOMEM;

	for (i = 0; i < ctx->pdata->num_vregs; i++) {
		ret = pwrseq_qcom_wcn_read_uv(dev, ctx->pdata->vregs[i], ctx->uv[i]);
		if (ret < 0)
			return ret;
		if (ret)
			ctx->sequential = true;
	}

	/* Optional antenna switch, unless the chip already lists it (WCN6750). */
	for (i = 0; i < ctx->pdata->num_vregs; i++)
		if (!strcmp(ctx->pdata->vregs[i], "vddasd"))
			break;
	if (i == ctx->pdata->num_vregs) {
		ctx->vddasd = devm_regulator_get_optional(dev, "vddasd");
		if (IS_ERR(ctx->vddasd)) {
			ret = PTR_ERR(ctx->vddasd);
			ctx->vddasd = NULL;
			if (ret != -ENODEV)
				return dev_err_probe(dev, ret,
						     "Failed to get VDDASD\n");
		}
		ret = pwrseq_qcom_wcn_read_uv(dev, "vddasd", ctx->asd_uv);
		if (ret < 0)
			return ret;
	}

	/* Optional supply of the internal power amplifier. */
	ctx->vddipa = devm_regulator_get_optional(dev, "vddipa");
	if (IS_ERR(ctx->vddipa)) {
		ret = PTR_ERR(ctx->vddipa);
		ctx->vddipa = NULL;
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "Failed to get VDDIPA\n");
	}
	ret = pwrseq_qcom_wcn_read_uv(dev, "vddipa", ctx->ipa_uv);
	if (ret < 0)
		return ret;

	device_property_read_u32(dev, "qcom,bt-off-wlan-delay-ms",
				 &ctx->bt_off_wlan_delay_ms);
	device_property_read_u32(dev, "qcom,wlan-off-bt-delay-ms",
				 &ctx->wlan_off_bt_delay_ms);

	ctx->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(ctx->pinctrl)) {
		ret = PTR_ERR(ctx->pinctrl);
		ctx->pinctrl = NULL;
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "Failed to get pinctrl\n");
		return 0;
	}

	ctx->wlan_active = pinctrl_lookup_state(ctx->pinctrl, "wlan-active");
	ctx->wlan_sleep = pinctrl_lookup_state(ctx->pinctrl, "wlan-sleep");
	if (IS_ERR(ctx->wlan_active) || IS_ERR(ctx->wlan_sleep)) {
		/* Both or neither: one state alone cannot be undone. */
		if (!IS_ERR(ctx->wlan_active) || !IS_ERR(ctx->wlan_sleep))
			return dev_err_probe(dev, -EINVAL,
					     "need both wlan-active and wlan-sleep\n");
		ctx->wlan_active = NULL;
		ctx->wlan_sleep = NULL;
		return 0;
	}

	return pinctrl_select_state(ctx->pinctrl, ctx->wlan_sleep);
}

static int pwrseq_qcom_wcn_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwrseq_qcom_wcn_ctx *ctx;
	struct pwrseq_config config;
	int i, ret;

	ctx = devm_kzalloc_obj(dev, *ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->of_node = dev->of_node;

	ctx->pdata = device_get_match_data(dev);
	if (!ctx->pdata)
		return dev_err_probe(dev, -ENODEV,
				     "Failed to obtain platform data\n");

	ctx->regs = devm_kzalloc_objs(dev, *ctx->regs, ctx->pdata->num_vregs);
	if (!ctx->regs)
		return -ENOMEM;

	for (i = 0; i < ctx->pdata->num_vregs; i++)
		ctx->regs[i].supply = ctx->pdata->vregs[i];

	ret = devm_regulator_bulk_get(dev, ctx->pdata->num_vregs, ctx->regs);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "Failed to get all regulators\n");

	if (ctx->pdata->has_vddio) {
		ctx->vddio = devm_regulator_get(dev, "vddio");
		if (IS_ERR(ctx->vddio))
			return dev_err_probe(dev, PTR_ERR(ctx->vddio), "Failed to get VDDIO\n");
	}

	ctx->bt_gpio = devm_gpiod_get_optional(dev, "bt-enable", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->bt_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->bt_gpio),
				     "Failed to get the Bluetooth enable GPIO\n");

	ctx->wlan_gpio = devm_gpiod_get_optional(dev, "wlan-enable",
						 GPIOD_OUT_LOW);
	if (IS_ERR(ctx->wlan_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->wlan_gpio),
				     "Failed to get the WLAN enable GPIO\n");

	ctx->xo_clk_gpio = devm_gpiod_get_optional(dev, "xo-clk",
						   GPIOD_OUT_LOW);
	if (IS_ERR(ctx->xo_clk_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->xo_clk_gpio),
				     "Failed to get the XO_CLK GPIO\n");

	/* GPIOs were requested low just above: BT and WLAN are off from here. */
	ctx->bt_off_jf = jiffies;
	ctx->wlan_off_jf = ctx->bt_off_jf;

	ret = pwrseq_qcom_wcn_board_data(dev, ctx);
	if (ret)
		return ret;

	ctx->clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(ctx->clk))
		return dev_err_probe(dev, PTR_ERR(ctx->clk),
				     "Failed to get the reference clock\n");

	memset(&config, 0, sizeof(config));

	config.parent = dev;
	config.owner = THIS_MODULE;
	config.drvdata = ctx;
	config.match = ctx->pdata->match ? : pwrseq_qcom_wcn_match;
	config.targets = ctx->pdata->targets;

	ctx->pwrseq = devm_pwrseq_device_register(dev, &config);
	if (IS_ERR(ctx->pwrseq))
		return dev_err_probe(dev, PTR_ERR(ctx->pwrseq),
				     "Failed to register the power sequencer\n");

	return 0;
}

static const struct of_device_id pwrseq_qcom_wcn_of_match[] = {
	{
		.compatible = "qcom,wcn3950-pmu",
		.data = &pwrseq_wcn3990_of_data,
	},
	{
		.compatible = "qcom,wcn3988-pmu",
		.data = &pwrseq_wcn3990_of_data,
	},
	{
		.compatible = "qcom,wcn3990-pmu",
		.data = &pwrseq_wcn3990_of_data,
	},
	{
		.compatible = "qcom,wcn3991-pmu",
		.data = &pwrseq_wcn3990_of_data,
	},
	{
		.compatible = "qcom,wcn3998-pmu",
		.data = &pwrseq_wcn3990_of_data,
	},
	{
		.compatible = "qcom,qca6390-pmu",
		.data = &pwrseq_qca6390_of_data,
	},
	{
		.compatible = "qcom,wcn6855-pmu",
		.data = &pwrseq_wcn6855_of_data,
	},
	{
		.compatible = "qcom,wcn7850-pmu",
		.data = &pwrseq_wcn7850_of_data,
	},
	{
		.compatible = "qcom,wcn6750-pmu",
		.data = &pwrseq_wcn6750_of_data,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, pwrseq_qcom_wcn_of_match);

static struct platform_driver pwrseq_qcom_wcn_driver = {
	.driver = {
		.name = "pwrseq-qcom_wcn",
		.of_match_table = pwrseq_qcom_wcn_of_match,
	},
	.probe = pwrseq_qcom_wcn_probe,
};
module_platform_driver(pwrseq_qcom_wcn_driver);

MODULE_AUTHOR("Bartosz Golaszewski <bartosz.golaszewski@linaro.org>");
MODULE_DESCRIPTION("Qualcomm WCN PMU power sequencing driver");
MODULE_LICENSE("GPL");
