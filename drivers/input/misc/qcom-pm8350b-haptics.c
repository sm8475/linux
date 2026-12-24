// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vibration motor driver of the Qualcomm PM8350B PMIC
 *
 * Register layout and sequences come from Qualcomm's qcom-hv-haptics driver:
 *	Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 *	Copyright (c) 2021-2022, Qualcomm Innovation Center, Inc.
 *
 * The motor is a linear resonant actuator. It is supplied by a boost converter
 * inside the PMIC, which the hardware switches on for as long as it plays. The
 * charger firmware can take that converter for itself; nothing is played then.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

/* Configuration block */
#define CFG_REVISION2			0x01
#define CFG_FAULT_STATUS		0x0c
#define FAULT_SHORT_CIRCUIT		BIT(2)
#define CFG_EN_CTL			0x46
#define HAPTICS_EN			BIT(7)
#define CFG_VMAX			0x48
#define VMAX_STEP_MV			50
#define CFG_DRV_WF_SEL			0x49
#define DRV_WF_FMT			BIT(4)
#define DRV_WF_SEL			GENMASK(1, 0)
#define CFG_SPMI_PLAY			0x4c
#define PLAY_EN				BIT(7)
#define BRAKE_EN			BIT(3)
#define PLAY_SRC			GENMASK(2, 0)
#define SRC_DIRECT			1
#define SRC_PATTERN1			2
#define CFG_BRAKE_MODE			0x50
#define BRAKE_MODE			GENMASK(7, 6)
#define BRAKE_OPEN_LOOP			0
#define BRAKE_CLOSED_LOOP		1
#define BRAKE_SINE_GAIN			GENMASK(3, 2)
#define BRAKE_WF_SEL			GENMASK(1, 0)
#define WF_SINE				1
#define CFG_TLRA_OL_HIGH		0x5c
#define CFG_AUTORES			0x63
#define AUTORES_EN			BIT(7)
#define CFG_FAULT_CLR			0x66
#define FAULT_CLR_ALL			GENMASK(2, 0)
#define CFG_VSET			0x68
#define FORCE_VREG_RDY			BIT(0)
#define CFG_CAL_EN			0x72
#define CAL_RC_CLK			GENMASK(3, 2)
#define CAL_RC_CLK_AUTO			1

/* Pattern block */
#define PTN_REVISION2			0x01
#define PTN_DIRECT_PLAY			0x26
#define PTN_PTRN1_TLRA_MSB		0x30
#define PTN_PTRN1_CFG			0x34
#define PTN_BRAKE_AMP			0x70

/* Boost block */
#define BST_STATUS4			0x0b
#define BST_BUSY			BIT(0)
#define BST_HW_CTRL_FOLLOW		0x41
#define FOLLOW_HW_EN			BIT(7)
#define BST_VREG_EN			0x46
#define VREG_EN				BIT(7)
#define BST_CLAMP			0x70
#define CLAMP_5V			BIT(0)

#define HAP520_REVISION			2
#define MAX_VMAX_MV			10000
#define CLAMPED_VMAX_MV			5000
#define TLRA_STEP_US			5
#define TLRA_MAX_US			20000
#define PATTERN_SAMPLES			8
#define BRAKE_SAMPLES			8
#define MAX_AMPLITUDE			0x1ff
#define MAX_PERIOD			6
#define MAX_WAVEFORMS			16
#define MAX_EFFECTS			16
#define FULL_LEVEL			0x7fff

/* What user space passes for FF_CUSTOM; same layout as the vendor kernel */
enum { CUSTOM_ID, CUSTOM_SEC, CUSTOM_MSEC, CUSTOM_LEN };

struct hap_waveform {
	u32 id;
	u32 vmax_mv;
	u32 length_ms;
	u8 pattern[PATTERN_SAMPLES * 3];
	u8 brake[BRAKE_SAMPLES];
};

struct hap_effect {
	const struct hap_waveform *wf;	/* NULL: constant vibration */
	u32 level;			/* 0 to FULL_LEVEL */
	u32 length_ms;			/* 0: until stopped */
};

struct pm8350b_haptics {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *tabletop;
	u32 cfg, ptn, bst;
	u32 vmax_mv, vmax_limit_mv;
	u32 t_lra_us;
	u32 tabletop_level;
	struct hap_waveform wf[MAX_WAVEFORMS];
	int num_wf;

	/* Protects the hardware and @playing */
	struct mutex lock;
	struct delayed_work stop_work;
	struct work_struct play_work;
	struct work_struct gain_work;
	bool playing;
	u32 direct_level;	/* 0 while a waveform plays */
	bool timed;
	unsigned long stop_at;
	bool shorted;
	bool suspended;

	/* Protects what user space asked for */
	spinlock_t req_lock;
	struct hap_effect effects[MAX_EFFECTS];
	int req_id;			/* effect to play, -1 to stop */
	u32 gain;
};

static const u8 hap_default_brake[BRAKE_SAMPLES] = { 0xff, 0x3f, 0x1f };

static int hap_set_period(struct pm8350b_haptics *hap, u32 reg)
{
	/* The PMIC counts with a 32 kHz clock but assumes 32.768 kHz */
	u32 val = hap->t_lra_us * 1024 / 1000 / TLRA_STEP_US;
	u8 buf[2] = { val >> 8, val & 0xff };

	return regmap_bulk_write(hap->regmap, reg, buf, sizeof(buf));
}

/* The converter has to be off before the hardware may switch it on again */
static int hap_wait_boost(struct pm8350b_haptics *hap)
{
	unsigned int en, follow, status;
	int i, ret;

	for (i = 0; i < 100; i++) {
		ret = regmap_read(hap->regmap, hap->bst + BST_VREG_EN, &en);
		if (ret)
			return ret;

		if (!(en & VREG_EN)) {
			ret = regmap_read(hap->regmap, hap->bst + BST_STATUS4, &status);
			if (ret)
				return ret;
			if (!(status & BST_BUSY))
				return 0;
		} else {
			ret = regmap_read(hap->regmap, hap->bst + BST_HW_CTRL_FOLLOW,
					  &follow);
			if (ret)
				return ret;
			if (!(follow & FOLLOW_HW_EN))
				return -EBUSY;	/* taken by the charger */
		}
		usleep_range(200, 250);
	}

	return -ETIMEDOUT;
}

static void hap_stop(struct pm8350b_haptics *hap)
{
	unsigned int fault;
	int ret;

	lockdep_assert_held(&hap->lock);

	if (!hap->playing)
		return;

	ret = regmap_read(hap->regmap, hap->cfg + CFG_FAULT_STATUS, &fault);
	if (!ret && fault)
		dev_dbg(hap->dev, "fault status %#x\n", fault);
	if (!ret && (fault & FAULT_SHORT_CIRCUIT)) {
		dev_err(hap->dev, "short circuit, vibration is off until reboot\n");
		hap->shorted = true;
	}

	ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_SPMI_PLAY, PLAY_EN, 0);
	if (ret) {
		dev_err(hap->dev, "failed to stop: %d\n", ret);
		/* Last resort: switch the whole block off */
		regmap_write(hap->regmap, hap->cfg + CFG_EN_CTL, 0);
	}
	hap->playing = false;
}

static u32 hap_level(struct pm8350b_haptics *hap, u32 level, u32 gain)
{
	/* The phone rattles when it lies on a table */
	if (hap->tabletop && gpiod_get_value_cansleep(hap->tabletop) > 0)
		gain = min(gain, hap->tabletop_level);

	return level * gain / FULL_LEVEL;
}

static int hap_start(struct pm8350b_haptics *hap, const struct hap_effect *effect,
		     u32 gain)
{
	const struct hap_waveform *wf = effect->wf;
	u32 vmax, level, src;
	int ret;

	lockdep_assert_held(&hap->lock);

	if (hap->shorted || hap->suspended)
		return -EIO;

	level = hap_level(hap, effect->level, gain);
	/* A constant vibration may start silent and get its strength later */
	if (!level && wf)
		return 0;

	ret = hap_wait_boost(hap);
	if (ret)
		return ret;

	/* Waveforms get weaker with the voltage, constant vibration with the amplitude */
	vmax = wf ? wf->vmax_mv * level / FULL_LEVEL : hap->vmax_mv;
	vmax = min(vmax, hap->vmax_limit_mv);
	ret = regmap_write(hap->regmap, hap->cfg + CFG_VMAX, vmax / VMAX_STEP_MV);
	if (ret)
		return ret;

	ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_BRAKE_MODE,
				 BRAKE_MODE | BRAKE_SINE_GAIN,
				 FIELD_PREP(BRAKE_MODE, wf ? BRAKE_OPEN_LOOP :
							     BRAKE_CLOSED_LOOP));
	if (ret)
		return ret;

	ret = regmap_bulk_write(hap->regmap, hap->ptn + PTN_BRAKE_AMP,
				wf ? wf->brake : hap_default_brake, BRAKE_SAMPLES);
	if (ret)
		return ret;

	/* Follow the resonance of the motor except in short waveforms */
	ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_AUTORES, AUTORES_EN,
				 wf ? 0 : AUTORES_EN);
	if (ret)
		return ret;

	if (wf) {
		src = SRC_PATTERN1;
		ret = hap_set_period(hap, hap->ptn + PTN_PTRN1_TLRA_MSB);
		if (!ret)
			ret = regmap_bulk_write(hap->regmap, hap->ptn + PTN_PTRN1_CFG,
						wf->pattern, sizeof(wf->pattern));
	} else {
		src = SRC_DIRECT;
		ret = regmap_write(hap->regmap, hap->ptn + PTN_DIRECT_PLAY,
				   level * 0xff / FULL_LEVEL);
	}
	if (ret)
		return ret;

	ret = regmap_write(hap->regmap, hap->cfg + CFG_FAULT_CLR, FAULT_CLR_ALL);
	if (ret)
		return ret;

	/* Even if this fails the motor may run, so always arm the stop */
	hap->playing = true;
	hap->direct_level = wf ? 0 : effect->level;
	ret = regmap_write(hap->regmap, hap->cfg + CFG_SPMI_PLAY,
			   PLAY_EN | BRAKE_EN | FIELD_PREP(PLAY_SRC, src));
	if (ret) {
		hap_stop(hap);
		return ret;
	}

	hap->timed = effect->length_ms;
	if (hap->timed) {
		unsigned long delay = msecs_to_jiffies(effect->length_ms) + 1;

		hap->stop_at = jiffies + delay;
		mod_delayed_work(system_highpri_wq, &hap->stop_work, delay);
	}
	return 0;
}

static void hap_stop_work(struct work_struct *work)
{
	struct pm8350b_haptics *hap = container_of(to_delayed_work(work),
						   struct pm8350b_haptics, stop_work);

	guard(mutex)(&hap->lock);
	/* A newer effect may have started while this waited for the lock */
	if (hap->timed && time_after_eq(jiffies, hap->stop_at))
		hap_stop(hap);
}

static void hap_play_work(struct work_struct *work)
{
	struct pm8350b_haptics *hap = container_of(work, struct pm8350b_haptics,
						   play_work);
	struct hap_effect effect;
	u32 gain;
	int id, ret;

	guard(mutex)(&hap->lock);

	scoped_guard(spinlock_irqsave, &hap->req_lock) {
		id = hap->req_id;
		gain = hap->gain;
		if (id >= 0)
			effect = hap->effects[id];
	}

	cancel_delayed_work(&hap->stop_work);
	hap_stop(hap);
	if (id < 0)
		return;

	ret = hap_start(hap, &effect, gain);
	if (ret)
		dev_warn_ratelimited(hap->dev, "failed to play: %d\n", ret);
}

static void hap_gain_work(struct work_struct *work)
{
	struct pm8350b_haptics *hap = container_of(work, struct pm8350b_haptics,
						   gain_work);
	u32 gain;

	guard(mutex)(&hap->lock);
	if (!hap->playing || !hap->direct_level)
		return;

	scoped_guard(spinlock_irqsave, &hap->req_lock)
		gain = hap->gain;
	regmap_write(hap->regmap, hap->ptn + PTN_DIRECT_PLAY,
		     hap_level(hap, hap->direct_level, gain) * 0xff / FULL_LEVEL);
}

/* Called with the event lock held, so only leave a note for the worker */
static int hap_playback(struct input_dev *input, int id, int value)
{
	struct pm8350b_haptics *hap = input_get_drvdata(input);

	scoped_guard(spinlock_irqsave, &hap->req_lock) {
		if (value > 0)
			hap->req_id = id;
		else if (hap->req_id == id)
			hap->req_id = -1;
		else
			return 0;
	}
	queue_work(system_highpri_wq, &hap->play_work);
	return 0;
}

static void hap_set_gain(struct input_dev *input, u16 gain)
{
	struct pm8350b_haptics *hap = input_get_drvdata(input);

	scoped_guard(spinlock_irqsave, &hap->req_lock)
		hap->gain = gain / 2;
	queue_work(system_highpri_wq, &hap->gain_work);
}

static int hap_upload(struct input_dev *input, struct ff_effect *effect,
		      struct ff_effect *old)
{
	struct pm8350b_haptics *hap = input_get_drvdata(input);
	struct hap_effect new = { .length_ms = effect->replay.length };
	s16 data[CUSTOM_LEN];
	int i;

	switch (effect->type) {
	case FF_CONSTANT:
		new.level = clamp_t(int, effect->u.constant.level, 0, FULL_LEVEL);
		break;
	case FF_RUMBLE:
		new.level = max(effect->u.rumble.strong_magnitude,
				effect->u.rumble.weak_magnitude) / 2;
		break;
	case FF_PERIODIC:
		if (effect->u.periodic.waveform != FF_CUSTOM ||
		    effect->u.periodic.custom_len != sizeof(data))
			return -EINVAL;
		if (copy_from_user(data, effect->u.periodic.custom_data, sizeof(data)))
			return -EFAULT;
		for (i = 0; i < hap->num_wf; i++)
			if (hap->wf[i].id == data[CUSTOM_ID])
				new.wf = &hap->wf[i];
		if (!new.wf)
			return -EINVAL;
		new.level = clamp_t(int, effect->u.periodic.magnitude, 0, FULL_LEVEL);
		new.length_ms = new.wf->length_ms;
		data[CUSTOM_SEC] = 0;
		data[CUSTOM_MSEC] = new.length_ms;
		if (copy_to_user(effect->u.periodic.custom_data, data, sizeof(data)))
			return -EFAULT;
		break;
	default:
		return -EINVAL;
	}

	guard(spinlock_irqsave)(&hap->req_lock);
	hap->effects[effect->id] = new;
	return 0;
}

static int hap_erase(struct input_dev *input, int id)
{
	return hap_playback(input, id, 0);
}

static int hap_parse_waveform(struct pm8350b_haptics *hap, struct device_node *np)
{
	/* In 1/16 of the motor's period, in the order of the register values */
	static const u8 parts[MAX_PERIOD + 1] = { 16, 8, 4, 2, 32, 64, 128 };
	struct hap_waveform *wf = &hap->wf[hap->num_wf];
	u32 data[PATTERN_SAMPLES * 3], total = 0;
	int i, n, brakes, ret;

	if (hap->num_wf == MAX_WAVEFORMS)
		return -ENOSPC;

	ret = of_property_read_u32(np, "qcom,effect-id", &wf->id);
	if (ret)
		return ret;
	ret = of_property_read_u32(np, "qcom,wf-vmax-mv", &wf->vmax_mv);
	if (ret)
		return ret;
	if (wf->vmax_mv > MAX_VMAX_MV)
		return -ERANGE;

	n = of_property_read_variable_u32_array(np, "qcom,wf-pattern-data", data, 3,
						ARRAY_SIZE(data));
	if (n < 0)
		return n;
	if (n % 3)
		return -EINVAL;
	for (i = 0; i < n; i += 3) {
		if (data[i] > MAX_AMPLITUDE || data[i + 1] > MAX_PERIOD || data[i + 2] > 1)
			return -ERANGE;
		wf->pattern[i] = data[i + 2] << 7 | data[i + 1];
		wf->pattern[i + 1] = data[i] >> 8;
		wf->pattern[i + 2] = data[i] & 0xff;
		total += parts[data[i + 1]] >> data[i + 2];
	}

	brakes = of_property_read_variable_u8_array(np, "qcom,wf-brake-pattern",
						    wf->brake, 1, BRAKE_SAMPLES);
	if (brakes < 0)
		return brakes;
	/* Each brake sample lasts one period */
	total += brakes * 16;
	wf->length_ms = DIV_ROUND_UP(total * hap->t_lra_us, 16 * USEC_PER_MSEC);
	hap->num_wf++;
	return 0;
}

static int hap_parse(struct pm8350b_haptics *hap)
{
	struct device_node *np = hap->dev->of_node;
	int ret;

	ret = of_property_read_u32_index(np, "reg", 0, &hap->cfg);
	if (!ret)
		ret = of_property_read_u32_index(np, "reg", 1, &hap->ptn);
	if (!ret)
		ret = of_property_read_u32_index(np, "reg", 2, &hap->bst);
	if (ret)
		return dev_err_probe(hap->dev, ret, "three register blocks needed\n");

	/* There is no safe default for these two: they depend on the motor */
	ret = of_property_read_u32(np, "qcom,vmax-mv", &hap->vmax_mv);
	if (!ret)
		ret = of_property_read_u32(np, "qcom,lra-period-us", &hap->t_lra_us);
	if (ret)
		return dev_err_probe(hap->dev, ret, "motor voltage and period needed\n");
	if (hap->vmax_mv > MAX_VMAX_MV || !hap->t_lra_us || hap->t_lra_us > TLRA_MAX_US)
		return dev_err_probe(hap->dev, -ERANGE, "bad motor voltage or period\n");

	hap->tabletop = devm_gpiod_get_optional(hap->dev, "tabletop", GPIOD_IN);
	if (IS_ERR(hap->tabletop))
		return dev_err_probe(hap->dev, PTR_ERR(hap->tabletop), "no tabletop GPIO\n");
	hap->tabletop_level = FULL_LEVEL;
	of_property_read_u32(np, "tabletop-gain", &hap->tabletop_level);

	for_each_available_child_of_node_scoped(np, child) {
		ret = hap_parse_waveform(hap, child);
		if (ret)
			return dev_err_probe(hap->dev, ret, "bad waveform %pOFn\n", child);
	}
	return 0;
}

static int hap_init(struct pm8350b_haptics *hap)
{
	unsigned int cfg_rev, ptn_rev, clamp, en;
	int ret;

	ret = regmap_read(hap->regmap, hap->cfg + CFG_REVISION2, &cfg_rev);
	if (!ret)
		ret = regmap_read(hap->regmap, hap->ptn + PTN_REVISION2, &ptn_rev);
	if (!ret)
		ret = regmap_read(hap->regmap, hap->bst + BST_CLAMP, &clamp);
	if (!ret)
		ret = regmap_read(hap->regmap, hap->cfg + CFG_EN_CTL, &en);
	if (ret)
		return ret;

	/* Other revisions have the same registers with other meanings */
	if (cfg_rev != HAP520_REVISION || ptn_rev != HAP520_REVISION) {
		dev_err(hap->dev, "unknown revision %u/%u\n", cfg_rev, ptn_rev);
		return -ENODEV;
	}
	hap->vmax_limit_mv = clamp & CLAMP_5V ? CLAMPED_VMAX_MV : MAX_VMAX_MV;
	dev_dbg(hap->dev, "limit %u mV, was %s\n", hap->vmax_limit_mv,
		en & HAPTICS_EN ? "on" : "off");

	ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_SPMI_PLAY, PLAY_EN, 0);
	if (!ret)
		ret = regmap_write(hap->regmap, hap->cfg + CFG_VMAX,
				   min(hap->vmax_mv, hap->vmax_limit_mv) / VMAX_STEP_MV);
	if (!ret)
		ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_DRV_WF_SEL,
					 DRV_WF_SEL | DRV_WF_FMT, WF_SINE);
	if (!ret)
		ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_BRAKE_MODE,
					 BRAKE_MODE | BRAKE_SINE_GAIN | BRAKE_WF_SEL,
					 FIELD_PREP(BRAKE_MODE, BRAKE_CLOSED_LOOP) |
					 FIELD_PREP(BRAKE_WF_SEL, WF_SINE));
	/* Let the hardware wait for its supply */
	if (!ret)
		ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_VSET,
					 FORCE_VREG_RDY, 0);
	if (!ret)
		ret = regmap_update_bits(hap->regmap, hap->cfg + CFG_CAL_EN, CAL_RC_CLK,
					 FIELD_PREP(CAL_RC_CLK, CAL_RC_CLK_AUTO));
	if (!ret)
		ret = hap_set_period(hap, hap->cfg + CFG_TLRA_OL_HIGH);
	if (!ret)
		ret = regmap_write(hap->regmap, hap->cfg + CFG_EN_CTL, HAPTICS_EN);
	return ret;
}

static void hap_quiesce(struct pm8350b_haptics *hap)
{
	scoped_guard(mutex, &hap->lock)
		hap->suspended = true;
	cancel_work_sync(&hap->play_work);
	cancel_work_sync(&hap->gain_work);
	cancel_delayed_work_sync(&hap->stop_work);

	guard(mutex)(&hap->lock);
	hap_stop(hap);
	regmap_write(hap->regmap, hap->cfg + CFG_EN_CTL, 0);
}

static void hap_quiesce_action(void *data)
{
	hap_quiesce(data);
}

static int hap_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm8350b_haptics *hap;
	struct input_dev *input;
	int ret;

	hap = devm_kzalloc(dev, sizeof(*hap), GFP_KERNEL);
	if (!hap)
		return -ENOMEM;

	hap->dev = dev;
	hap->req_id = -1;
	hap->gain = FULL_LEVEL;
	mutex_init(&hap->lock);
	spin_lock_init(&hap->req_lock);
	INIT_WORK(&hap->play_work, hap_play_work);
	INIT_WORK(&hap->gain_work, hap_gain_work);
	INIT_DELAYED_WORK(&hap->stop_work, hap_stop_work);
	platform_set_drvdata(pdev, hap);

	hap->regmap = dev_get_regmap(dev->parent, NULL);
	if (!hap->regmap)
		return dev_err_probe(dev, -ENODEV, "no regmap\n");

	ret = hap_parse(hap);
	if (ret)
		return ret;

	ret = hap_init(hap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the hardware\n");

	ret = devm_add_action_or_reset(dev, hap_quiesce_action, hap);
	if (ret)
		return ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	hap->input = input;
	input->name = "qcom-hv-haptics";
	input_set_drvdata(input, hap);
	input_set_capability(input, EV_FF, FF_CONSTANT);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	input_set_capability(input, EV_FF, FF_GAIN);
	if (hap->num_wf) {
		input_set_capability(input, EV_FF, FF_PERIODIC);
		input_set_capability(input, EV_FF, FF_CUSTOM);
	}

	ret = input_ff_create(input, MAX_EFFECTS);
	if (ret)
		return ret;
	input->ff->upload = hap_upload;
	input->ff->playback = hap_playback;
	input->ff->erase = hap_erase;
	input->ff->set_gain = hap_set_gain;

	return input_register_device(input);
}

static void hap_shutdown(struct platform_device *pdev)
{
	hap_quiesce(platform_get_drvdata(pdev));
}

static int hap_suspend(struct device *dev)
{
	hap_quiesce(dev_get_drvdata(dev));
	return 0;
}

static int hap_resume(struct device *dev)
{
	struct pm8350b_haptics *hap = dev_get_drvdata(dev);

	guard(mutex)(&hap->lock);
	hap->suspended = false;
	return regmap_write(hap->regmap, hap->cfg + CFG_EN_CTL, HAPTICS_EN);
}

static DEFINE_SIMPLE_DEV_PM_OPS(hap_pm_ops, hap_suspend, hap_resume);

static const struct of_device_id hap_of_match[] = {
	{ .compatible = "qcom,pm8350b-haptics" },
	{ }
};
MODULE_DEVICE_TABLE(of, hap_of_match);

static struct platform_driver hap_driver = {
	.probe = hap_probe,
	.shutdown = hap_shutdown,
	.driver = {
		.name = "qcom-pm8350b-haptics",
		.of_match_table = hap_of_match,
		.pm = pm_sleep_ptr(&hap_pm_ops),
	},
};
module_platform_driver(hap_driver);

MODULE_DESCRIPTION("Qualcomm PM8350B vibration motor driver");
MODULE_LICENSE("GPL");
