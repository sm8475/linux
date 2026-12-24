// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Novatek NT37703 based MIPI DSI panels
 *
 * Multiple panel support based on Novatek NT36523 driver
 * Per panel DSC support based on Ilitek ILI9882T driver
 *
 * Copyright (c) 2026 Esteban Urrutia <esteuwu@proton.me>
 * Public source: https://github.com/esteuwu/linux-patches
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define DSC_BPG_OFFSET(x)		((u8) ((x) & DSC_RANGE_BPG_OFFSET_MASK))
#define NT37703_DCS_SWITCH_PAGE		0xf0
#define NT37703_NUM_SUPPLIES		6
/* avdd, elvdd, elvss: the first entries of nt37703_supplies */
#define NT37703_NUM_PMIC_SUPPLIES	3

#define nt37703_cmd_test_on(ctx)	mipi_dsi_dcs_write_seq_multi((ctx), 0xff, 0xaa, 0x55, \
								     0xa5, 0x80)
#define nt37703_switch_page(ctx, page)	mipi_dsi_dcs_write_seq_multi((ctx), \
								     NT37703_DCS_SWITCH_PAGE, \
								     0x55, 0xaa, 0x52, 0x08, (page))

struct panel_info {
	struct drm_panel panel;
	const struct panel_desc *desc;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data supplies[NT37703_NUM_SUPPLIES];
	bool supply_enabled[NT37703_NUM_SUPPLIES];
	struct gpio_desc *reset_gpio;
	struct mutex lock;
	bool ready;
	bool removed;
	/* Set of per-rate settings in the panel, see nt37703_mode_set() */
	u8 rate_set;
	bool finger_light;
	struct delayed_work finger_light_off;
};

struct panel_desc {
	unsigned int width_mm;
	unsigned int height_mm;

	unsigned int lanes;
	unsigned long mode_flags;
	enum mipi_dsi_pixel_format format;

	const struct drm_display_mode *modes;
	unsigned int num_modes;
	int (*init_sequence)(struct panel_info *pinfo);
	const struct drm_dsc_config *dsc;
	/* What Motorola's boot loader calls this panel */
	const char *boot_name;
};

static const struct regulator_bulk_data nt37703_supplies[NT37703_NUM_SUPPLIES] = {
	{ .supply = "avdd"  },
	{ .supply = "elvdd" },
	{ .supply = "elvss" },
	{ .supply = "vci"   },
	{ .supply = "vdd"   },
	{ .supply = "vddi"  },
};

static inline struct panel_info *to_panel_info(struct drm_panel *panel)
{
	return container_of_const(panel, struct panel_info, panel);
}

static void nt37703_reset(struct panel_info *pinfo)
{
	gpiod_set_value_cansleep(pinfo->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(pinfo->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(pinfo->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int nt37703_off(struct panel_info *pinfo)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = pinfo->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int nt37703_supplies_enable(struct panel_info *pinfo)
{
	struct device *dev = &pinfo->dsi->dev;
	int ret;
	int i;

	for (i = 0; i < ARRAY_SIZE(pinfo->supplies); i++) {
		if (pinfo->supply_enabled[i] || !pinfo->supplies[i].consumer)
			continue;

		ret = regulator_enable(pinfo->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "Failed to enable %s: %d\n",
				pinfo->supplies[i].supply, ret);
			return ret;
		}
		pinfo->supply_enabled[i] = true;
	}

	return 0;
}

static int nt37703_supplies_disable(struct panel_info *pinfo)
{
	struct device *dev = &pinfo->dsi->dev;
	int first_error = 0;
	int ret;
	int i;

	for (i = ARRAY_SIZE(pinfo->supplies) - 1; i >= 0; i--) {
		if (!pinfo->supply_enabled[i])
			continue;

		ret = regulator_disable(pinfo->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "Failed to disable %s: %d\n",
				pinfo->supplies[i].supply, ret);
			if (!first_error)
				first_error = ret;
			continue;
		}
		pinfo->supply_enabled[i] = false;
	}

	return first_error;
}

/*
 * After its start the panel reports 0x9c: booster on, sleep out, normal mode,
 * display on. Returns -EAGAIN if it is still asleep or dark, so that the caller
 * can start it again. A failed read says nothing about the panel: go on.
 */
#define NT37703_POWER_MODE_OK		0x9c
#define NT37703_POWER_MODE_AWAKE	(BIT(4) | BIT(2))	/* sleep out, display on */

static int nt37703_check_power_mode(struct panel_info *pinfo)
{
	struct device *dev = &pinfo->dsi->dev;
	u8 mode;
	int ret;

	ret = mipi_dsi_dcs_get_power_mode(pinfo->dsi, &mode);
	if (ret < 0) {
		dev_warn(dev, "power mode read failed: %d\n", ret);
		return 0;
	}

	if (mode == NT37703_POWER_MODE_OK) {
		dev_dbg(dev, "power mode 0x%02x\n", mode);
		return 0;
	}

	dev_warn(dev, "power mode 0x%02x, expected 0x%02x\n", mode,
		 NT37703_POWER_MODE_OK);
	return (mode & NT37703_POWER_MODE_AWAKE) == NT37703_POWER_MODE_AWAKE ?
	       0 : -EAGAIN;
}

#define NT37703_DCS_SELECT_RATE_SET	0x2f

static int nt37703_select_rate_set(struct panel_info *pinfo)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = pinfo->dsi };

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, NT37703_DCS_SELECT_RATE_SET,
					 pinfo->rate_set);

	return dsi_ctx.accum_err;
}

/*
 * The panel holds one set of timing and gamma settings per refresh rate. The
 * rate itself follows from the length of the vertical front porch.
 */
static int nt37703_mode_set(struct drm_panel *panel, const struct drm_display_mode *mode)
{
	struct panel_info *pinfo = to_panel_info(panel);
	unsigned long mode_flags;
	u8 rate_set;
	int ret;

	switch (drm_mode_vrefresh(mode)) {
	case 144:
		rate_set = 0;
		break;
	case 120:
		rate_set = 1;
		break;
	case 90:
		rate_set = 2;
		break;
	case 60:
		rate_set = 3;
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&pinfo->lock);

	if (pinfo->removed)
		return -ENODEV;

	pinfo->rate_set = rate_set;

	/* While the panel is off, the next prepare selects the set. */
	if (!pinfo->ready)
		return 0;

	mode_flags = pinfo->dsi->mode_flags;
	pinfo->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = nt37703_select_rate_set(pinfo);
	pinfo->dsi->mode_flags = mode_flags;

	return ret;
}

static int nt37703_prepare(struct drm_panel *panel)
{
	struct panel_info *pinfo = to_panel_info(panel);
	struct device *dev = &pinfo->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	bool retried = false;
	int ret;

	guard(mutex)(&pinfo->lock);

	if (pinfo->removed)
		return -ENODEV;

	pinfo->ready = false;
	ret = nt37703_supplies_enable(pinfo);
	if (ret)
		goto err_disable;

again:
	nt37703_reset(pinfo);

	ret = pinfo->desc->init_sequence(pinfo);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		goto err_disable;
	}

	drm_dsc_pps_payload_pack(&pps, &pinfo->dsc);

	ret = mipi_dsi_picture_parameter_set(pinfo->dsi, &pps);
	if (ret < 0) {
		dev_err(dev, "Failed to transmit PPS: %d\n", ret);
		goto err_disable;
	}

	ret = mipi_dsi_compression_mode(pinfo->dsi, true);
	if (ret < 0) {
		dev_err(dev, "Failed to enable compression mode: %d\n", ret);
		goto err_disable;
	}

	msleep(28);

	/* One more try, with the supplies left on */
	if (nt37703_check_power_mode(pinfo) == -EAGAIN && !retried) {
		retried = true;
		dev_warn(dev, "panel did not wake, resetting once more\n");
		goto again;
	}

	/* The init sequence selects the set for 144 Hz. */
	if (pinfo->rate_set) {
		ret = nt37703_select_rate_set(pinfo);
		if (ret < 0) {
			dev_err(dev, "Failed to select the refresh rate: %d\n", ret);
			goto err_disable;
		}
	}

	pinfo->ready = true;

	return 0;

err_disable:
	pinfo->ready = false;
	gpiod_set_value_cansleep(pinfo->reset_gpio, 1);
	nt37703_supplies_disable(pinfo);

	return ret;
}

static int nt37703_unprepare(struct drm_panel *panel)
{
	struct panel_info *pinfo = to_panel_info(panel);
	struct device *dev = &pinfo->dsi->dev;
	int ret;

	guard(mutex)(&pinfo->lock);

	pinfo->ready = false;
	pinfo->finger_light = false;
	if (!pinfo->removed) {
		ret = nt37703_off(pinfo);
		if (ret < 0)
			dev_err(dev, "Failed to un-initialize panel: %d\n", ret);
	}

	gpiod_set_value_cansleep(pinfo->reset_gpio, 1);
	nt37703_supplies_disable(pinfo);

	/* Failed rail disables remain tracked for the next prepare or removal. */
	return 0;
}

static int nt37703_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct panel_info *pinfo = to_panel_info(panel);
	int i;

	for (i = 0; i < pinfo->desc->num_modes; i++) {
		const struct drm_display_mode *m = &pinfo->desc->modes[i];
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, m);
		if (!mode) {
			dev_err(panel->dev, "Failed to add mode %ux%u@%u\n", m->hdisplay,
				m->vdisplay, drm_mode_vrefresh(m));
			return -ENOMEM;
		}

		mode->type = DRM_MODE_TYPE_DRIVER;
		if (i == 0)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = pinfo->desc->width_mm;
	connector->display_info.height_mm = pinfo->desc->height_mm;

	return pinfo->desc->num_modes;
}

static const struct drm_panel_funcs nt37703_panel_funcs = {
	.prepare = nt37703_prepare,
	.unprepare = nt37703_unprepare,
	.get_modes = nt37703_get_modes,
	.mode_set = nt37703_mode_set,
};

static int nt37703_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	unsigned long mode_flags;
	int ret;

	guard(mutex)(&pinfo->lock);

	/* The backlight core retains the requested value while powered off. */
	if (pinfo->removed || !pinfo->ready)
		return 0;

	mode_flags = dsi->mode_flags;
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags = mode_flags;

	return ret;
}

static const struct backlight_ops nt37703_bl_ops = {
	.update_status = nt37703_bl_update_status,
};

static struct backlight_device *nt37703_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		/* A visible level until user space sets one */
		.brightness = 1024,
		.max_brightness = 4095,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi, &nt37703_bl_ops,
					      &props);
}

/*
 * The panel can light a round spot at full brightness for an optical
 * fingerprint sensor below it, whatever the brightness of the rest. The init
 * sequence sets its place (register 0x88). Register 0xa9 writes parts of other
 * registers at once; both values are from Motorola's device tree:
 * qcom,mdss-dsi-hbm-fod-on-command and qcom,mdss-dsi-hbm-off-command.
 */
#define NT37703_FINGER_LIGHT_MAX_MS	2000

static int nt37703_set_finger_light(struct panel_info *pinfo, bool on)
{
	static const u8 cmd_on[] = { 0xa9, 0x01, 0x00, 0x51, 0x09, 0x0a, 0x8f, 0xff,
				     0x01, 0x00, 0x87, 0x00, 0x00, 0x25 };
	static const u8 cmd_off[] = { 0xa9, 0x01, 0x00, 0x51, 0x09, 0x0a, 0x00, 0x00,
				      0x01, 0x00, 0x87, 0x00, 0x00, 0x20 };
	struct mipi_dsi_device *dsi = pinfo->dsi;
	unsigned long mode_flags;
	ssize_t ret;

	lockdep_assert_held(&pinfo->lock);

	/* A panel that is off has no light, and forgets it. */
	if (pinfo->removed || !pinfo->ready)
		return on ? -ENODEV : 0;

	mode_flags = dsi->mode_flags;
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (on)
		ret = mipi_dsi_dcs_write_buffer(dsi, cmd_on, sizeof(cmd_on));
	else
		ret = mipi_dsi_dcs_write_buffer(dsi, cmd_off, sizeof(cmd_off));
	dsi->mode_flags = mode_flags;
	if (ret < 0)
		return ret;

	pinfo->finger_light = on;
	return 0;
}

/* Never leave the spot on for long: it wears the pixels. */
static void nt37703_finger_light_off(struct work_struct *work)
{
	struct panel_info *pinfo = container_of(to_delayed_work(work), struct panel_info,
						finger_light_off);
	int ret;

	guard(mutex)(&pinfo->lock);

	if (!pinfo->finger_light)
		return;

	ret = nt37703_set_finger_light(pinfo, false);
	if (ret) {
		dev_err(&pinfo->dsi->dev, "failed to turn the finger light off: %d\n", ret);
		schedule_delayed_work(&pinfo->finger_light_off, msecs_to_jiffies(100));
	}
}

static ssize_t finger_light_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct panel_info *pinfo = dev_get_drvdata(dev);

	guard(mutex)(&pinfo->lock);
	return sysfs_emit(buf, "%d\n", pinfo->finger_light);
}

static ssize_t finger_light_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct panel_info *pinfo = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	guard(mutex)(&pinfo->lock);

	/* Before the light, so that it can't stay on. A second "on" adds no time. */
	if (on && !pinfo->finger_light)
		mod_delayed_work(system_percpu_wq, &pinfo->finger_light_off,
				 msecs_to_jiffies(NT37703_FINGER_LIGHT_MAX_MS));

	ret = nt37703_set_finger_light(pinfo, on);
	return ret ?: count;
}
static DEVICE_ATTR_RW(finger_light);

static struct attribute *nt37703_attrs[] = {
	&dev_attr_finger_light.attr,
	NULL
};
ATTRIBUTE_GROUPS(nt37703);

/* All modes share one clock, only the vertical front porch differs. */
#define BRONCO_TIANMA_MODE(vfp, fps)						\
	{									\
		.clock = (1080 + 16 + 4 + 16) * (2400 + (vfp) + 2 + 14) * (fps) / 1000, \
		.hdisplay = 1080,						\
		.hsync_start = 1080 + 16,					\
		.hsync_end = 1080 + 16 + 4,					\
		.htotal = 1080 + 16 + 4 + 16,					\
		.vdisplay = 2400,						\
		.vsync_start = 2400 + (vfp),					\
		.vsync_end = 2400 + (vfp) + 2,					\
		.vtotal = 2400 + (vfp) + 2 + 14,				\
	}

static const struct drm_display_mode bronco_tianma_modes[] = {
	BRONCO_TIANMA_MODE(44, 144),
	BRONCO_TIANMA_MODE(536, 120),
	BRONCO_TIANMA_MODE(1520, 90),
	BRONCO_TIANMA_MODE(3488, 60),
};

static int bronco_tianma_v2_init_sequence(struct panel_info *pinfo)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = pinfo->dsi };

	nt37703_switch_page(&dsi_ctx, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x2b, 0x1b, 0x00, 0x32);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0x01, 0x02, 0x1b, 0x08, 0x77);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x87, 0x20);
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 2400 - 1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x03, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	nt37703_cmd_test_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x01, 0xe1);
	nt37703_cmd_test_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf9, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x81);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0x0000);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x00);
	nt37703_switch_page(&dsi_ctx, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x47);
	nt37703_switch_page(&dsi_ctx, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0xc4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x09, 0x84, 0x09, 0x84, 0x09, 0x84, 0x16,
				     0xd6);
	nt37703_switch_page(&dsi_ctx, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x33);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc6, 0x00, 0x18, 0x00, 0x18, 0x00, 0x18, 0x00,
				     0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x83);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0x00, 0x00);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static const struct drm_dsc_config bronco_tianma_dsc = {
	.dsc_version_major = 1,
	.dsc_version_minor = 1,
	.slice_height = 20,
	.slice_width = 540,
	.slice_count = 2,		/* 1080 / slice_width */
	.bits_per_component = 10,
	.bits_per_pixel = 8 << 4,	/* 4 fractional bits  */
	.block_pred_enable = true,
	.first_line_bpg_offset = 13,
	.rc_params_override = true,
	/* DDIC-specific RC ranges for DSC 1.1, 10 b.p.c. and 8 b.p.p. */
	.rc_range_params = {
		{ 0,  8,  DSC_BPG_OFFSET(2)   },
		{ 4,  8,  DSC_BPG_OFFSET(0)   },
		{ 5,  9,  DSC_BPG_OFFSET(0)   },
		{ 5,  10, DSC_BPG_OFFSET(-2)  },
		{ 7,  11, DSC_BPG_OFFSET(-4)  },
		{ 7,  11, DSC_BPG_OFFSET(-6)  },
		{ 7,  11, DSC_BPG_OFFSET(-8)  },
		{ 7,  12, DSC_BPG_OFFSET(-8)  },
		{ 7,  13, DSC_BPG_OFFSET(-8)  },
		{ 8,  14, DSC_BPG_OFFSET(-10) },
		{ 9,  14, DSC_BPG_OFFSET(-10) },
		{ 9,  15, DSC_BPG_OFFSET(-10) },
		{ 9,  15, DSC_BPG_OFFSET(-12) },
		{ 12, 16, DSC_BPG_OFFSET(-12) },
		{ 16, 17, DSC_BPG_OFFSET(-12) },
	},
};

static const struct panel_desc bronco_tianma_v2_desc = {
	.modes = bronco_tianma_modes,
	.num_modes = ARRAY_SIZE(bronco_tianma_modes),
	.width_mm = 68,
	.height_mm = 152,
	.lanes = 4,
	.format = MIPI_DSI_FMT_RGB101010,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_NO_EOT_PACKET |
		      MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM |
		      MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT,
	.init_sequence = bronco_tianma_v2_init_sequence,
	.dsc = &bronco_tianma_dsc,
	.boot_name = "tianma_nt37703_655_1080x2400_dsc_144hz_v2",
};

/*
 * The phone was built with panels of two makers and several versions, which
 * need other commands and voltages. The boot loader names the one it found.
 */
static int nt37703_check_boot_name(struct device *dev, const struct panel_desc *desc)
{
	const char *name;

	if (!desc->boot_name ||
	    of_property_read_string(of_chosen, "mmi,panel_name", &name))
		return 0;

	if (strcmp(name, desc->boot_name))
		return dev_err_probe(dev, -ENODEV,
				     "This phone has the panel %s, only %s is supported\n",
				     name, desc->boot_name);

	return 0;
}

static int nt37703_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct panel_info *pinfo;
	int ret;
	int i;

	pinfo = devm_drm_panel_alloc(dev, struct panel_info, panel, &nt37703_panel_funcs,
				     DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(pinfo))
		return PTR_ERR(pinfo);

	pinfo->desc = of_device_get_match_data(dev);
	if (!pinfo->desc)
		return dev_err_probe(dev, -ENODEV, "Missing panel description\n");
	if (!pinfo->desc->init_sequence || !pinfo->desc->dsc ||
	    !pinfo->desc->modes || !pinfo->desc->num_modes)
		return dev_err_probe(dev, -EINVAL, "Incomplete panel description\n");

	ret = nt37703_check_boot_name(dev, pinfo->desc);
	if (ret)
		return ret;

	memcpy(pinfo->supplies, nt37703_supplies, sizeof(pinfo->supplies));
	for (i = 0; i < ARRAY_SIZE(pinfo->supplies); i++) {
		struct regulator *supply;

		supply = devm_of_regulator_get_optional(dev, dev->of_node,
							 pinfo->supplies[i].supply);
		/*
		 * avdd, elvdd and elvss can come from a PMIC block that has no
		 * driver, as in the Motorola ThinkPhone. The bootloader has
		 * turned them on, and they stay on.
		 */
		if (i < NT37703_NUM_PMIC_SUPPLIES && PTR_ERR(supply) == -ENODEV) {
			dev_dbg(dev, "%s-supply not described, left to the bootloader\n",
				pinfo->supplies[i].supply);
			pinfo->supplies[i].consumer = NULL;
			continue;
		}
		if (IS_ERR(supply))
			return dev_err_probe(dev, PTR_ERR(supply), "Failed to get %s\n",
					     pinfo->supplies[i].supply);
		if (!supply)
			return dev_err_probe(dev, -ENODEV, "Missing required %s-supply\n",
					     pinfo->supplies[i].supply);
		pinfo->supplies[i].consumer = supply;
	}

	/* Deasserted: keep the bootloader-initialised panel running until prepare. */
	pinfo->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(pinfo->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(pinfo->reset_gpio),
				     "Failed to get reset-gpios\n");

	pinfo->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, pinfo);
	mutex_init(&pinfo->lock);
	INIT_DELAYED_WORK(&pinfo->finger_light_off, nt37703_finger_light_off);

	dsi->lanes = pinfo->desc->lanes;
	dsi->format = pinfo->desc->format;
	dsi->mode_flags = pinfo->desc->mode_flags;

	pinfo->panel.prepare_prev_first = true;

	/* This panel only supports DSC; unconditionally enable it. */
	pinfo->dsc = *(pinfo->desc->dsc);
	dsi->dsc = &pinfo->dsc;

	pinfo->panel.backlight = nt37703_create_backlight(dsi);
	if (IS_ERR(pinfo->panel.backlight)) {
		dsi->dsc = NULL;
		return dev_err_probe(dev, PTR_ERR(pinfo->panel.backlight),
				     "Failed to create backlight\n");
	}

	ret = devm_drm_panel_add(dev, &pinfo->panel);
	if (ret) {
		dsi->dsc = NULL;
		return dev_err_probe(dev, ret, "Failed to register panel\n");
	}

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dsi->dsc = NULL;
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void nt37703_remove(struct mipi_dsi_device *dsi)
{
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);
	struct device *dev = &dsi->dev;
	int ret;

	mutex_lock(&pinfo->lock);
	pinfo->removed = true;
	pinfo->ready = false;
	mutex_unlock(&pinfo->lock);
	cancel_delayed_work_sync(&pinfo->finger_light_off);

	if (dsi->attached) {
		ret = mipi_dsi_detach(dsi);
		if (ret < 0)
			dev_err(dev, "Failed to detach from DSI host: %d\n", ret);
	}

	mutex_lock(&pinfo->lock);
	dsi->dsc = NULL;
	nt37703_supplies_disable(pinfo);
	mutex_unlock(&pinfo->lock);
}

static const struct of_device_id nt37703_of_match[] = {
	{
		.compatible = "motorola,bronco-tianma-v2-nt37703",
		.data = &bronco_tianma_v2_desc,
	},
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, nt37703_of_match);

static struct mipi_dsi_driver nt37703_driver = {
	.probe = nt37703_probe,
	.remove = nt37703_remove,
	.driver = {
		.name = "panel-novatek-nt37703",
		.of_match_table = nt37703_of_match,
		.dev_groups = nt37703_groups,
	},
};
module_mipi_dsi_driver(nt37703_driver);

MODULE_AUTHOR("Esteban Urrutia <esteuwu@proton.me>");
MODULE_DESCRIPTION("DRM driver for Novatek NT37703 based MIPI DSI panels");
MODULE_LICENSE("GPL");
