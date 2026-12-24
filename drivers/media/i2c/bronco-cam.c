// SPDX-License-Identifier: GPL-2.0
/*
 * Hynix HI1336, OmniVision OV32B40 and OV50A camera sensors
 *
 * One driver for the ultrawide, front and main camera of the Motorola
 * ThinkPhone. Register tables: see bronco-cam-tables.h. Power sequences are
 * the ones of Motorola's software.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

struct reg_pair {
	u16 reg;
	u16 val;
};

#include "bronco-cam-tables.h"

#define CAM_MCLK_FREQ		24000000
#define CAM_AUTOSUSPEND_MS	2000
/* The CCI hangs if the I/O supply is cycled while it stays clocked. */
#define CAM_MIN_OFF_MS		1200

enum cam_supply { AVDD, DVDD, DOVDD, CAM_NUM_SUPPLIES };

static const char * const cam_supply_names[] = {
	[AVDD] = "avdd",	/* 2.8 V */
	[DVDD] = "dvdd",	/* 1.1 V */
	[DOVDD] = "dovdd",	/* 1.8 V */
};

static const int cam_supply_uv[] = {
	[AVDD] = 2800000,
	[DVDD] = 1100000,
	[DOVDD] = 1800000,
};

enum cam_step_type { STEP_END, STEP_SUPPLY, STEP_CLOCK, STEP_RESET_RELEASE };

struct cam_step {
	enum cam_step_type type;
	enum cam_supply supply;
	unsigned int delay_ms;
};

struct cam_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;		/* at the highest frame rate */
	u32 vts_def;		/* at the default one, if that is lower */
	u64 pixel_rate;
	unsigned int link_freq;
	const struct reg_pair *regs;
	unsigned int num_regs;
	const struct reg_pair *crop_regs;
	unsigned int num_crop_regs;
	bool single_gain;
	bool phase_data;	/* also sends that of the focus pixels, on channel 1 */
};

static u32 cam_default_vblank(const struct cam_mode *m)
{
	return (m->vts_def ?: m->vts) - m->height;
}

struct cam_variant {
	const char *name;
	u32 code;
	u32 id_reg;
	u16 id;
	unsigned int val_bits;
	enum v4l2_mbus_type bus_type;
	unsigned int num_lanes;
	const struct cam_step *power_on;
	const s64 *link_freqs;
	unsigned int num_link_freqs;
	const struct reg_pair *init;
	unsigned int num_init;
	const struct cam_mode *modes;
	unsigned int num_modes;		/* the full resolution mode is last */
	bool has_full_res;
	u32 stream_reg, stream_on;
	u32 vts_reg, vts_max;
	u32 exposure_reg, exposure_hi_reg;
	u32 exposure_margin, exposure_min;
	u32 gain_reg;
	u32 gain_min, gain_max, gain_default;
};

#define TABLE(_t) .regs = _t, .num_regs = ARRAY_SIZE(_t)
#define CROP(_t) .crop_regs = _t, .num_crop_regs = ARRAY_SIZE(_t)

/* Ultrawide */
static const struct cam_step hi1336_power_on[] = {
	{ STEP_SUPPLY, DOVDD, 0 },
	{ STEP_SUPPLY, AVDD, 0 },
	{ STEP_SUPPLY, DVDD, 1 },
	{ STEP_CLOCK, 0, 1 },
	{ STEP_RESET_RELEASE, 0, 4 },
	{ STEP_END },
};

static const s64 hi1336_link_freqs[] = { 714000000, 357000000 };

static const struct cam_mode hi1336_modes[] = {
	{
		.width = 4208, .height = 3120, .hts = 6004, .vts = 3330,
		.pixel_rate = 600000000, .link_freq = 0,
		TABLE(hi1336_4208x3120),
	}, {
		.width = 1920, .height = 1080, .hts = 6004, .vts = 1659,
		.vts_def = 3318,
		.pixel_rate = 600000000, .link_freq = 1,
		TABLE(hi1336_1920x1080),
	},
};

static const struct cam_variant hi1336 = {
	.name = "hi1336",
	.code = MEDIA_BUS_FMT_SGBRG10_1X10,
	.id_reg = CCI_REG16(0x0716), .id = 0x1336,
	.val_bits = 16,
	.bus_type = V4L2_MBUS_CSI2_DPHY, .num_lanes = 4,
	.power_on = hi1336_power_on,
	.link_freqs = hi1336_link_freqs,
	.num_link_freqs = ARRAY_SIZE(hi1336_link_freqs),
	.init = hi1336_init, .num_init = ARRAY_SIZE(hi1336_init),
	.modes = hi1336_modes, .num_modes = ARRAY_SIZE(hi1336_modes),
	.stream_reg = CCI_REG16(0x0b00), .stream_on = 0x0100,
	.vts_reg = CCI_REG16(0x020e), .vts_max = 0xffff,
	.exposure_reg = CCI_REG16(0x020a), .exposure_hi_reg = CCI_REG8(0x020d),
	.exposure_margin = 4, .exposure_min = 4,
	/* Gain is 1 + value / 16 */
	.gain_reg = CCI_REG8(0x0213),
	.gain_min = 0, .gain_max = 240, .gain_default = 0,
};

/* Front */
static const struct cam_step ov32b40_power_on[] = {
	{ STEP_CLOCK, 0, 1 },
	{ STEP_SUPPLY, AVDD, 0 },
	{ STEP_SUPPLY, DOVDD, 0 },
	{ STEP_SUPPLY, DVDD, 1 },
	{ STEP_RESET_RELEASE, 0, 5 },
	{ STEP_END },
};

static const s64 ov32b40_link_freqs[] = { 425000000, 850000000 };

static const struct cam_mode ov32b40_modes[] = {
	{
		.width = 3264, .height = 2448, .hts = 4320, .vts = 2664,
		.pixel_rate = 345254400, .link_freq = 0,
		TABLE(ov32b40_3264x2448),
	}, {
		.width = 6528, .height = 4896, .hts = 8640, .vts = 5332,
		.pixel_rate = 691027200, .link_freq = 1,
		TABLE(ov32b40_6528x4896),
	},
};

static const struct cam_variant ov32b40 = {
	.name = "ov32b40",
	.code = MEDIA_BUS_FMT_SBGGR10_1X10,
	.id_reg = CCI_REG16(0x300b), .id = 0x3242,
	.val_bits = 8,
	.bus_type = V4L2_MBUS_CSI2_DPHY, .num_lanes = 4,
	.power_on = ov32b40_power_on,
	.link_freqs = ov32b40_link_freqs,
	.num_link_freqs = ARRAY_SIZE(ov32b40_link_freqs),
	.init = ov32b40_init, .num_init = ARRAY_SIZE(ov32b40_init),
	.modes = ov32b40_modes, .num_modes = ARRAY_SIZE(ov32b40_modes),
	.has_full_res = true,
	.stream_reg = CCI_REG8(0x0100), .stream_on = 1,
	.vts_reg = CCI_REG16(0x380e), .vts_max = 0x7fff,
	.exposure_reg = CCI_REG24(0x3500),
	.exposure_margin = 8, .exposure_min = 16,
	/* Gain is value / 256 */
	.gain_reg = CCI_REG16(0x3508),
	.gain_min = 0x100, .gain_max = 0xfff, .gain_default = 0x100,
};

/* Main */
static const struct cam_step ov50a_power_on[] = {
	{ STEP_CLOCK, 0, 1 },
	{ STEP_SUPPLY, AVDD, 0 },
	{ STEP_SUPPLY, DVDD, 0 },
	{ STEP_SUPPLY, DOVDD, 1 },
	{ STEP_RESET_RELEASE, 0, 4 },
	{ STEP_END },
};

/* C-PHY: half the symbol rate of 1872 Msps */
static const s64 ov50a_link_freqs[] = { 936000000 };

/* 16:9 crop of the 4096x3072 mode, as in the published 4096x2304 mode */
static const struct reg_pair ov50a_4096x2304_crop[] = {
	{ 0x3802, 0x03 }, { 0x3806, 0x15 }, { 0x380a, 0x09 }, { 0x388e, 0x09 },
	{ 0x4680, 0x21 },
};

/*
 * 3840x2160 crop of the same mode for 60 fps. Dual gain needs 600 units per line,
 * so this uses the single gain readout of the published 120 fps mode.
 */
static const struct reg_pair ov50a_3840x2160_crop[] = {
	{ 0x3800, 0x00 }, { 0x3801, 0xf0 }, { 0x3802, 0x03 }, { 0x3803, 0x80 },
	{ 0x3804, 0x1f }, { 0x3805, 0x2f }, { 0x3806, 0x14 }, { 0x3807, 0x7f },
	{ 0x3808, 0x0f }, { 0x3809, 0x00 }, { 0x380a, 0x08 }, { 0x380b, 0x70 },
	{ 0x380c, 0x01 }, { 0x380d, 0x86 }, { 0x384c, 0x01 }, { 0x384d, 0x86 },
	{ 0x388c, 0x0f }, { 0x388d, 0x00 }, { 0x388e, 0x08 }, { 0x388f, 0x70 },
	{ 0x4680, 0x21 },
};

/*
 * The sensor counts pixels of a line in units of 8 or 16 here. Of two modes with
 * the same size, the later one is only used for a higher frame rate.
 */
static const struct cam_mode ov50a_modes[] = {
	{
		.width = 4096, .height = 3072, .hts = 4800, .vts = 4168,
		.pixel_rate = 600000000,
		TABLE(ov50a_4096x3072),
		.phase_data = true,	/* 2048x768 */
	}, {
		.width = 4096, .height = 2304, .hts = 4800, .vts = 4168,
		.pixel_rate = 600000000,
		TABLE(ov50a_4096x3072), CROP(ov50a_4096x2304_crop),
	}, {
		.width = 3840, .height = 2160, .hts = 3120, .vts = 3205,
		.vts_def = 6410, .pixel_rate = 600000000,
		TABLE(ov50a_4096x3072), CROP(ov50a_3840x2160_crop),
		.single_gain = true,
	}, {
		.width = 1920, .height = 1080, .hts = 4800, .vts = 2084,
		.vts_def = 4168, .pixel_rate = 600000000,
		TABLE(ov50a_1920x1080),
		.phase_data = true,	/* 1920x540 */
	}, {
		.width = 1920, .height = 1080, .hts = 2200, .vts = 2272,
		.pixel_rate = 600000000,
		TABLE(ov50a_1920x1080_fast),
	}, {
		.width = 1280, .height = 720, .hts = 2200, .vts = 1136,
		.vts_def = 9088, .pixel_rate = 600000000,
		TABLE(ov50a_1280x720),
	}, {
		.width = 8192, .height = 6144, .hts = 8800, .vts = 6816,
		.pixel_rate = 1200000000,
		TABLE(ov50a_8192x6144),
	},
};

static const struct cam_variant ov50a = {
	.name = "ov50a",
	.code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.id_reg = CCI_REG16(0x300b), .id = 0x5041,
	.val_bits = 8,
	.bus_type = V4L2_MBUS_CSI2_CPHY, .num_lanes = 3,
	.power_on = ov50a_power_on,
	.link_freqs = ov50a_link_freqs,
	.num_link_freqs = ARRAY_SIZE(ov50a_link_freqs),
	.init = ov50a_init, .num_init = ARRAY_SIZE(ov50a_init),
	.modes = ov50a_modes, .num_modes = ARRAY_SIZE(ov50a_modes),
	.has_full_res = true,
	.stream_reg = CCI_REG8(0x0100), .stream_on = 1,
	.vts_reg = CCI_REG16(0x380e), .vts_max = 0xffff,
	.exposure_reg = CCI_REG24(0x3500),
	.exposure_margin = 32, .exposure_min = 16,
	/* Gain is value / 256 */
	.gain_reg = CCI_REG16(0x3508),
	.gain_min = 0x100, .gain_max = 0x3fc0, .gain_default = 0x100,
};

struct cam {
	struct device *dev;
	const struct cam_variant *variant;
	const struct cam_mode *mode;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[CAM_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	ktime_t power_off_time;
	bool initialized;
};

/* Camera apps use the largest size for the live view, which is too slow at 50 MP */
static bool full_res;
module_param(full_res, bool, 0644);
MODULE_PARM_DESC(full_res, "Offer the 32 and 50 megapixel modes (default: off)");

static unsigned int cam_num_modes(const struct cam_variant *v)
{
	return v->num_modes - (v->has_full_res && !READ_ONCE(full_res));
}

static inline struct cam *to_cam(struct v4l2_subdev *sd)
{
	return container_of(sd, struct cam, sd);
}

static void cam_power_down(struct cam *cam, int step)
{
	const struct cam_step *s = cam->variant->power_on;

	/* Reset first, then everything that was enabled, last one first. */
	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1500);

	while (step--) {
		switch (s[step].type) {
		case STEP_SUPPLY:
			regulator_disable(cam->supplies[s[step].supply].consumer);
			break;
		case STEP_CLOCK:
			clk_disable_unprepare(cam->mclk);
			usleep_range(1000, 1500);
			break;
		default:
			break;
		}
	}
	cam->power_off_time = ktime_get();
	cam->initialized = false;
}

static int cam_power_on(struct device *dev)
{
	struct cam *cam = to_cam(dev_get_drvdata(dev));
	const struct cam_step *s = cam->variant->power_on;
	s64 off = ktime_ms_delta(ktime_get(), cam->power_off_time);
	int i, ret = 0;

	/* A wrong device tree must not put a wrong voltage on the sensor. */
	for (i = 0; i < CAM_NUM_SUPPLIES; i++) {
		int uv = regulator_get_voltage(cam->supplies[i].consumer);

		if (uv != cam_supply_uv[i]) {
			dev_err(dev, "%s is %d uV, expected %d\n",
				cam_supply_names[i], uv, cam_supply_uv[i]);
			return -EINVAL;
		}
	}

	if (cam->power_off_time && off >= 0 && off < CAM_MIN_OFF_MS)
		msleep(CAM_MIN_OFF_MS - off);

	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1500);

	for (i = 0; s[i].type != STEP_END; i++) {
		switch (s[i].type) {
		case STEP_SUPPLY:
			ret = regulator_enable(cam->supplies[s[i].supply].consumer);
			break;
		case STEP_CLOCK:
			ret = clk_prepare_enable(cam->mclk);
			break;
		default:
			gpiod_set_value_cansleep(cam->reset, 0);
			break;
		}
		if (ret) {
			dev_err(dev, "power-on step %d failed: %d\n", i, ret);
			cam_power_down(cam, i);
			return ret;
		}
		fsleep(s[i].delay_ms * 1000 + 300);
	}
	usleep_range(5000, 6000);

	return 0;
}

static int cam_power_off(struct device *dev)
{
	struct cam *cam = to_cam(dev_get_drvdata(dev));
	int n = 0;

	while (cam->variant->power_on[n].type != STEP_END)
		n++;
	cam_power_down(cam, n);

	return 0;
}

static void cam_write_table(struct cam *cam, const struct reg_pair *r,
			    unsigned int n, int *err)
{
	bool wide = cam->variant->val_bits == 16;

	for (; n-- && !*err; r++) {
		cci_write(cam->regmap, wide ? CCI_REG16(r->reg) : CCI_REG8(r->reg),
			  r->val, err);
		/* OmniVision software reset */
		if (!wide && r->reg == 0x0103)
			usleep_range(5000, 6000);
	}
}

static int cam_identify(struct cam *cam)
{
	const struct cam_variant *v = cam->variant;
	u64 id = 0;
	int ret;

	ret = cci_read(cam->regmap, v->id_reg, &id, NULL);
	/* The CCI resets itself after a timeout; one retry recovers it. */
	if (ret == -ETIMEDOUT)
		ret = cci_read(cam->regmap, v->id_reg, &id, NULL);
	if (ret)
		return dev_err_probe(cam->dev, ret, "failed to read chip ID\n");
	if (id != v->id)
		return dev_err_probe(cam->dev, -ENODEV, "chip ID %#llx, expected %#x\n",
				     id, v->id);

	return 0;
}

static int cam_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct cam *cam = container_of(ctrl->handler, struct cam, ctrls);
	const struct cam_variant *v = cam->variant;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 max = cam->mode->height + ctrl->val - v->exposure_margin;

		ret = __v4l2_ctrl_modify_range(cam->exposure, v->exposure_min, max, 1,
					       max);
		if (ret)
			return ret;
	}

	/* Registers are written when streaming starts. */
	if (pm_runtime_get_if_in_use(cam->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		if (v->exposure_hi_reg)
			cci_write(cam->regmap, v->exposure_hi_reg, ctrl->val >> 16, &ret);
		cci_write(cam->regmap, v->exposure_reg,
			  v->exposure_hi_reg ? ctrl->val & 0xffff : ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(cam->regmap, v->gain_reg, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(cam->regmap, v->vts_reg, cam->mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(cam->dev);

	return ret;
}

static const struct v4l2_ctrl_ops cam_ctrl_ops = {
	.s_ctrl = cam_set_ctrl,
};

static int cam_init_controls(struct cam *cam)
{
	const struct cam_variant *v = cam->variant;
	const struct cam_mode *m = cam->mode;
	struct v4l2_ctrl_handler *hdl = &cam->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 hblank = m->hts - m->width, vblank = cam_default_vblank(m);
	u32 max_exposure = m->height + vblank - v->exposure_margin;
	u64 max_rate = 0;
	unsigned int i;
	int ret;

	ret = v4l2_fwnode_device_parse(cam->dev, &props);
	if (ret)
		return ret;

	for (i = 0; i < v->num_modes; i++)
		max_rate = max(max_rate, v->modes[i].pixel_rate);

	v4l2_ctrl_handler_init(hdl, 8);
	cam->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						v->num_link_freqs - 1, m->link_freq,
						v->link_freqs);
	if (cam->link_freq)
		cam->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	cam->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, 1,
					    max_rate, 1, m->pixel_rate);
	cam->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK, hblank, hblank,
					1, hblank);
	if (cam->hblank)
		cam->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	cam->vblank = v4l2_ctrl_new_std(hdl, &cam_ctrl_ops, V4L2_CID_VBLANK,
					m->vts - m->height, v->vts_max - m->height, 1, vblank);
	cam->exposure = v4l2_ctrl_new_std(hdl, &cam_ctrl_ops, V4L2_CID_EXPOSURE,
					  v->exposure_min, max_exposure, 1, max_exposure);
	v4l2_ctrl_new_std(hdl, &cam_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, v->gain_min,
			  v->gain_max, 1, v->gain_default);
	v4l2_ctrl_new_fwnode_properties(hdl, &cam_ctrl_ops, &props);
	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return dev_err_probe(cam->dev, ret, "control init failed\n");
	}
	cam->sd.ctrl_handler = hdl;

	return 0;
}

static int cam_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      u32 pad, u64 streams_mask)
{
	struct cam *cam = to_cam(sd);
	const struct cam_variant *v = cam->variant;
	int ret;

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret < 0)
		return ret;

	ret = cam_identify(cam);
	if (ret)
		goto err;

	/* Only once after power-on: the HI1336 sends no more frames otherwise. */
	if (!cam->initialized)
		cam_write_table(cam, v->init, v->num_init, &ret);
	/* Upright on this phone, the published table is for one turned by 180 degrees. */
	if (v == &hi1336)
		cci_write(cam->regmap, CCI_REG16(0x0202), 0x0100, &ret);
	cam_write_table(cam, cam->mode->regs, cam->mode->num_regs, &ret);
	cam_write_table(cam, cam->mode->crop_regs, cam->mode->num_crop_regs, &ret);
	if (cam->mode->single_gain)
		cam_write_table(cam, ov50a_single_gain, ARRAY_SIZE(ov50a_single_gain), &ret);
	if (ret) {
		dev_err(cam->dev, "failed to write settings: %d\n", ret);
		goto err;
	}
	cam->initialized = true;
	ret = __v4l2_ctrl_handler_setup(sd->ctrl_handler);
	cci_write(cam->regmap, v->stream_reg, v->stream_on, &ret);
	if (ret)
		goto err;

	return 0;
err:
	pm_runtime_put_autosuspend(cam->dev);
	return ret;
}

static int cam_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			       u32 pad, u64 streams_mask)
{
	struct cam *cam = to_cam(sd);
	int ret;

	ret = cci_write(cam->regmap, cam->variant->stream_reg, 0, NULL);
	if (ret)
		dev_err(cam->dev, "failed to stop streaming: %d\n", ret);
	/* Let the current frame end, at up to 40 ms each. */
	fsleep(40000);
	pm_runtime_put_autosuspend(cam->dev);

	return ret;
}

static void cam_fill_format(struct cam *cam, const struct cam_mode *m,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = m->width;
	fmt->height = m->height;
	fmt->code = cam->variant->code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int cam_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = to_cam(sd)->variant->code;

	return 0;
}

static int cam_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			       struct v4l2_subdev_frame_size_enum *fse)
{
	const struct cam_variant *v = to_cam(sd)->variant;

	if (fse->index >= cam_num_modes(v) || fse->code != v->code)
		return -EINVAL;
	fse->min_width = v->modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = v->modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int cam_set_mode(struct cam *cam, const struct cam_mode *m, u32 vblank)
{
	const struct cam_variant *v = cam->variant;
	u32 hblank = m->hts - m->width;
	u32 max_exposure = m->height + vblank - v->exposure_margin;
	int ret;

	cam->mode = m;
	ret = __v4l2_ctrl_s_ctrl(cam->link_freq, m->link_freq);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl_int64(cam->pixel_rate, m->pixel_rate);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(cam->hblank, hblank, hblank, 1, hblank);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(cam->vblank, m->vts - m->height,
					       v->vts_max - m->height, 1,
					       cam_default_vblank(m));
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(cam->vblank, vblank);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(cam->exposure, v->exposure_min,
					       max_exposure, 1, max_exposure);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(cam->exposure, max_exposure);

	return ret;
}

static int cam_set_format(struct v4l2_subdev *sd, const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state, struct v4l2_subdev_format *fmt)
{
	struct cam *cam = to_cam(sd);
	const struct cam_variant *v = cam->variant;
	const struct cam_mode *m;

	m = v4l2_find_nearest_size(v->modes, cam_num_modes(v), width, height,
				   fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	cam_fill_format(cam, m, &fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || m == cam->mode)
		return 0;

	return cam_set_mode(cam, m, cam_default_vblank(m));
}

/* Highest frame rate of a mode in 1/1000 fps */
static u64 cam_mode_max_mfps(const struct cam_mode *m)
{
	return div_u64(m->pixel_rate * 1000, m->hts * m->vts);
}

static int cam_enum_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_interval_enum *fie)
{
	const struct cam_variant *v = to_cam(sd)->variant;
	unsigned int i, n = 0;

	if (fie->code != v->code)
		return -EINVAL;
	for (i = 0; i < v->num_modes; i++) {
		if (v->modes[i].width != fie->width || v->modes[i].height != fie->height)
			continue;
		if (n++ < fie->index)
			continue;
		fie->interval.numerator = 1000;
		fie->interval.denominator = cam_mode_max_mfps(&v->modes[i]);
		return 0;
	}

	return -EINVAL;
}

static int cam_get_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_interval *fi)
{
	struct cam *cam = to_cam(sd);

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;
	fi->interval.numerator = 1000;
	fi->interval.denominator = div_u64(cam->mode->pixel_rate * 1000,
					   cam->mode->hts *
					   (cam->mode->height + cam->vblank->val));

	return 0;
}

static int cam_set_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_interval *fi)
{
	struct cam *cam = to_cam(sd);
	const struct cam_variant *v = cam->variant;
	const struct cam_mode *m = NULL;
	u64 mfps, vts;
	unsigned int i;
	int ret;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;
	if (v4l2_subdev_is_streaming(sd))
		return -EBUSY;
	if (!fi->interval.numerator || !fi->interval.denominator)
		mfps = 30000;
	else
		mfps = div_u64((u64)fi->interval.denominator * 1000, fi->interval.numerator);
	if (!mfps)
		mfps = 1;

	/* First mode of this size that is fast enough, within 0.5 %, else the fastest */
	for (i = 0; i < v->num_modes; i++) {
		if (v->modes[i].width != cam->mode->width ||
		    v->modes[i].height != cam->mode->height)
			continue;
		if (m && cam_mode_max_mfps(m) >= mfps - mfps / 200)
			break;
		m = &v->modes[i];
	}

	vts = div64_u64(m->pixel_rate * 1000, m->hts * mfps);
	vts = clamp_t(u64, vts, m->vts, v->vts_max);
	ret = cam_set_mode(cam, m, vts - m->height);
	if (ret)
		return ret;

	return cam_get_frame_interval(sd, state, fi);
}

static int cam_get_selection(struct v4l2_subdev *sd, const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state, struct v4l2_subdev_selection *sel)
{
	struct cam *cam = to_cam(sd);
	unsigned int i;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect){};
		for (i = 0; i < cam->variant->num_modes; i++) {
			sel->r.width = max(sel->r.width, cam->variant->modes[i].width);
			sel->r.height = max(sel->r.height, cam->variant->modes[i].height);
		}
		return 0;
	}

	return -EINVAL;
}

static int cam_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct cam *cam = to_cam(sd);

	cam_fill_format(cam, &cam->variant->modes[0], v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops cam_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static int cam_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
			      struct v4l2_mbus_frame_desc *fd)
{
	struct cam *cam = to_cam(sd);
	struct v4l2_subdev_state *state;
	unsigned int i;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = cam->mode->phase_data ? 2 : 1;
	v4l2_subdev_unlock_state(state);

	/* The picture and then the phase data, each on its own channel. */
	for (i = 0; i < fd->num_entries; i++) {
		fd->entry[i].stream = i;
		fd->entry[i].pixelcode = cam->variant->code;
		fd->entry[i].bus.csi2.vc = i;
		fd->entry[i].bus.csi2.dt = MIPI_CSI2_DT_RAW10;
	}

	return 0;
}

static const struct v4l2_subdev_pad_ops cam_pad_ops = {
	.enum_mbus_code = cam_enum_mbus_code,
	.enum_frame_size = cam_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = cam_set_format,
	.enum_frame_interval = cam_enum_frame_interval,
	.get_frame_interval = cam_get_frame_interval,
	.set_frame_interval = cam_set_frame_interval,
	.get_selection = cam_get_selection,
	.get_frame_desc = cam_get_frame_desc,
	.enable_streams = cam_enable_streams,
	.disable_streams = cam_disable_streams,
};

static const struct v4l2_subdev_ops cam_subdev_ops = {
	.video = &cam_video_ops,
	.pad = &cam_pad_ops,
};

static const struct v4l2_subdev_internal_ops cam_internal_ops = {
	.init_state = cam_init_state,
};

static int cam_parse_endpoint(struct cam *cam)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = cam->variant->bus_type };
	struct fwnode_handle *fwnode;
	unsigned long bitmap;
	int ret;

	fwnode = fwnode_graph_get_endpoint_by_id(dev_fwnode(cam->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!fwnode)
		return dev_err_probe(cam->dev, -EINVAL, "missing endpoint\n");
	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return dev_err_probe(cam->dev, ret, "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != cam->variant->num_lanes)
		ret = dev_err_probe(cam->dev, -EINVAL, "%u lanes, need %u\n",
				    ep.bus.mipi_csi2.num_data_lanes, cam->variant->num_lanes);
	else
		ret = v4l2_link_freq_to_bitmap(cam->dev, ep.link_frequencies,
					       ep.nr_of_link_frequencies,
					       cam->variant->link_freqs,
					       cam->variant->num_link_freqs, &bitmap);
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int cam_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cam *cam;
	unsigned int i;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	cam->variant = device_get_match_data(dev);
	if (!cam->variant)
		return -ENODEV;
	cam->mode = &cam->variant->modes[0];

	v4l2_i2c_subdev_init(&cam->sd, client, &cam_subdev_ops);
	v4l2_i2c_subdev_set_name(&cam->sd, client, cam->variant->name, NULL);

	ret = cam_parse_endpoint(cam);
	if (ret)
		return ret;

	cam->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(cam->regmap))
		return dev_err_probe(dev, PTR_ERR(cam->regmap), "failed to init CCI\n");

	cam->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(cam->mclk))
		return dev_err_probe(dev, PTR_ERR(cam->mclk), "failed to get clock\n");
	if (clk_get_rate(cam->mclk) != CAM_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "clock %lu Hz unsupported\n",
				     clk_get_rate(cam->mclk));

	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cam->reset))
		return dev_err_probe(dev, PTR_ERR(cam->reset), "failed to get reset GPIO\n");

	for (i = 0; i < CAM_NUM_SUPPLIES; i++)
		cam->supplies[i].supply = cam_supply_names[i];
	ret = devm_regulator_bulk_get(dev, CAM_NUM_SUPPLIES, cam->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = cam_power_on(dev);
	if (ret)
		return ret;
	ret = cam_identify(cam);
	if (ret)
		goto err_power;
	ret = cam_init_controls(cam);
	if (ret)
		goto err_power;

	cam->sd.internal_ops = &cam_internal_ops;
	cam->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	cam->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	cam->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&cam->sd.entity, 1, &cam->pad);
	if (ret)
		goto err_ctrls;
	cam->sd.state_lock = cam->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&cam->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, CAM_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&cam->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_pm;
	}
	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	v4l2_subdev_cleanup(&cam->sd);
err_entity:
	media_entity_cleanup(&cam->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&cam->ctrls);
err_power:
	cam_power_off(dev);
	return ret;
}

static void cam_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct cam *cam = to_cam(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&cam->ctrls);
	pm_runtime_dont_use_autosuspend(cam->dev);
	pm_runtime_disable(cam->dev);
	if (!pm_runtime_status_suspended(cam->dev))
		cam_power_off(cam->dev);
	pm_runtime_set_suspended(cam->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(cam_pm_ops, cam_power_off, cam_power_on, NULL);

static const struct of_device_id cam_of_match[] = {
	{ .compatible = "hynix,hi1336", .data = &hi1336 },
	{ .compatible = "ovti,ov32b40", .data = &ov32b40 },
	{ .compatible = "ovti,ov50a", .data = &ov50a },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, cam_of_match);

static struct i2c_driver cam_driver = {
	.driver = {
		.name = "bronco-cam",
		.of_match_table = cam_of_match,
		.pm = pm_sleep_ptr(&cam_pm_ops),
	},
	.probe = cam_probe,
	.remove = cam_remove,
};
module_i2c_driver(cam_driver);

MODULE_DESCRIPTION("HI1336, OV32B40 and OV50A camera sensors");
MODULE_LICENSE("GPL");
