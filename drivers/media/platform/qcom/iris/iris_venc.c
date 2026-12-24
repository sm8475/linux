// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2025 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/soc/qcom/ubwc.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>

#include "iris_buffer.h"
#include "iris_common.h"
#include "iris_ctrls.h"
#include "iris_instance.h"
#include "iris_power.h"
#include "iris_venc.h"
#include "iris_vpu_buffer.h"

int iris_venc_inst_init(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;
	struct v4l2_format *f;

	inst->fmt_src = kzalloc_obj(*inst->fmt_src);
	inst->fmt_dst = kzalloc_obj(*inst->fmt_dst);
	if (!inst->fmt_src || !inst->fmt_dst) {
		kfree(inst->fmt_src);
		kfree(inst->fmt_dst);
		return -ENOMEM;
	}

	f = inst->fmt_dst;
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	f->fmt.pix_mp.width = DEFAULT_WIDTH;
	f->fmt.pix_mp.height = DEFAULT_HEIGHT;
	f->fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
	inst->codec = f->fmt.pix_mp.pixelformat;
	f->fmt.pix_mp.num_planes = 1;
	f->fmt.pix_mp.plane_fmt[0].bytesperline = 0;
	f->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_OUTPUT);
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	inst->buffers[BUF_OUTPUT].min_count = iris_vpu_buf_count(inst, BUF_OUTPUT);
	inst->buffers[BUF_OUTPUT].size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	f = inst->fmt_src;
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	f->fmt.pix_mp.width = ALIGN(DEFAULT_WIDTH, 128);
	f->fmt.pix_mp.height = ALIGN(DEFAULT_HEIGHT, 32);
	f->fmt.pix_mp.num_planes = 1;
	f->fmt.pix_mp.plane_fmt[0].bytesperline = ALIGN(DEFAULT_WIDTH, 128);
	f->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_INPUT);
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	inst->buffers[BUF_INPUT].min_count = iris_vpu_buf_count(inst, BUF_INPUT);
	inst->buffers[BUF_INPUT].size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	inst->crop.left = 0;
	inst->crop.top = 0;
	inst->crop.width = DEFAULT_WIDTH;
	inst->crop.height = DEFAULT_HEIGHT;

	inst->operating_rate = DEFAULT_FPS;
	inst->frame_rate = DEFAULT_FPS;

	inst->enc_raw_width = DEFAULT_WIDTH;
	inst->enc_raw_height = DEFAULT_HEIGHT;
	inst->enc_scale_width = DEFAULT_WIDTH;
	inst->enc_scale_height = DEFAULT_HEIGHT;

	memcpy(&inst->fw_caps[0], &core->inst_fw_caps_enc[0],
	       INST_FW_CAP_MAX * sizeof(struct platform_inst_fw_cap));

	return iris_ctrls_init(inst);
}

static const u32 iris_venc_formats_cap[] = {
	V4L2_PIX_FMT_H264,
	V4L2_PIX_FMT_HEVC,
};

static const u32 iris_venc_formats_out[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_QC08C,
};

static const u32 iris_venc_formats_noubwc_out[] = {
	V4L2_PIX_FMT_NV12,
};

static bool check_format(struct iris_inst *inst, u32 pixfmt, u32 type)
{
	const struct qcom_ubwc_cfg_data *ubwc = inst->core->ubwc_cfg;
	unsigned int size, i;
	const u32 *fmt;

	switch (type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		if (ubwc->ubwc_enc_version) {
			fmt = iris_venc_formats_out;
			size = ARRAY_SIZE(iris_venc_formats_out);
		} else {
			fmt = iris_venc_formats_noubwc_out;
			size = ARRAY_SIZE(iris_venc_formats_noubwc_out);
		}
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt = iris_venc_formats_cap;
		size = ARRAY_SIZE(iris_venc_formats_cap);
		break;
	default:
		return false;
	}

	for (i = 0; i < size; i++) {
		if (fmt[i] == pixfmt)
			return true;
	}

	return false;
}

static u32 find_format_by_index(struct iris_inst *inst, u32 index, u32 type)
{
	const struct qcom_ubwc_cfg_data *ubwc = inst->core->ubwc_cfg;
	unsigned int size;
	const u32 *fmt;

	switch (type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		if (ubwc->ubwc_enc_version) {
			fmt = iris_venc_formats_out;
			size = ARRAY_SIZE(iris_venc_formats_out);
		} else {
			fmt = iris_venc_formats_noubwc_out;
			size = ARRAY_SIZE(iris_venc_formats_noubwc_out);
		}
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt = iris_venc_formats_cap;
		size = ARRAY_SIZE(iris_venc_formats_cap);
		break;
	default:
		return 0;
	}

	if (index >= size)
		return 0;

	return fmt[index];
}

int iris_venc_enum_fmt(struct iris_inst *inst, struct v4l2_fmtdesc *f)
{
	u32 fmt;

	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		fmt = find_format_by_index(inst, f->index, f->type);
		if (!fmt)
			return -EINVAL;

		f->pixelformat = fmt;
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt = find_format_by_index(inst, f->index, f->type);
		if (!fmt)
			return -EINVAL;

		f->pixelformat = fmt;
		f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_ENC_CAP_FRAME_INTERVAL;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

int iris_venc_try_fmt(struct iris_inst *inst, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pixmp = &f->fmt.pix_mp;
	struct v4l2_format *f_inst;
	bool supported;

	memset(pixmp->reserved, 0, sizeof(pixmp->reserved));
	supported = check_format(inst, pixmp->pixelformat, f->type);
	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		if (!supported) {
			f_inst = inst->fmt_src;
			f->fmt.pix_mp.width = f_inst->fmt.pix_mp.width;
			f->fmt.pix_mp.height = f_inst->fmt.pix_mp.height;
			f->fmt.pix_mp.pixelformat = f_inst->fmt.pix_mp.pixelformat;
		}
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		if (!supported) {
			f_inst = inst->fmt_dst;
			f->fmt.pix_mp.width = f_inst->fmt.pix_mp.width;
			f->fmt.pix_mp.height = f_inst->fmt.pix_mp.height;
			f->fmt.pix_mp.pixelformat = f_inst->fmt.pix_mp.pixelformat;
		}
		break;
	default:
		return -EINVAL;
	}

	if (pixmp->field == V4L2_FIELD_ANY)
		pixmp->field = V4L2_FIELD_NONE;

	pixmp->num_planes = 1;

	return 0;
}

struct iris2_level_limit {
	u32 picture;
	u32 per_second;
	u8 level;
};

/* Annex A limits in macroblocks (AVC) or luma samples (HEVC). */
static const struct iris2_level_limit iris2_avc_levels[] = {
	{     99,    1485, V4L2_MPEG_VIDEO_H264_LEVEL_1_0 },
	{    396,    3000, V4L2_MPEG_VIDEO_H264_LEVEL_1_1 },
	{    396,    6000, V4L2_MPEG_VIDEO_H264_LEVEL_1_2 },
	{    396,   11880, V4L2_MPEG_VIDEO_H264_LEVEL_1_3 },
	{    792,   19800, V4L2_MPEG_VIDEO_H264_LEVEL_2_1 },
	{   1620,   20250, V4L2_MPEG_VIDEO_H264_LEVEL_2_2 },
	{   1620,   40500, V4L2_MPEG_VIDEO_H264_LEVEL_3_0 },
	{   3600,  108000, V4L2_MPEG_VIDEO_H264_LEVEL_3_1 },
	{   5120,  216000, V4L2_MPEG_VIDEO_H264_LEVEL_3_2 },
	{   8192,  245760, V4L2_MPEG_VIDEO_H264_LEVEL_4_0 },
	{   8704,  522240, V4L2_MPEG_VIDEO_H264_LEVEL_4_2 },
	{  22080,  589824, V4L2_MPEG_VIDEO_H264_LEVEL_5_0 },
	{  36864,  983040, V4L2_MPEG_VIDEO_H264_LEVEL_5_1 },
	{  36864, 2073600, V4L2_MPEG_VIDEO_H264_LEVEL_5_2 },
	{ 139264, 4177920, V4L2_MPEG_VIDEO_H264_LEVEL_6_0 },
};

static const struct iris2_level_limit iris2_hevc_levels[] = {
	{    36864,     552960, V4L2_MPEG_VIDEO_HEVC_LEVEL_1 },
	{   122880,    3686400, V4L2_MPEG_VIDEO_HEVC_LEVEL_2 },
	{   245760,    7372800, V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1 },
	{   552960,   16588800, V4L2_MPEG_VIDEO_HEVC_LEVEL_3 },
	{   983040,   33177600, V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1 },
	{  2228224,   66846720, V4L2_MPEG_VIDEO_HEVC_LEVEL_4 },
	{  2228224,  133693440, V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1 },
	{  8912896,  267386880, V4L2_MPEG_VIDEO_HEVC_LEVEL_5 },
	{  8912896,  534773760, V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1 },
	{  8912896, 1069547520, V4L2_MPEG_VIDEO_HEVC_LEVEL_5_2 },
	{ 35651584, 1069547520, V4L2_MPEG_VIDEO_HEVC_LEVEL_6 },
	{ 35651584, 2139095040, V4L2_MPEG_VIDEO_HEVC_LEVEL_6_1 },
	{ 35651584, 4278190080U, V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2 },
};

/*
 * GStreamer may pick the lowest level before S_FMT. Use the same coded
 * dimensions as HFI, excluding the raw queue's extra stride padding.
 * Preserve a higher explicit level and never rewrite a running SPS.
 */
static int iris2_update_level(struct iris_inst *inst, u32 fps, bool final)
{
	const struct iris2_level_limit *limits;
	struct v4l2_ctrl *ctrl;
	u32 w, h, min_size, n, i, id, cap;
	u64 rate;

	if (!iris2_encoder(inst))
		return 0;

	switch (inst->codec) {
	case V4L2_PIX_FMT_H264:
		w = DIV_ROUND_UP(inst->enc_scale_width, 16);
		h = DIV_ROUND_UP(inst->enc_scale_height, 16);
		limits = iris2_avc_levels;
		n = ARRAY_SIZE(iris2_avc_levels);
		id = V4L2_CID_MPEG_VIDEO_H264_LEVEL;
		cap = LEVEL_H264;
		break;
	case V4L2_PIX_FMT_HEVC:
		w = ALIGN(inst->enc_scale_width, 32);
		h = ALIGN(inst->enc_scale_height, 32);
		limits = iris2_hevc_levels;
		n = ARRAY_SIZE(iris2_hevc_levels);
		id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL;
		cap = LEVEL_HEVC;
		break;
	default:
		return 0;
	}

	rate = (u64)w * h * fps;
	min_size = max(w * h, DIV_ROUND_UP(max(w, h) * max(w, h), 8U));
	for (i = 0; i < n; i++) {
		if (limits[i].picture >= min_size && limits[i].per_second >= rate)
			break;
	}

	/* Geometry and rate may arrive in either order. */
	if (i == n)
		return final ? -ERANGE : 0;

	if (final || vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx)))
		return inst->fw_caps[cap].value >= limits[i].level ? 0 : -ERANGE;

	ctrl = v4l2_ctrl_find(&inst->ctrl_handler, id);
	if (!ctrl)
		return -EINVAL;

	return v4l2_ctrl_modify_range(ctrl, limits[i].level, ctrl->maximum,
				      ctrl->menu_skip_mask, limits[i].level);
}

static int iris_venc_s_fmt_output(struct iris_inst *inst, struct v4l2_format *f)
{
	struct v4l2_format *fmt;
	u32 codec_align;
	bool supported;

	iris_venc_try_fmt(inst, f);

	supported = check_format(inst, f->fmt.pix_mp.pixelformat, f->type);
	if (!supported)
		return -EINVAL;

	codec_align = (f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_HEVC) ? 32 : 16;

	fmt = inst->fmt_dst;
	fmt->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	/*
	 * If output format size != input format size,
	 * it is considered a scaling case,
	 * and the scaled size needs to be saved.
	 */
	if (f->fmt.pix_mp.width != inst->fmt_src->fmt.pix_mp.width ||
	    f->fmt.pix_mp.height != inst->fmt_src->fmt.pix_mp.height) {
		inst->enc_scale_width = f->fmt.pix_mp.width;
		inst->enc_scale_height = f->fmt.pix_mp.height;
		fmt->fmt.pix_mp.width = ALIGN(f->fmt.pix_mp.width, codec_align);
		fmt->fmt.pix_mp.height = ALIGN(f->fmt.pix_mp.height, codec_align);
	}
	fmt->fmt.pix_mp.num_planes = 1;
	fmt->fmt.pix_mp.plane_fmt[0].bytesperline = 0;
	fmt->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_OUTPUT);

	if (f->fmt.pix_mp.colorspace != V4L2_COLORSPACE_DEFAULT &&
	    f->fmt.pix_mp.colorspace != V4L2_COLORSPACE_REC709)
		f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_DEFAULT;
	fmt->fmt.pix_mp.colorspace = f->fmt.pix_mp.colorspace;
	fmt->fmt.pix_mp.xfer_func = f->fmt.pix_mp.xfer_func;
	fmt->fmt.pix_mp.ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	fmt->fmt.pix_mp.quantization = f->fmt.pix_mp.quantization;

	inst->buffers[BUF_OUTPUT].min_count = iris_vpu_buf_count(inst, BUF_OUTPUT);
	inst->buffers[BUF_OUTPUT].size = fmt->fmt.pix_mp.plane_fmt[0].sizeimage;
	fmt->fmt.pix_mp.pixelformat = f->fmt.pix_mp.pixelformat;
	inst->codec = f->fmt.pix_mp.pixelformat;
	memcpy(f, fmt, sizeof(struct v4l2_format));

	return iris2_update_level(inst, inst->frame_rate, false);
}

static int iris_venc_s_fmt_input(struct iris_inst *inst, struct v4l2_format *f)
{
	struct v4l2_format *fmt, *output_fmt;
	int ret;

	iris_venc_try_fmt(inst, f);

	if (!check_format(inst, f->fmt.pix_mp.pixelformat, f->type))
		return -EINVAL;

	fmt = inst->fmt_src;
	fmt->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	fmt->fmt.pix_mp.width = ALIGN(f->fmt.pix_mp.width, 128);
	fmt->fmt.pix_mp.height = ALIGN(f->fmt.pix_mp.height, 32);
	fmt->fmt.pix_mp.num_planes = 1;
	fmt->fmt.pix_mp.pixelformat = f->fmt.pix_mp.pixelformat;
	fmt->fmt.pix_mp.plane_fmt[0].bytesperline = ALIGN(f->fmt.pix_mp.width, 128);
	fmt->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_INPUT);

	fmt->fmt.pix_mp.colorspace = f->fmt.pix_mp.colorspace;
	fmt->fmt.pix_mp.xfer_func = f->fmt.pix_mp.xfer_func;
	fmt->fmt.pix_mp.ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	fmt->fmt.pix_mp.quantization = f->fmt.pix_mp.quantization;

	output_fmt = inst->fmt_dst;
	output_fmt->fmt.pix_mp.width = fmt->fmt.pix_mp.width;
	output_fmt->fmt.pix_mp.height = fmt->fmt.pix_mp.height;
	output_fmt->fmt.pix_mp.colorspace = fmt->fmt.pix_mp.colorspace;
	output_fmt->fmt.pix_mp.xfer_func = fmt->fmt.pix_mp.xfer_func;
	output_fmt->fmt.pix_mp.ycbcr_enc = fmt->fmt.pix_mp.ycbcr_enc;
	output_fmt->fmt.pix_mp.quantization = fmt->fmt.pix_mp.quantization;

	inst->buffers[BUF_INPUT].min_count = iris_vpu_buf_count(inst, BUF_INPUT);
	inst->buffers[BUF_INPUT].size = fmt->fmt.pix_mp.plane_fmt[0].sizeimage;

	inst->enc_raw_width = f->fmt.pix_mp.width;
	inst->enc_raw_height = f->fmt.pix_mp.height;
	inst->enc_scale_width = f->fmt.pix_mp.width;
	inst->enc_scale_height = f->fmt.pix_mp.height;

	if (f->fmt.pix_mp.width != inst->crop.width ||
	    f->fmt.pix_mp.height != inst->crop.height) {
		inst->crop.top = 0;
		inst->crop.left = 0;
		inst->crop.width = fmt->fmt.pix_mp.width;
		inst->crop.height = fmt->fmt.pix_mp.height;

		ret = iris_venc_s_fmt_output(inst, output_fmt);
	} else {
		ret = iris2_update_level(inst, inst->frame_rate, false);
	}

	memcpy(f, fmt, sizeof(struct v4l2_format));

	return ret;
}

int iris_venc_s_fmt(struct iris_inst *inst, struct v4l2_format *f)
{
	struct vb2_queue *q;

	q = v4l2_m2m_get_vq(inst->m2m_ctx, f->type);

	if (vb2_is_busy(q))
		return -EBUSY;

	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		return iris_venc_s_fmt_input(inst, f);
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		return iris_venc_s_fmt_output(inst, f);
	default:
		return -EINVAL;
	}
}

int iris_venc_validate_format(struct iris_inst *inst, u32 pixelformat)
{
	bool supported;

	supported = check_format(inst, pixelformat, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (!supported)
		supported = check_format(inst, pixelformat, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	return supported ? 0 : -EINVAL;
}

int iris_venc_subscribe_event(struct iris_inst *inst,
			      const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(&inst->fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(&inst->fh, sub);
	default:
		return -EINVAL;
	}
}

int iris_venc_s_selection(struct iris_inst *inst, struct v4l2_selection *s)
{
	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r.left = 0;
		s->r.top = 0;

		if (s->r.width > inst->fmt_src->fmt.pix_mp.width ||
		    s->r.height > inst->fmt_src->fmt.pix_mp.height)
			return -EINVAL;

		inst->crop.left = s->r.left;
		inst->crop.top = s->r.top;
		inst->crop.width = s->r.width;
		inst->crop.height = s->r.height;
		inst->fmt_dst->fmt.pix_mp.width = inst->crop.width;
		inst->fmt_dst->fmt.pix_mp.height = inst->crop.height;
		return iris_venc_s_fmt_output(inst, inst->fmt_dst);
	default:
		return -EINVAL;
	}
}

int iris_venc_s_param(struct iris_inst *inst, struct v4l2_streamparm *s_parm)
{
	struct platform_inst_caps *caps = inst->core->iris_platform_data->inst_caps;
	struct vb2_queue *src_q = v4l2_m2m_get_src_vq(inst->m2m_ctx);
	struct vb2_queue *dst_q = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
	struct v4l2_fract *timeperframe = NULL;
	bool is_frame_rate = false;
	u32 fps, max_rate, other_rate;
	int ret;

	if (s_parm->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		timeperframe = &s_parm->parm.output.timeperframe;
		max_rate = caps->max_operating_rate;
		s_parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	} else {
		timeperframe = &s_parm->parm.capture.timeperframe;
		is_frame_rate = true;
		max_rate = caps->max_frame_rate;
		s_parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	}

	if (!timeperframe->denominator || !timeperframe->numerator) {
		if (!timeperframe->numerator)
			timeperframe->numerator = 1;
		if (!timeperframe->denominator)
			timeperframe->denominator = DEFAULT_FPS;
	}

	fps = timeperframe->denominator / timeperframe->numerator;
	if (!fps)
		return -EINVAL;

	if (fps > max_rate)
		return -ENOMEM;

	guard(mutex)(&inst->lock);
	/*
	 * Two encoders must not both spend the same remaining capacity.
	 * Keep core->lock out of the level control callback.
	 */
	guard(mutex)(&inst->core->rate_lock);

	if (iris2_encoder(inst) ? inst->prepared_queues :
	    vb2_is_streaming(is_frame_rate ? dst_q : src_q)) {
		ret = iris_check_core_mbpf(inst);
		if (ret)
			return ret;

		other_rate = is_frame_rate ? inst->operating_rate : inst->frame_rate;
		ret = iris_check_core_mbps(inst, max(fps, other_rate));
		if (ret)
			return ret;
	}

	if (is_frame_rate) {
		ret = iris2_update_level(inst, fps, vb2_is_streaming(src_q));
		if (ret)
			return ret;

		inst->frame_rate = fps;
	} else {
		inst->operating_rate = fps;
	}

	if (iris2_encoder(inst))
		iris2_update_mbps(inst);

	return 0;
}

int iris_venc_g_param(struct iris_inst *inst, struct v4l2_streamparm *s_parm)
{
	struct v4l2_fract *timeperframe = NULL;

	guard(mutex)(&inst->lock);

	if (s_parm->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		timeperframe = &s_parm->parm.output.timeperframe;
		timeperframe->numerator = 1;
		timeperframe->denominator = inst->operating_rate;
		s_parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	} else {
		timeperframe = &s_parm->parm.capture.timeperframe;
		timeperframe->numerator = 1;
		timeperframe->denominator = inst->frame_rate;
		s_parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	}

	return 0;
}

int iris_venc_streamon_input(struct iris_inst *inst)
{
	int ret;

	ret = iris2_update_level(inst, inst->frame_rate, true);
	if (ret)
		return ret;

	ret = iris_set_properties(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_alloc_and_queue_persist_bufs(inst, BUF_ARP);
	if (ret)
		return ret;

	iris_get_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	ret = iris_destroy_dequeued_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_create_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_queue_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	return iris_process_streamon_input(inst);
}

int iris_venc_streamon_output(struct iris_inst *inst)
{
	int ret;

	ret = iris_set_properties(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_alloc_and_queue_persist_bufs(inst, BUF_ARP);
	if (ret)
		return ret;

	iris_get_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	ret = iris_destroy_dequeued_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_create_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_queue_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_process_streamon_output(inst);
	if (ret)
		goto error;

	return ret;

error:
	iris_session_streamoff(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	return ret;
}

int iris_venc_qbuf(struct iris_inst *inst, struct vb2_v4l2_buffer *vbuf)
{
	struct iris_buffer *buf = to_iris_buffer(vbuf);
	struct vb2_buffer *vb2 = &vbuf->vb2_buf;
	struct vb2_queue *q;
	int ret;

	ret = iris_vb2_buffer_to_driver(vb2, buf);
	if (ret)
		return ret;

	if (buf->type == BUF_INPUT)
		iris_set_ts_metadata(inst, vbuf);

	q = v4l2_m2m_get_vq(inst->m2m_ctx, vb2->type);
	if (!vb2_is_streaming(q)) {
		buf->attr |= BUF_ATTR_DEFERRED;
		return 0;
	}

	iris_scale_power(inst);

	return iris_queue_buffer(inst, buf);
}

int iris_venc_start_cmd(struct iris_inst *inst)
{
	const struct iris_hfi_session_ops *hfi_ops = inst->hfi_session_ops;
	enum iris_inst_sub_state clear_sub_state = 0;
	struct vb2_queue *dst_vq;
	int ret;

	dst_vq = v4l2_m2m_get_dst_vq(inst->m2m_ctx);

	if (inst->sub_state & IRIS_INST_SUB_DRAIN &&
	    inst->sub_state & IRIS_INST_SUB_DRAIN_LAST) {
		vb2_clear_last_buffer_dequeued(dst_vq);
		clear_sub_state = IRIS_INST_SUB_DRAIN | IRIS_INST_SUB_DRAIN_LAST;
		if (inst->sub_state & IRIS_INST_SUB_INPUT_PAUSE) {
			if (hfi_ops->session_resume_drain) {
				ret = hfi_ops->session_resume_drain(inst,
					V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
				if (ret)
					return ret;
			}
			clear_sub_state |= IRIS_INST_SUB_INPUT_PAUSE;
		}
		if (inst->sub_state & IRIS_INST_SUB_OUTPUT_PAUSE) {
			if (hfi_ops->session_resume_drain) {
				ret = hfi_ops->session_resume_drain(inst,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
				if (ret)
					return ret;
			}
			clear_sub_state |= IRIS_INST_SUB_OUTPUT_PAUSE;
		}
	} else {
		dev_err(inst->core->dev, "start called before receiving last_flag\n");
		iris_inst_change_state(inst, IRIS_INST_ERROR);
		return -EBUSY;
	}

	inst->last_buffer_dequeued = false;

	return iris_inst_change_sub_state(inst, clear_sub_state, 0);
}

int iris_venc_stop_cmd(struct iris_inst *inst)
{
	const struct iris_hfi_session_ops *hfi_ops = inst->hfi_session_ops;
	int ret;

	ret = hfi_ops->session_drain(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_inst_change_sub_state(inst, 0, IRIS_INST_SUB_DRAIN);

	iris_scale_power(inst);

	return ret;
}
