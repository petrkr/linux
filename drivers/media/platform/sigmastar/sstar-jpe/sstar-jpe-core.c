// SPDX-License-Identifier: GPL-2.0-only
/*
 * SigmaStar JPEG encoder driver
 *
 * V4L2 memory-to-memory driver for the baseline JPEG encoder of the SigmaStar
 * SSC338Q. The raw frames are NV12 (4:2:0) or YUYV (4:2:2) in contiguous
 * memory, the engine writes the entropy coded data after a JPEG header the
 * driver puts at the start of the capture buffer.
 *
 * The engine does one frame at a time, a job is one frame of one context.
 *
 * Copyright (C) 2026 Petr Kracík <petrkr@petrkr.net>
 */

#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-jpeg.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "sstar-jpe.h"

#define SSTAR_JPE_TIMEOUT_MS		1000
#define SSTAR_JPE_DEFAULT_WIDTH		640
#define SSTAR_JPE_DEFAULT_HEIGHT	480
#define SSTAR_JPE_DEFAULT_QUALITY	75

/* The input pitch is in units of 16 pixels in a byte, 8 bits are available */
#define SSTAR_JPE_MAX_PITCH		(255 * 16)
/* The addresses of the planes are in units of 256 bytes */
#define SSTAR_JPE_PLANE_ALIGN		256
/* The pitch of NV12 is a multiple of 32 bytes, so a plane is 256 byte aligned */
#define SSTAR_JPE_PITCH_ALIGN		32

/**
 * struct sstar_jpe_fmt - a raw input format
 * @fourcc: V4L2 pixel format
 * @yuv420: chroma subsampling 4:2:0, else 4:2:2
 * @packed: one plane with the chroma interleaved, else luma and chroma planes
 * @step_height: coded height granularity
 */
struct sstar_jpe_fmt {
	u32 fourcc;
	bool yuv420;
	bool packed;
	unsigned int step_height;
};

static const struct sstar_jpe_fmt sstar_jpe_out_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.yuv420 = true,
		.step_height = 8,
	}, {
		.fourcc = V4L2_PIX_FMT_YUYV,
		.packed = true,
		.step_height = 2,
	},
};

/**
 * struct sstar_jpe_ctx - an open file
 * @fh: V4L2 file handle
 * @jpe: the encoder
 * @hdl: controls
 * @fmt: format of the raw frames
 * @width: coded width of the raw frames
 * @height: coded height of the raw frames
 * @bytesperline: line length of the raw frames
 * @sizeimage: size of a raw frame buffer
 * @crop: picture inside the coded frame, left and top are 0
 * @cap_sizeimage: size of a JPEG buffer
 * @quality: compression quality
 * @out_sequence: sequence number of the next raw frame
 * @cap_sequence: sequence number of the next JPEG frame
 */
struct sstar_jpe_ctx {
	struct v4l2_fh fh;
	struct sstar_jpe_dev *jpe;
	struct v4l2_ctrl_handler hdl;
	const struct sstar_jpe_fmt *fmt;
	unsigned int width;
	unsigned int height;
	unsigned int bytesperline;
	unsigned int sizeimage;
	struct v4l2_rect crop;
	unsigned int cap_sizeimage;
	unsigned int quality;
	unsigned int out_sequence;
	unsigned int cap_sequence;
};

static inline struct sstar_jpe_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct sstar_jpe_ctx, fh);
}

static const struct sstar_jpe_fmt *sstar_jpe_find_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sstar_jpe_out_fmts); i++)
		if (sstar_jpe_out_fmts[i].fourcc == fourcc)
			return &sstar_jpe_out_fmts[i];

	return NULL;
}

/* The engine reads whole MCUs, 16 lines of NV12 and 8 lines of YUYV */
static unsigned int sstar_jpe_sizeimage(const struct sstar_jpe_fmt *fmt, unsigned int bpl,
					unsigned int height)
{
	if (fmt->packed)
		return bpl * ALIGN(height, 8);

	return bpl * (height + ALIGN(height, 16) / 2);
}

static unsigned int sstar_jpe_cap_sizeimage(unsigned int width, unsigned int height)
{
	return SSTAR_JPE_HEADER_SIZE + width * height * 3 / 2;
}

/* The line length is in pixels / 16 in the engine, NV12 planes need to be 256 byte aligned */
static unsigned int sstar_jpe_min_bpl(const struct sstar_jpe_fmt *fmt, unsigned int width)
{
	if (fmt->packed)
		return ALIGN(width, 16) * 2;

	return ALIGN(width, SSTAR_JPE_PITCH_ALIGN);
}

static void sstar_jpe_frmsize(const struct sstar_jpe_dev *jpe, const struct sstar_jpe_fmt *fmt,
			      struct v4l2_frmsize_stepwise *s)
{
	s->min_width = jpe->soc->min_width;
	s->max_width = jpe->soc->max_width;
	s->step_width = 2;
	s->min_height = jpe->soc->min_height;
	s->max_height = jpe->soc->max_height;
	s->step_height = fmt ? fmt->step_height : 2;
}

/* ioctls */

static int sstar_jpe_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);

	strscpy(cap->driver, SSTAR_JPE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "SigmaStar JPEG encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(ctx->jpe->dev));

	return 0;
}

static int sstar_jpe_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(sstar_jpe_out_fmts))
		return -EINVAL;

	f->pixelformat = sstar_jpe_out_fmts[f->index].fourcc;

	return 0;
}

static int sstar_jpe_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_JPEG;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;

	return 0;
}

static int sstar_jpe_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fsize)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	const struct sstar_jpe_fmt *fmt = NULL;

	if (fsize->index)
		return -EINVAL;

	if (fsize->pixel_format != V4L2_PIX_FMT_JPEG) {
		fmt = sstar_jpe_find_fmt(fsize->pixel_format);
		if (!fmt)
			return -EINVAL;
	}

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	sstar_jpe_frmsize(ctx->jpe, fmt, &fsize->stepwise);

	return 0;
}

/* The colorspace is fixed: JPEG, and the sRGB equivalent of it for the raw frames */
static void sstar_jpe_fill_colorspace(struct v4l2_pix_format *pix, bool jpeg)
{
	pix->field = V4L2_FIELD_NONE;
	if (jpeg) {
		pix->colorspace = V4L2_COLORSPACE_JPEG;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	} else {
		pix->colorspace = V4L2_COLORSPACE_SRGB;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	}
}

static int sstar_jpe_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;

	pix->width = ctx->width;
	pix->height = ctx->height;
	pix->pixelformat = ctx->fmt->fourcc;
	pix->bytesperline = ctx->bytesperline;
	pix->sizeimage = ctx->sizeimage;
	sstar_jpe_fill_colorspace(pix, false);

	return 0;
}

static int sstar_jpe_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;

	pix->width = ctx->crop.width;
	pix->height = ctx->crop.height;
	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	pix->bytesperline = 0;
	pix->sizeimage = ctx->cap_sizeimage;
	sstar_jpe_fill_colorspace(pix, true);

	return 0;
}

static int sstar_jpe_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	const struct sstar_jpe_fmt *fmt = sstar_jpe_find_fmt(pix->pixelformat);
	struct v4l2_frmsize_stepwise s;
	unsigned int bpl, max_bpl;

	if (!fmt)
		fmt = &sstar_jpe_out_fmts[0];

	sstar_jpe_frmsize(ctx->jpe, fmt, &s);
	v4l2_apply_frmsize_constraints(&pix->width, &pix->height, &s);

	max_bpl = fmt->packed ? SSTAR_JPE_MAX_PITCH * 2 : SSTAR_JPE_MAX_PITCH;
	bpl = clamp(ALIGN(pix->bytesperline, SSTAR_JPE_PITCH_ALIGN),
		    sstar_jpe_min_bpl(fmt, pix->width), max_bpl);

	pix->pixelformat = fmt->fourcc;
	pix->bytesperline = bpl;
	pix->sizeimage = max(pix->sizeimage, sstar_jpe_sizeimage(fmt, bpl, pix->height));
	sstar_jpe_fill_colorspace(pix, false);

	return 0;
}

static int sstar_jpe_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;

	/* The JPEG is of the cropped picture, the size follows the raw frames */
	pix->width = ctx->crop.width;
	pix->height = ctx->crop.height;
	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	pix->bytesperline = 0;
	pix->sizeimage = max(pix->sizeimage, sstar_jpe_cap_sizeimage(pix->width, pix->height));
	sstar_jpe_fill_colorspace(pix, true);

	return 0;
}

static int sstar_jpe_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	ret = sstar_jpe_try_fmt_out(file, priv, f);
	if (ret)
		return ret;

	ctx->fmt = sstar_jpe_find_fmt(pix->pixelformat);
	ctx->width = pix->width;
	ctx->height = pix->height;
	ctx->bytesperline = pix->bytesperline;
	ctx->sizeimage = pix->sizeimage;
	ctx->crop = (struct v4l2_rect) {
		.width = pix->width,
		.height = pix->height,
	};
	ctx->cap_sizeimage = sstar_jpe_cap_sizeimage(pix->width, pix->height);

	return 0;
}

static int sstar_jpe_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	ret = sstar_jpe_try_fmt_cap(file, priv, f);
	if (ret)
		return ret;

	ctx->cap_sizeimage = f->fmt.pix.sizeimage;

	return 0;
}

static int sstar_jpe_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect) {
			.width = ctx->width,
			.height = ctx->height,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

/* The picture can be cropped at the right and bottom edge of the frame only */
static int sstar_jpe_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	unsigned int width, height;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	width = clamp(s->r.width, ctx->jpe->soc->min_width, ctx->width);
	height = clamp(s->r.height, ctx->jpe->soc->min_height, ctx->height);
	if (s->flags & V4L2_SEL_FLAG_GE) {
		width = ALIGN(width, 2);
		height = ALIGN(height, 2);
		if (width > ctx->width || height > ctx->height)
			return -ERANGE;
	} else {
		width = round_down(width, 2);
		height = round_down(height, 2);
	}
	if ((s->flags & V4L2_SEL_FLAG_LE) && (width > s->r.width || height > s->r.height))
		return -ERANGE;

	ctx->crop = (struct v4l2_rect) {
		.width = width,
		.height = height,
	};
	ctx->cap_sizeimage = sstar_jpe_cap_sizeimage(width, height);
	s->r = ctx->crop;

	return 0;
}

static const struct v4l2_event sstar_jpe_eos_event = {
	.type = V4L2_EVENT_EOS,
};

static int sstar_jpe_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

/* The encoder has no state, the stop command only ends the stream with a last buffer */
static int sstar_jpe_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, &ctx->fh, cmd);
	if (ret < 0)
		return ret;

	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, &ctx->fh, cmd);
	if (ret < 0)
		return ret;

	if (cmd->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &sstar_jpe_eos_event);

	if (cmd->cmd == V4L2_ENC_CMD_START && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));

	return 0;
}

static const struct v4l2_ioctl_ops sstar_jpe_ioctl_ops = {
	.vidioc_querycap = sstar_jpe_querycap,
	.vidioc_enum_fmt_vid_cap = sstar_jpe_enum_fmt_cap,
	.vidioc_enum_fmt_vid_out = sstar_jpe_enum_fmt_out,
	.vidioc_enum_framesizes = sstar_jpe_enum_framesizes,
	.vidioc_g_fmt_vid_cap = sstar_jpe_g_fmt_cap,
	.vidioc_g_fmt_vid_out = sstar_jpe_g_fmt_out,
	.vidioc_try_fmt_vid_cap = sstar_jpe_try_fmt_cap,
	.vidioc_try_fmt_vid_out = sstar_jpe_try_fmt_out,
	.vidioc_s_fmt_vid_cap = sstar_jpe_s_fmt_cap,
	.vidioc_s_fmt_vid_out = sstar_jpe_s_fmt_out,
	.vidioc_g_selection = sstar_jpe_g_selection,
	.vidioc_s_selection = sstar_jpe_s_selection,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = sstar_jpe_encoder_cmd,

	.vidioc_subscribe_event = sstar_jpe_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* Controls */

static int sstar_jpe_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sstar_jpe_ctx *ctx = container_of(ctrl->handler, struct sstar_jpe_ctx, hdl);

	switch (ctrl->id) {
	case V4L2_CID_JPEG_COMPRESSION_QUALITY:
		WRITE_ONCE(ctx->quality, ctrl->val);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops sstar_jpe_ctrl_ops = {
	.s_ctrl = sstar_jpe_s_ctrl,
};

/* Queues */

static int sstar_jpe_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				 unsigned int *nplanes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct sstar_jpe_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int size = V4L2_TYPE_IS_OUTPUT(vq->type) ? ctx->sizeimage : ctx->cap_sizeimage;

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = size;

	return 0;
}

static int sstar_jpe_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;

	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int sstar_jpe_buf_prepare(struct vb2_buffer *vb)
{
	struct sstar_jpe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	unsigned int size = output ? ctx->sizeimage : ctx->cap_sizeimage;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	/* The engine takes 32 bit addresses and only the 256 byte aligned planes of raw frames */
	if (upper_32_bits(addr) || (output && !IS_ALIGNED(addr, SSTAR_JPE_PLANE_ALIGN)))
		return -EINVAL;

	if (output)
		return 0;

	/* The header is written in the job, map the buffer here where mapping can sleep */
	if (!vb2_plane_vaddr(vb, 0))
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, 0);

	return 0;
}

static void sstar_jpe_buf_queue(struct vb2_buffer *vb)
{
	struct sstar_jpe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	/* A buffer queued after the stop command is returned empty to end the stream */
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vbuf->sequence = ctx->cap_sequence++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &sstar_jpe_eos_event);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void sstar_jpe_return_buffers(struct vb2_queue *q, enum vb2_buffer_state state)
{
	struct sstar_jpe_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int sstar_jpe_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct sstar_jpe_ctx *ctx = vb2_get_drv_priv(q);
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->out_sequence = 0;
	else
		ctx->cap_sequence = 0;

	ret = pm_runtime_resume_and_get(ctx->jpe->dev);
	if (ret < 0)
		sstar_jpe_return_buffers(q, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void sstar_jpe_stop_streaming(struct vb2_queue *q)
{
	struct sstar_jpe_ctx *ctx = vb2_get_drv_priv(q);

	sstar_jpe_return_buffers(q, VB2_BUF_STATE_ERROR);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
		if (v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
			v4l2_event_queue_fh(&ctx->fh, &sstar_jpe_eos_event);
	}

	pm_runtime_put(ctx->jpe->dev);
}

static const struct vb2_ops sstar_jpe_qops = {
	.queue_setup = sstar_jpe_queue_setup,
	.buf_out_validate = sstar_jpe_buf_out_validate,
	.buf_prepare = sstar_jpe_buf_prepare,
	.buf_queue = sstar_jpe_buf_queue,
	.start_streaming = sstar_jpe_start_streaming,
	.stop_streaming = sstar_jpe_stop_streaming,
};

static int sstar_jpe_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct sstar_jpe_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &sstar_jpe_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->jpe->lock;
	src_vq->dev = ctx->jpe->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &sstar_jpe_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->jpe->lock;
	dst_vq->dev = ctx->jpe->dev;

	return vb2_queue_init(dst_vq);
}

/* Jobs */

static void sstar_jpe_job_done(struct sstar_jpe_ctx *ctx, struct vb2_v4l2_buffer *src,
			       struct vb2_v4l2_buffer *dst, enum vb2_buffer_state state,
			       unsigned int payload)
{
	v4l2_m2m_buf_copy_metadata(src, dst);
	if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		v4l2_event_queue_fh(&ctx->fh, &sstar_jpe_eos_event);
	}
	src->sequence = ctx->out_sequence++;
	dst->sequence = ctx->cap_sequence++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
	v4l2_m2m_buf_done_and_job_finish(ctx->jpe->m2m_dev, ctx->fh.m2m_ctx, state);
}

static void sstar_jpe_device_run(void *priv)
{
	struct sstar_jpe_ctx *ctx = priv;
	struct sstar_jpe_dev *jpe = ctx->jpe;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	u8 luma_qt[V4L2_JPEG_PIXELS_IN_BLOCK], chroma_qt[V4L2_JPEG_PIXELS_IN_BLOCK];
	unsigned int quality = READ_ONCE(ctx->quality);
	dma_addr_t in = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t out = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	struct sstar_jpe_frame frame = {
		.in_luma = in,
		.in_chroma = in + ctx->bytesperline * ctx->height,
		.out_start = out + SSTAR_JPE_HEADER_SIZE,
		.out_end = out + vb2_plane_size(&dst->vb2_buf, 0) - 1,
		.width = ctx->crop.width,
		.height = ctx->crop.height,
		.pitch = ctx->fmt->packed ? ctx->bytesperline / 2 : ctx->bytesperline,
		.packed = ctx->fmt->packed,
	};
	struct dma_buf *dbuf = dst->vb2_buf.planes[0].dbuf;
	unsigned long flags;
	int ret;

	sstar_jpe_make_qtables(quality, luma_qt, chroma_qt);

	/*
	 * The CPU writes the header: an imported buffer needs the cache
	 * maintenance of the exporter around it (buf_prepare checked the
	 * mapping, which is cached by the vb2 core).
	 */
	if (dbuf)
		dma_buf_begin_cpu_access(dbuf, DMA_TO_DEVICE);
	sstar_jpe_write_header(vb2_plane_vaddr(&dst->vb2_buf, 0), frame.width, frame.height,
			       ctx->fmt->yuv420, luma_qt, chroma_qt);
	if (dbuf)
		dma_buf_end_cpu_access(dbuf, DMA_TO_DEVICE);

	/*
	 * The engine is idle, jpe->curr is NULL and its interrupt is masked,
	 * so the long programming (tables, 128 polled writes) needs no lock.
	 * The job is published together with the start bit.
	 */
	ret = sstar_jpe_hw_prepare(jpe, &frame, quality, luma_qt, chroma_qt);
	spin_lock_irqsave(&jpe->hw_lock, flags);
	if (ret) {
		sstar_jpe_hw_abort(jpe);
	} else {
		jpe->curr = ctx;
		jpe->deadline = jiffies + msecs_to_jiffies(SSTAR_JPE_TIMEOUT_MS);
		schedule_delayed_work(&jpe->timeout_work, msecs_to_jiffies(SSTAR_JPE_TIMEOUT_MS));
		sstar_jpe_hw_trigger(jpe, &frame);
	}
	spin_unlock_irqrestore(&jpe->hw_lock, flags);

	if (ret) {
		dev_err(jpe->dev, "failed to start the encoder: %d\n", ret);
		sstar_jpe_job_done(ctx, src, dst, VB2_BUF_STATE_ERROR, 0);
	}
}

static const struct v4l2_m2m_ops sstar_jpe_m2m_ops = {
	.device_run = sstar_jpe_device_run,
};

static irqreturn_t sstar_jpe_irq(int irq, void *data)
{
	struct sstar_jpe_dev *jpe = data;
	struct sstar_jpe_ctx *ctx;
	enum sstar_jpe_irq_status status;
	struct vb2_v4l2_buffer *src, *dst;
	u32 size = 0;

	spin_lock(&jpe->hw_lock);
	status = sstar_jpe_hw_irq(jpe, &size);
	if (status == SSTAR_JPE_IRQ_NONE) {
		spin_unlock(&jpe->hw_lock);
		return IRQ_NONE;
	}
	ctx = jpe->curr;
	jpe->curr = NULL;
	spin_unlock(&jpe->hw_lock);

	/* Nobody is waiting if the job was given up already */
	if (!ctx)
		return IRQ_HANDLED;

	cancel_delayed_work(&jpe->timeout_work);

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (status == SSTAR_JPE_IRQ_ERROR ||
	    SSTAR_JPE_HEADER_SIZE + size > vb2_plane_size(&dst->vb2_buf, 0)) {
		dev_warn_ratelimited(jpe->dev, "encoder error\n");
		sstar_jpe_job_done(ctx, src, dst, VB2_BUF_STATE_ERROR, 0);
		return IRQ_HANDLED;
	}

	sstar_jpe_job_done(ctx, src, dst, VB2_BUF_STATE_DONE, SSTAR_JPE_HEADER_SIZE + size);

	return IRQ_HANDLED;
}

/* The engine did not answer, give the job up and reset the engine */
static void sstar_jpe_timeout_work(struct work_struct *work)
{
	struct sstar_jpe_dev *jpe = container_of(work, struct sstar_jpe_dev, timeout_work.work);
	struct sstar_jpe_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&jpe->hw_lock, flags);
	ctx = jpe->curr;
	if (!ctx || time_before(jiffies, jpe->deadline)) {
		spin_unlock_irqrestore(&jpe->hw_lock, flags);
		return;
	}
	jpe->curr = NULL;
	sstar_jpe_hw_abort(jpe);
	spin_unlock_irqrestore(&jpe->hw_lock, flags);

	dev_err(jpe->dev, "encoder timeout\n");
	sstar_jpe_job_done(ctx, v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx),
			   v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx), VB2_BUF_STATE_ERROR, 0);
}

/* File operations */

static int sstar_jpe_open(struct file *file)
{
	struct sstar_jpe_dev *jpe = video_drvdata(file);
	struct sstar_jpe_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	if (mutex_lock_interruptible(&jpe->lock)) {
		ret = -ERESTARTSYS;
		goto err_free;
	}

	ctx->jpe = jpe;
	ctx->fmt = &sstar_jpe_out_fmts[0];
	ctx->width = SSTAR_JPE_DEFAULT_WIDTH;
	ctx->height = SSTAR_JPE_DEFAULT_HEIGHT;
	ctx->bytesperline = sstar_jpe_min_bpl(ctx->fmt, ctx->width);
	ctx->sizeimage = sstar_jpe_sizeimage(ctx->fmt, ctx->bytesperline, ctx->height);
	ctx->crop = (struct v4l2_rect) {
		.width = ctx->width,
		.height = ctx->height,
	};
	ctx->cap_sizeimage = sstar_jpe_cap_sizeimage(ctx->width, ctx->height);
	ctx->quality = SSTAR_JPE_DEFAULT_QUALITY;

	v4l2_fh_init(&ctx->fh, video_devdata(file));

	v4l2_ctrl_handler_init(&ctx->hdl, 1);
	v4l2_ctrl_new_std(&ctx->hdl, &sstar_jpe_ctrl_ops, V4L2_CID_JPEG_COMPRESSION_QUALITY,
			  1, 100, 1, SSTAR_JPE_DEFAULT_QUALITY);
	if (ctx->hdl.error) {
		ret = ctx->hdl.error;
		goto err_ctrls;
	}
	ctx->fh.ctrl_handler = &ctx->hdl;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(jpe->m2m_dev, ctx, sstar_jpe_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}

	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&jpe->lock);

	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&jpe->lock);
err_free:
	kfree(ctx);

	return ret;
}

static int sstar_jpe_release(struct file *file)
{
	struct sstar_jpe_dev *jpe = video_drvdata(file);
	struct sstar_jpe_ctx *ctx = file_to_ctx(file);

	mutex_lock(&jpe->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&jpe->lock);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations sstar_jpe_fops = {
	.owner = THIS_MODULE,
	.open = sstar_jpe_open,
	.release = sstar_jpe_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* Power */

static int sstar_jpe_runtime_suspend(struct device *dev)
{
	struct sstar_jpe_dev *jpe = dev_get_drvdata(dev);

	clk_disable_unprepare(jpe->clk);

	return 0;
}

static int sstar_jpe_runtime_resume(struct device *dev)
{
	struct sstar_jpe_dev *jpe = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(jpe->clk);
	if (ret)
		return ret;

	/* Nothing is known about the engine now */
	sstar_jpe_hw_quiesce(jpe);
	jpe->hw_quality = 0;

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(sstar_jpe_pm_ops, sstar_jpe_runtime_suspend,
				 sstar_jpe_runtime_resume, NULL);

/* Without runtime PM the clock stays on */
static void sstar_jpe_power_off(void *data)
{
	struct sstar_jpe_dev *jpe = data;

	clk_disable_unprepare(jpe->clk);
}

/* Platform driver */

static int sstar_jpe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sstar_jpe_dev *jpe;
	struct video_device *vdev;
	int irq, ret;

	jpe = devm_kzalloc(dev, sizeof(*jpe), GFP_KERNEL);
	if (!jpe)
		return -ENOMEM;

	jpe->dev = dev;
	jpe->soc = device_get_match_data(dev);
	mutex_init(&jpe->lock);
	spin_lock_init(&jpe->hw_lock);
	INIT_DELAYED_WORK(&jpe->timeout_work, sstar_jpe_timeout_work);
	platform_set_drvdata(pdev, jpe);

	jpe->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(jpe->base))
		return PTR_ERR(jpe->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	jpe->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(jpe->clk))
		return dev_err_probe(dev, PTR_ERR(jpe->clk), "failed to get the clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no usable DMA configuration\n");

	/* Keep the interrupt quiet before it is requested */
	ret = clk_prepare_enable(jpe->clk);
	if (ret)
		return ret;
	sstar_jpe_hw_quiesce(jpe);
	clk_disable_unprepare(jpe->clk);

	ret = devm_request_irq(dev, irq, sstar_jpe_irq, 0, SSTAR_JPE_NAME, jpe);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	if (!IS_ENABLED(CONFIG_PM)) {
		ret = sstar_jpe_runtime_resume(dev);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, sstar_jpe_power_off, jpe);
		if (ret)
			return ret;
	}

	ret = v4l2_device_register(dev, &jpe->v4l2_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the V4L2 device\n");

	jpe->m2m_dev = v4l2_m2m_init(&sstar_jpe_m2m_ops);
	if (IS_ERR(jpe->m2m_dev)) {
		ret = dev_err_probe(dev, PTR_ERR(jpe->m2m_dev), "failed to init mem2mem\n");
		goto err_v4l2;
	}

	vdev = &jpe->vdev;
	strscpy(vdev->name, SSTAR_JPE_NAME, sizeof(vdev->name));
	vdev->fops = &sstar_jpe_fops;
	vdev->ioctl_ops = &sstar_jpe_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vdev->v4l2_dev = &jpe->v4l2_dev;
	vdev->lock = &jpe->lock;
	video_set_drvdata(vdev, jpe);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the video device\n");
		goto err_m2m;
	}

	dev_info(dev, "encoder registered as /dev/video%d\n", vdev->num);

	return 0;

err_m2m:
	v4l2_m2m_release(jpe->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&jpe->v4l2_dev);

	return ret;
}

static void sstar_jpe_remove(struct platform_device *pdev)
{
	struct sstar_jpe_dev *jpe = platform_get_drvdata(pdev);

	video_unregister_device(&jpe->vdev);
	cancel_delayed_work_sync(&jpe->timeout_work);
	v4l2_m2m_release(jpe->m2m_dev);
	v4l2_device_unregister(&jpe->v4l2_dev);
}

static const struct sstar_jpe_soc_data sstar_jpe_ssc338q_data = {
	.min_width = 32,
	.min_height = 32,
	.max_width = 3840,
	.max_height = 2176,
};

static const struct of_device_id sstar_jpe_of_match[] = {
	{ .compatible = "sstar,ssc338q-jpe", .data = &sstar_jpe_ssc338q_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sstar_jpe_of_match);

static struct platform_driver sstar_jpe_driver = {
	.probe = sstar_jpe_probe,
	.remove = sstar_jpe_remove,
	.driver = {
		.name = SSTAR_JPE_NAME,
		.of_match_table = sstar_jpe_of_match,
		.pm = pm_ptr(&sstar_jpe_pm_ops),
	},
};
module_platform_driver(sstar_jpe_driver);

MODULE_DESCRIPTION("SigmaStar JPEG encoder driver");
MODULE_AUTHOR("Petr Kracík <petrkr@petrkr.net>");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
