/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SigmaStar JPEG encoder (JPE) driver
 *
 * Copyright (C) 2026 Petr Kracík <petrkr@petrkr.net>
 */

#ifndef _SSTAR_JPE_H_
#define _SSTAR_JPE_H_

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>

#define SSTAR_JPE_NAME		"sstar-jpe"

/*
 * The JPEG header the CPU writes in front of the entropy coded data. The
 * engine writes the output in 16 byte units, the data has to start at a 16
 * byte boundary (4 and 8 byte alignment corrupt the picture).
 */
#define SSTAR_JPE_HEADER_SIZE	640

/**
 * struct sstar_jpe_soc_data - per SoC limits of the encoder
 * @min_width: smallest supported picture width
 * @min_height: smallest supported picture height
 * @max_width: largest supported picture width
 * @max_height: largest supported picture height
 */
struct sstar_jpe_soc_data {
	unsigned int min_width;
	unsigned int min_height;
	unsigned int max_width;
	unsigned int max_height;
};

struct sstar_jpe_ctx;

/**
 * struct sstar_jpe_dev - the encoder
 * @v4l2_dev: V4L2 device
 * @vdev: video device node
 * @m2m_dev: mem2mem device
 * @dev: platform device
 * @soc: per SoC data
 * @base: registers
 * @clk: encoder clock
 * @lock: serializes the ioctls
 * @hw_lock: protects the engine state, @curr and the interrupt
 * @curr: context of the job on the engine, NULL if idle
 * @deadline: jiffies at which the current job is considered hung
 * @timeout_work: aborts a hung job
 * @hw_quality: quality of the quantization tables inside the engine, 0 if
 *		they are unknown (power up, reset)
 */
struct sstar_jpe_dev {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct device *dev;
	const struct sstar_jpe_soc_data *soc;
	void __iomem *base;
	struct clk *clk;
	struct mutex lock;	/* serializes the ioctls */
	spinlock_t hw_lock;	/* protects the engine state, curr and the interrupt */
	struct sstar_jpe_ctx *curr;
	unsigned long deadline;
	struct delayed_work timeout_work;
	unsigned int hw_quality;
};

/**
 * struct sstar_jpe_frame - one frame as the engine is programmed with it
 * @in_luma: bus address of the luma (or packed) plane, 256 byte aligned
 * @in_chroma: bus address of the chroma plane (NV12), 256 byte aligned
 * @out_start: bus address where the entropy coded data goes, 4 byte aligned
 * @out_end: bus address of the last byte of the output buffer
 * @width: picture width
 * @height: picture height
 * @pitch: line length of the input in pixels
 * @packed: input is packed YUYV, else NV12
 */
struct sstar_jpe_frame {
	u32 in_luma;
	u32 in_chroma;
	u32 out_start;
	u32 out_end;
	unsigned int width;
	unsigned int height;
	unsigned int pitch;
	bool packed;
};

enum sstar_jpe_irq_status {
	SSTAR_JPE_IRQ_NONE,
	SSTAR_JPE_IRQ_DONE,
	SSTAR_JPE_IRQ_ERROR,
};

/* sstar-jpe-hw.c, the caller holds hw_lock except for sstar_jpe_hw_prepare() */
void sstar_jpe_hw_quiesce(struct sstar_jpe_dev *jpe);
void sstar_jpe_hw_abort(struct sstar_jpe_dev *jpe);
int sstar_jpe_hw_prepare(struct sstar_jpe_dev *jpe, const struct sstar_jpe_frame *f,
			 unsigned int quality, const u8 *luma_qt, const u8 *chroma_qt);
void sstar_jpe_hw_trigger(struct sstar_jpe_dev *jpe, const struct sstar_jpe_frame *f);
enum sstar_jpe_irq_status sstar_jpe_hw_irq(struct sstar_jpe_dev *jpe, u32 *size);

/* sstar-jpe-header.c */
void sstar_jpe_make_qtables(unsigned int quality, u8 *luma_qt, u8 *chroma_qt);
void sstar_jpe_write_header(u8 *buf, unsigned int width, unsigned int height,
			    bool yuv420, const u8 *luma_qt, const u8 *chroma_qt);

#endif /* _SSTAR_JPE_H_ */
