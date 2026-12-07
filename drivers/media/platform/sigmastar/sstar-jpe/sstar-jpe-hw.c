// SPDX-License-Identifier: GPL-2.0-only
/*
 * SigmaStar JPEG encoder: register level programming
 *
 * The block has 16 bit registers on a 4 byte stride. There is no
 * documentation: the sequences below are what the engine needs to encode one
 * frame, found by experiment. The registers named JPE_REG_xx are written
 * with the values the engine is known to work with, their meaning is not
 * known.
 *
 * One frame is: reset the engine, load the quantization tables (only if they
 * changed), program the frame, unmask the interrupt and set the start bit. The engine raises the
 * done interrupt when the last byte is written. The write pointers of the
 * output are only valid until the engine is reset, so they are read before
 * the interrupt is acknowledged and the engine reset.
 *
 * Copyright (C) 2026 Petr Kracík <petrkr@petrkr.net>
 */

#include <linux/bits.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>

#include "sstar-jpe.h"

#define JPE_REG(n)		((n) * 4)

#define JPE_REG_CTRL		JPE_REG(0x00)
#define  JPE_CTRL_START		BIT(0)
#define  JPE_CTRL_ENABLE	BIT(1)
#define  JPE_CTRL_PACKED	BIT(3)		/* packed YUYV input, else NV12 */
#define  JPE_CTRL_RESET_MASK	GENMASK(7, 4)
#define  JPE_CTRL_BUSY_MASK	(BIT(15) | JPE_CTRL_ENABLE)
#define JPE_REG_WIDTH		JPE_REG(0x01)	/* in pixels, multiple of 16 */
#define JPE_REG_HEIGHT		JPE_REG(0x02)	/* in lines, multiple of 16 (NV12) or 8 */
#define JPE_REG_MODE		JPE_REG(0x03)
#define  JPE_MODE_TABLES	0x41
#define JPE_REG_IN_LUMA_LO	JPE_REG(0x06)	/* address in 256 byte units */
#define JPE_REG_IN_LUMA_HI	JPE_REG(0x07)
#define JPE_REG_IN_CHROMA_LO	JPE_REG(0x0a)
#define JPE_REG_IN_CHROMA_HI	JPE_REG(0x0b)
#define JPE_REG_18		JPE_REG(0x18)
#define JPE_REG_IRQ_CLEAR	JPE_REG(0x1d)
#define JPE_REG_IRQ_STATUS	JPE_REG(0x1e)
#define  JPE_IRQ_DONE		BIT(0)
#define  JPE_IRQ_OVERFLOW	BIT(1)		/* the output buffer is full */
#define  JPE_IRQ_ERRORS		(GENMASK(3, 1) | BIT(5) | GENMASK(10, 7))
#define  JPE_IRQ_HANDLED	(JPE_IRQ_DONE | JPE_IRQ_ERRORS)
#define  JPE_IRQ_ALL		GENMASK(10, 0)
#define JPE_REG_DONE		JPE_REG(0x20)
#define JPE_REG_IRQ_MASK_EN	JPE_REG(0x22)	/* 0 = interrupt enabled */
#define JPE_REG_IRQ_MASK	JPE_REG(0x23)
#define JPE_REG_26		JPE_REG(0x26)
#define JPE_REG_2C		JPE_REG(0x2c)
#define JPE_REG_PTR_CTRL	JPE_REG(0x3b)
#define  JPE_PTR_LATCH		BIT(13)
#define  JPE_PTR_CTRL_MASK	GENMASK(13, 11)
#define JPE_REG_OUT_LO		JPE_REG(0x3c)	/* output window, in words */
#define JPE_REG_OUT_HI		JPE_REG(0x3d)
#define  JPE_OUT_END		BIT(14)
#define JPE_REG_OUT_LOAD	JPE_REG(0x3e)
#define JPE_REG_TAIL		JPE_REG(0x42)	/* position of the last byte in the last word */
#define JPE_REG_WPTR_LO		JPE_REG(0x44)	/* write pointer of the output, in words */
#define JPE_REG_WPTR_HI		JPE_REG(0x45)
#define JPE_REG_TBL_LOAD	JPE_REG(0x48)
#define JPE_REG_TBL_CTRL	JPE_REG(0x49)
#define JPE_REG_TBL_DATA	JPE_REG(0x4a)
#define JPE_REG_52		JPE_REG(0x52)
#define JPE_REG_53		JPE_REG(0x53)
#define JPE_REG_PITCH		JPE_REG(0x5e)	/* line length in 16 pixel units, both bytes */
#define JPE_REG_5F		JPE_REG(0x5f)
#define JPE_REG_61		JPE_REG(0x61)
#define JPE_REG_CROP		JPE_REG(0x63)	/* padding: lines << 12, pixels << 8 */
#define JPE_REG_6A		JPE_REG(0x6a)

#define JPE_TABLE_ENTRIES	64
#define JPE_TABLE_POLL_US	100

static u16 jpe_read(struct sstar_jpe_dev *jpe, unsigned int reg)
{
	return readw(jpe->base + reg);
}

static void jpe_write(struct sstar_jpe_dev *jpe, unsigned int reg, u16 val)
{
	writew(val, jpe->base + reg);
}

/* Mask and acknowledge every interrupt source, the line is level triggered */
void sstar_jpe_hw_quiesce(struct sstar_jpe_dev *jpe)
{
	jpe_write(jpe, JPE_REG_IRQ_MASK, JPE_IRQ_ALL);
	jpe_write(jpe, JPE_REG_IRQ_CLEAR, JPE_IRQ_ALL);
}

/* Put the engine in its idle state, the end of every frame and aborted jobs */
static void jpe_idle(struct sstar_jpe_dev *jpe)
{
	u16 ctrl;

	jpe_write(jpe, JPE_REG_CTRL, jpe_read(jpe, JPE_REG_CTRL) | JPE_CTRL_RESET_MASK);
	/* The vendor sequence writes the CTRL clear 6 times, once is enough */
	ctrl = jpe_read(jpe, JPE_REG_CTRL) & ~JPE_CTRL_BUSY_MASK;
	jpe_write(jpe, JPE_REG_CTRL, ctrl);
	jpe_write(jpe, JPE_REG_CTRL, ctrl | JPE_CTRL_ENABLE);
	jpe_write(jpe, JPE_REG_26, 0);
	jpe_write(jpe, JPE_REG_IRQ_MASK, JPE_IRQ_ALL);
}

/* Abort the job on the engine, the tables are not trusted afterwards */
void sstar_jpe_hw_abort(struct sstar_jpe_dev *jpe)
{
	jpe_idle(jpe);
	jpe_write(jpe, JPE_REG_IRQ_CLEAR, JPE_IRQ_ALL);
	jpe->hw_quality = 0;
}

/* Reset pulse and the state in which the engine accepts tables and a frame */
static void jpe_reset(struct sstar_jpe_dev *jpe)
{
	jpe_write(jpe, JPE_REG_26, 0);
	jpe_write(jpe, JPE_REG_IRQ_CLEAR, JPE_IRQ_ALL);
	jpe_write(jpe, JPE_REG_IRQ_MASK, JPE_IRQ_ALL);
	jpe_write(jpe, JPE_REG_CTRL, 0x9);
	/* The vendor sequence holds this 5 writes long, one is enough */
	jpe_write(jpe, JPE_REG_CTRL, 0x8);
	jpe_write(jpe, JPE_REG_CTRL, 0xa);
	jpe_write(jpe, JPE_REG_MODE, 1);
}

/*
 * The table memory takes 128 entries, the luma table first. They are loaded
 * in transposed order (column by column) from the natural order tables.
 */
static int jpe_load_tables(struct sstar_jpe_dev *jpe, const u8 *luma_qt, const u8 *chroma_qt)
{
	unsigned int t, k;

	for (t = 0; t < 2; t++) {
		const u8 *qt = t ? chroma_qt : luma_qt;

		for (k = 0; k < JPE_TABLE_ENTRIES; k++) {
			u16 idx = t * JPE_TABLE_ENTRIES + k;
			u16 ctrl;
			int ret;

			jpe_write(jpe, JPE_REG_TBL_DATA, qt[(k % 8) * 8 + k / 8]);
			jpe_write(jpe, JPE_REG_TBL_CTRL, (idx << 8) | 1);
			jpe_write(jpe, JPE_REG_TBL_LOAD, 0x1000);
			ret = readw_poll_timeout_atomic(jpe->base + JPE_REG_TBL_CTRL, ctrl,
							(ctrl & 3) == 1, 1, JPE_TABLE_POLL_US);
			if (ret)
				return ret;
			jpe_write(jpe, JPE_REG_TBL_CTRL, (idx << 8) | 3);
		}
	}

	return 0;
}

struct jpe_reg_val {
	u16 reg;
	u16 val;
};

/*
 * Program one frame, without the start bit and with the interrupt masked, so
 * it runs without the lock. The order matters: the output window is loaded
 * through the OUT registers (start first, then the end).
 *
 * The vendor sequence has more writes (zeros to registers nobody else writes,
 * the 0x5f value twice, input addresses of 1 in the idle state): they were
 * dropped one by one and the pictures stayed identical.
 */
int sstar_jpe_hw_prepare(struct sstar_jpe_dev *jpe, const struct sstar_jpe_frame *f,
			 unsigned int quality, const u8 *luma_qt, const u8 *chroma_qt)
{
	u32 start = f->out_start >> 2, end = f->out_end >> 2;
	unsigned int aw = ALIGN(f->width, 16);
	unsigned int ah = ALIGN(f->height, f->packed ? 8 : 16);
	u16 ctrl = JPE_CTRL_ENABLE | (f->packed ? JPE_CTRL_PACKED : 0);
	const struct jpe_reg_val regs[] = {
		{ JPE_REG_52, 0x0d00 },
		{ JPE_REG_53, 0x805c },
		{ JPE_REG_PTR_CTRL, 0x0400 },
		{ JPE_REG_OUT_LO, start & 0xffff },
		{ JPE_REG_OUT_HI, start >> 16 },
		{ JPE_REG_OUT_LOAD, 1 },
		{ JPE_REG_OUT_LO, end & 0xffff },
		{ JPE_REG_OUT_HI, (end >> 16) | JPE_OUT_END },
		{ JPE_REG_OUT_LOAD, 1 },
		{ JPE_REG_PTR_CTRL, 0x0001 },
		{ JPE_REG_PTR_CTRL, 0x0400 },
		{ JPE_REG_IRQ_CLEAR, JPE_IRQ_ALL },
		{ JPE_REG_WIDTH, aw },
		{ JPE_REG_HEIGHT, ah },
		{ JPE_REG_PITCH, (f->pitch / 16) * 0x101 },
		{ JPE_REG_CROP, ((ah - f->height) << 12) | ((aw - f->width) << 8) },
		{ JPE_REG_CTRL, ctrl },
		{ JPE_REG_5F, 0x0104 },
		{ JPE_REG_18, 0x80fc },
		{ JPE_REG_IN_LUMA_LO, f->in_luma >> 8 },
		{ JPE_REG_IN_LUMA_HI, f->in_luma >> 24 },
		{ JPE_REG_IN_CHROMA_LO, f->packed ? 0 : f->in_chroma >> 8 },
		{ JPE_REG_IN_CHROMA_HI, f->packed ? 0 : f->in_chroma >> 24 },
		{ JPE_REG_61, 0x8001 },
		{ JPE_REG_6A, 0x3f00 },
	};
	unsigned int i;

	jpe_reset(jpe);

	/* The tables stay in the engine from frame to frame */
	if (jpe->hw_quality != quality) {
		int ret = jpe_load_tables(jpe, luma_qt, chroma_qt);

		if (ret) {
			jpe->hw_quality = 0;
			return ret;
		}
		jpe->hw_quality = quality;
	}
	jpe_write(jpe, JPE_REG_2C, 0);
	jpe_write(jpe, JPE_REG_MODE, JPE_MODE_TABLES);

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		jpe_write(jpe, regs[i].reg, regs[i].val);

	return 0;
}

/* Unmask the done interrupt and start the engine, the caller holds hw_lock */
void sstar_jpe_hw_trigger(struct sstar_jpe_dev *jpe, const struct sstar_jpe_frame *f)
{
	u16 ctrl = JPE_CTRL_ENABLE | (f->packed ? JPE_CTRL_PACKED : 0);

	jpe_write(jpe, JPE_REG_IRQ_MASK_EN, JPE_IRQ_ALL & ~JPE_IRQ_DONE);
	jpe_write(jpe, JPE_REG_CTRL, ctrl | JPE_CTRL_START);
}

/*
 * Read the state of the engine in the interrupt: the size of the entropy
 * coded data comes from the write pointer of the output, latched at the end
 * of the frame, minus the one latched at its start, in words, plus the used
 * bytes of the last word.
 */
enum sstar_jpe_irq_status sstar_jpe_hw_irq(struct sstar_jpe_dev *jpe, u32 *size)
{
	u16 status, ptr_ctrl, start_lo, start_hi, end_lo, end_hi, tail;
	enum sstar_jpe_irq_status ret = SSTAR_JPE_IRQ_DONE;
	u16 ack;

	status = jpe_read(jpe, JPE_REG_IRQ_STATUS) & JPE_IRQ_ALL;
	if (!(status & JPE_IRQ_HANDLED))
		return SSTAR_JPE_IRQ_NONE;

	ptr_ctrl = jpe_read(jpe, JPE_REG_PTR_CTRL) & ~JPE_PTR_CTRL_MASK;
	jpe_write(jpe, JPE_REG_PTR_CTRL, ptr_ctrl | JPE_PTR_LATCH);
	start_lo = jpe_read(jpe, JPE_REG_WPTR_LO);
	start_hi = jpe_read(jpe, JPE_REG_WPTR_HI);
	jpe_write(jpe, JPE_REG_PTR_CTRL, ptr_ctrl);
	end_lo = jpe_read(jpe, JPE_REG_WPTR_LO);
	end_hi = jpe_read(jpe, JPE_REG_WPTR_HI);
	tail = jpe_read(jpe, JPE_REG_TAIL);

	if (status & JPE_IRQ_ERRORS) {
		ack = status & JPE_IRQ_HANDLED;
		ret = SSTAR_JPE_IRQ_ERROR;
	} else {
		ack = JPE_IRQ_DONE;
		*size = 4 * ((((u32)end_hi << 16) | end_lo) - (((u32)start_hi << 16) | start_lo)) +
			(tail & 3) + 1;
		jpe_write(jpe, JPE_REG_DONE, 0);
	}
	jpe_write(jpe, JPE_REG_IRQ_CLEAR, ack);
	jpe_idle(jpe);

	return ret;
}
