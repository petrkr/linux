// SPDX-License-Identifier: GPL-2.0-only
/*
 * SigmaStar JPEG encoder: JPEG header and quantization tables
 *
 * The engine writes the entropy coded data only. Everything in front of it
 * is written by the CPU: SOI, JFIF, the two quantization tables, the frame
 * header, the standard Huffman tables (the engine has them fixed) and the
 * scan header, padded with a comment segment to SSTAR_JPE_HEADER_SIZE.
 *
 * Copyright (C) 2026 Petr Kracík <petrkr@petrkr.net>
 */

#include <linux/minmax.h>
#include <linux/string.h>
#include <media/jpeg.h>
#include <media/v4l2-jpeg.h>

#include "sstar-jpe.h"

#define JPEG_PRECISION		8
#define JPEG_NUM_COMPONENTS	3

static u8 *put_u8(u8 *p, u8 v)
{
	*p++ = v;
	return p;
}

static u8 *put_u16(u8 *p, u16 v)
{
	*p++ = v >> 8;
	*p++ = v & 0xff;
	return p;
}

static u8 *put_marker(u8 *p, u8 marker, u16 len)
{
	*p++ = 0xff;
	*p++ = marker;
	return len ? put_u16(p, len) : p;
}

/* Scale the reference tables like libjpeg does, quality 1..100 */
void sstar_jpe_make_qtables(unsigned int quality, u8 *luma_qt, u8 *chroma_qt)
{
	unsigned int scale, i;

	quality = clamp(quality, 1U, 100U);
	scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;

	for (i = 0; i < V4L2_JPEG_PIXELS_IN_BLOCK; i++) {
		luma_qt[i] = clamp((v4l2_jpeg_ref_table_luma_qt[i] * scale + 50) / 100,
				   1U, 255U);
		chroma_qt[i] = clamp((v4l2_jpeg_ref_table_chroma_qt[i] * scale + 50) / 100,
				     1U, 255U);
	}
}

static u8 *put_dqt(u8 *p, u8 id, const u8 *qt)
{
	unsigned int i;

	p = put_marker(p, JPEG_MARKER_DQT, 2 + 1 + V4L2_JPEG_PIXELS_IN_BLOCK);
	p = put_u8(p, id);
	for (i = 0; i < V4L2_JPEG_PIXELS_IN_BLOCK; i++)
		*p++ = qt[v4l2_jpeg_zigzag_scan_index[i]];

	return p;
}

/* The tables are the code length counts followed by the symbols */
static u8 *put_dht(u8 *p, u8 id, const u8 *table, unsigned int len)
{
	p = put_marker(p, JPEG_MARKER_DHT, 2 + 1 + len);
	p = put_u8(p, id);
	memcpy(p, table, len);

	return p + len;
}

/**
 * sstar_jpe_write_header - write the JPEG header in front of the engine output
 * @buf: start of the capture buffer, SSTAR_JPE_HEADER_SIZE bytes are written
 * @width: picture width
 * @height: picture height
 * @yuv420: chroma subsampling 4:2:0, else 4:2:2
 * @luma_qt: luma quantization table, natural order
 * @chroma_qt: chroma quantization table, natural order
 */
void sstar_jpe_write_header(u8 *buf, unsigned int width, unsigned int height,
			    bool yuv420, const u8 *luma_qt, const u8 *chroma_qt)
{
	static const u8 jfif[] = { 'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0 };
	u8 *p = buf;
	u8 *com;

	p = put_marker(p, JPEG_MARKER_SOI, 0);
	p = put_marker(p, JPEG_MARKER_APP0, 2 + sizeof(jfif));
	memcpy(p, jfif, sizeof(jfif));
	p += sizeof(jfif);

	p = put_dqt(p, 0, luma_qt);
	p = put_dqt(p, 1, chroma_qt);

	p = put_marker(p, JPEG_MARKER_SOF0, 8 + 3 * JPEG_NUM_COMPONENTS);
	p = put_u8(p, JPEG_PRECISION);
	p = put_u16(p, height);
	p = put_u16(p, width);
	p = put_u8(p, JPEG_NUM_COMPONENTS);
	p = put_u8(p, 1);
	p = put_u8(p, yuv420 ? 0x22 : 0x21);
	p = put_u8(p, 0);
	p = put_u8(p, 2);
	p = put_u8(p, 0x11);
	p = put_u8(p, 1);
	p = put_u8(p, 3);
	p = put_u8(p, 0x11);
	p = put_u8(p, 1);

	p = put_dht(p, V4L2_JPEG_LUM_HT | V4L2_JPEG_DC_HT,
		    v4l2_jpeg_ref_table_luma_dc_ht, V4L2_JPEG_REF_HT_DC_LEN);
	p = put_dht(p, V4L2_JPEG_LUM_HT | V4L2_JPEG_AC_HT,
		    v4l2_jpeg_ref_table_luma_ac_ht, V4L2_JPEG_REF_HT_AC_LEN);
	p = put_dht(p, V4L2_JPEG_CHR_HT | V4L2_JPEG_DC_HT,
		    v4l2_jpeg_ref_table_chroma_dc_ht, V4L2_JPEG_REF_HT_DC_LEN);
	p = put_dht(p, V4L2_JPEG_CHR_HT | V4L2_JPEG_AC_HT,
		    v4l2_jpeg_ref_table_chroma_ac_ht, V4L2_JPEG_REF_HT_AC_LEN);

	/* The comment segment fills the header up, the scan header is last */
	com = p;
	p += 4 + (SSTAR_JPE_HEADER_SIZE - 4 - (p - buf) - 14);
	put_marker(com, JPEG_MARKER_COM, p - com - 2);
	memset(com + 4, 0, p - com - 4);

	p = put_marker(p, JPEG_MARKER_SOS, 6 + 2 * JPEG_NUM_COMPONENTS);
	p = put_u8(p, JPEG_NUM_COMPONENTS);
	p = put_u8(p, 1);
	p = put_u8(p, 0x00);
	p = put_u8(p, 2);
	p = put_u8(p, 0x11);
	p = put_u8(p, 3);
	p = put_u8(p, 0x11);
	p = put_u8(p, 0);
	p = put_u8(p, 63);
	put_u8(p, 0);
}
