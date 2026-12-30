/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - fast streaming Baseline JPEG to 64x64 24-bit BMP thumbnail decoder.
 * Pure code, no system calls, no heap allocations.
 *
 * The PSP XMB displays every music cover at 64x64 (music_browser vtable[5]).
 * Decoding a full 300x300..1500x1500 JPEG in scePaf's software decoder and
 * bicubic-resizing it down to 64x64 takes 60-150+ ms per track at 222 MHz.
 * Decoding directly in the DCT domain at 1/2, 1/4, or 1/8 scale and streaming
 * MCU rows into an area-box downscaler produces a crisp <=64x64 24-bit BMP
 * with minimal CPU work and zero full-frame intermediate buffers.
 */
#ifndef XMBFLAC_JPEG_THUMB_H
#define XMBFLAC_JPEG_THUMB_H

#include <stdbool.h>
#include <stdint.h>

#include "flac_meta.h"              /* FlacReadFn */

#define JPEG_THUMB_MAX_DIM   64
#define JPEG_THUMB_MIN_SRC   128    /* below this, raw JPEG is already fast */
#define JPEG_THUMB_BMP_HDR   54
#define JPEG_THUMB_PIXEL_MAX (JPEG_THUMB_MAX_DIM * JPEG_THUMB_MAX_DIM * 3)

#define JPEG_THUMB_DC_BITS   8
#define JPEG_THUMB_DC_SIZE   (1u << JPEG_THUMB_DC_BITS)
#define JPEG_THUMB_AC_BITS   10
#define JPEG_THUMB_AC_SIZE   (1u << JPEG_THUMB_AC_BITS)
#define JPEG_THUMB_INBUF     4096

typedef struct {
    uint8_t bits[16];               /* count of codes of length 1..16 */
    uint8_t vals[256];              /* symbol values */
    int32_t maxcode[17];            /* max code per bit length (-1 if none) */
    int32_t valoffset[17];          /* vals[] offset minus min code */
    int16_t lut[JPEG_THUMB_DC_SIZE]; /* >=0: (len << 8) | sym; -1: slow path */
    bool valid;
} JpegDcTable;

typedef struct {
    uint8_t bits[16];               /* count of codes of length 1..16 */
    uint8_t vals[256];              /* symbol values */
    int32_t maxcode[17];            /* max code per bit length (-1 if none) */
    int32_t valoffset[17];          /* vals[] offset minus min code */
    int16_t lut[JPEG_THUMB_AC_SIZE]; /* >=0: (len << 8) | sym; -1: slow path */
    /* Fast AC-skip table for discarded high-frequency coefficients:
     *   > 0: ((total_bits) << 8) | k_inc   (consumes Huffman + value bits at once)
     *   < 0: -huff_len                     (EOB: consume -entry bits and finish)
     *     0: slow path                     (huff_len + sz > JPEG_THUMB_AC_BITS) */
    int16_t skip_lut[JPEG_THUMB_AC_SIZE];
    bool valid;
} JpegAcTable;

typedef struct {
    uint8_t inbuf[JPEG_THUMB_INBUF];
    uint16_t qt[4][64];             /* zigzag-order quantization tables */
    uint8_t qt_valid[4];
    JpegDcTable dc[4];
    JpegAcTable ac[4];
    /* Streaming area-box accumulator for one output row (<= 64 pixels). */
    uint32_t row_r[JPEG_THUMB_MAX_DIM];
    uint32_t row_g[JPEG_THUMB_MAX_DIM];
    uint32_t row_b[JPEG_THUMB_MAX_DIM];
    uint32_t row_w[JPEG_THUMB_MAX_DIM];
    /* Decoded scaled MCU blocks: up to 4 Y blocks, up to 4x4 each. */
    uint8_t mcu_y[4][16];
    uint8_t mcu_cb[16];
    uint8_t mcu_cr[16];
    /* Row strip for current MCU row (up to 8 scaled rows x 256 px). */
    uint8_t strip_rgb[8][256 * 3];
} JpegThumbWork;

/*
 * Computes aspect-preserving thumbnail dimensions fitting inside
 * JPEG_THUMB_MAX_DIM x JPEG_THUMB_MAX_DIM (each side in [1, 64]).
 */
void jpeg_thumb_dims(uint16_t src_w, uint16_t src_h, uint16_t *out_w, uint16_t *out_h);

/* Row stride in bytes for a 24-bit BMP of width `out_w` (4-byte aligned). */
uint32_t jpeg_thumb_row_stride(uint16_t out_w);

/* Total pixel payload size in bytes for a 24-bit BMP of `out_w x out_h`. */
uint32_t jpeg_thumb_pixel_bytes(uint16_t out_w, uint16_t out_h);

/*
 * Writes a standard 54-byte 24-bit BI_RGB bottom-up BMP header with pixel data
 * starting at `pixel_offset` (typically JPEG_THUMB_BMP_HDR = 54).
 */
void jpeg_thumb_write_bmp_header(uint16_t out_w, uint16_t out_h, uint32_t pixel_offset,
                                 uint8_t hdr[JPEG_THUMB_BMP_HDR]);

/*
 * Decodes a Baseline DCT (SOF0) JPEG at [offset, offset + length) directly into
 * bottom-up, 4-byte-padded 24-bit BGR pixels in `bgr_out` (size >=
 * JPEG_THUMB_PIXEL_MAX). Writes the output dimensions to `*out_w` / `*out_h`.
 * Returns false if the stream is not a supported single-scan Baseline JPEG.
 */
bool jpeg_thumb_decode_bgr(FlacReadFn read, void *ctx, uint32_t offset, uint32_t length,
                           JpegThumbWork *work, uint8_t *bgr_out,
                           uint16_t *out_w, uint16_t *out_h);

/*
 * Like jpeg_thumb_decode_bgr(), reading directly from a contiguous in-RAM JPEG
 * buffer without extra copying or read callbacks.
 */
bool jpeg_thumb_decode_mem_bgr(const uint8_t *jpeg, uint32_t length,
                               JpegThumbWork *work, uint8_t *bgr_out,
                               uint16_t *out_w, uint16_t *out_h);

#endif /* XMBFLAC_JPEG_THUMB_H */
