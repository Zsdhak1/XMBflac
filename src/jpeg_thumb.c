/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - fast streaming Baseline JPEG to 64x64 24-bit BMP thumbnail decoder
 * (see jpeg_thumb.h).
 *
 * DCT-domain analytical box-averaged IDCT:
 *   scale 1/8 (max >= 512): 1x1 DC-only per 8x8 block (zero multiplies)
 *   scale 1/4 (max >= 256): 2x2 quadrant average per 8x8 block (u,v in {0,1})
 *   scale 1/2 (max >= 128): 4x4 pair average per 8x8 block (u,v in {0..3})
 *
 * Hot-path design for the PSP's 222 MHz Allegrex MIPS core:
 *   - Register-local bitbuf, bitcnt, and byte pointer with inline fast refill.
 *   - Two-phase AC loop: after the low-frequency coefficients are collected,
 *     high-frequency AC symbols are discarded via a single 10-bit `skip_lut`
 *     lookup that consumes both the Huffman code and value bits in one shift.
 *   - Specialized 4:2:0 1/4-scale MCU converter (computes chroma once per 2x2
 *     luma pixels) and fixed-point reciprocal table (zero per-pixel divisions).
 */
#include <string.h>

#include "jpeg_thumb.h"

#define STRIP_MAX_W 256u

static inline uint8_t clamp_u8(int32_t v)
{
    if ((uint32_t)v > 255u)
        return v < 0 ? 0u : 255u;
    return (uint8_t)v;
}

static inline void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static inline void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

void jpeg_thumb_dims(uint16_t src_w, uint16_t src_h, uint16_t *out_w, uint16_t *out_h)
{
    if (src_w == 0 || src_h == 0) {
        *out_w = 1;
        *out_h = 1;
        return;
    }
    if (src_w <= JPEG_THUMB_MAX_DIM && src_h <= JPEG_THUMB_MAX_DIM) {
        *out_w = src_w;
        *out_h = src_h;
        return;
    }
    if (src_w >= src_h) {
        uint32_t h = ((uint32_t)src_h * JPEG_THUMB_MAX_DIM + src_w / 2u) / src_w;
        *out_w = JPEG_THUMB_MAX_DIM;
        *out_h = (uint16_t)(h < 1u ? 1u : (h > JPEG_THUMB_MAX_DIM ? JPEG_THUMB_MAX_DIM : h));
    } else {
        uint32_t w = ((uint32_t)src_w * JPEG_THUMB_MAX_DIM + src_h / 2u) / src_h;
        *out_w = (uint16_t)(w < 1u ? 1u : (w > JPEG_THUMB_MAX_DIM ? JPEG_THUMB_MAX_DIM : w));
        *out_h = JPEG_THUMB_MAX_DIM;
    }
}

uint32_t jpeg_thumb_row_stride(uint16_t out_w)
{
    return ((uint32_t)out_w * 3u + 3u) & ~3u;
}

uint32_t jpeg_thumb_pixel_bytes(uint16_t out_w, uint16_t out_h)
{
    return jpeg_thumb_row_stride(out_w) * out_h;
}

void jpeg_thumb_write_bmp_header(uint16_t out_w, uint16_t out_h, uint32_t pixel_offset,
                                 uint8_t hdr[JPEG_THUMB_BMP_HDR])
{
    uint32_t img_bytes = jpeg_thumb_pixel_bytes(out_w, out_h);
    memset(hdr, 0, JPEG_THUMB_BMP_HDR);
    /* BITMAPFILEHEADER (14 bytes) */
    hdr[0] = 'B';
    hdr[1] = 'M';
    put_le32(hdr + 2, pixel_offset + img_bytes);
    put_le32(hdr + 10, pixel_offset);
    /* BITMAPINFOHEADER (40 bytes) */
    put_le32(hdr + 14, 40u);
    put_le32(hdr + 18, out_w);
    put_le32(hdr + 22, out_h);          /* positive = bottom-up */
    put_le16(hdr + 26, 1u);             /* biPlanes */
    put_le16(hdr + 28, 24u);            /* biBitCount */
    put_le32(hdr + 30, 0u);             /* BI_RGB */
    put_le32(hdr + 34, img_bytes);
    put_le32(hdr + 38, 2835u);          /* 72 DPI */
    put_le32(hdr + 42, 2835u);
}

/* ----------------------------------------------------------- byte stream */

typedef struct {
    FlacReadFn read;                /* NULL when reading directly from RAM */
    void *ctx;
    uint32_t base;
    uint32_t len;
    uint32_t file_pos;
    uint8_t *inbuf;
    const uint8_t *p;
    const uint8_t *end;
    uint32_t bitbuf;                /* MSB-aligned bit buffer */
    int32_t bitcnt;                 /* valid bits in bitbuf (0..32) */
    bool hit_marker;
    uint8_t marker;
    bool eof;
} Stream;

static bool stream_refill(Stream *s)
{
    if (!s->read || s->file_pos >= s->len) {
        s->eof = true;
        return false;
    }
    uint32_t rem = s->len - s->file_pos;
    uint32_t want = rem < JPEG_THUMB_INBUF ? rem : JPEG_THUMB_INBUF;
    int r = s->read(s->ctx, s->base + s->file_pos, s->inbuf, want);
    if (r <= 0) {
        s->eof = true;
        return false;
    }
    s->file_pos += (uint32_t)r;
    s->p = s->inbuf;
    s->end = s->inbuf + (uint32_t)r;
    return true;
}

static inline int stream_getc(Stream *s)
{
    if (s->p >= s->end && !stream_refill(s))
        return -1;
    return *s->p++;
}

static bool stream_read_bytes(Stream *s, uint8_t *dst, uint32_t n)
{
    while (n > 0) {
        if (s->p >= s->end && !stream_refill(s))
            return false;
        uint32_t k = (uint32_t)(s->end - s->p);
        if (k > n)
            k = n;
        memcpy(dst, s->p, k);
        s->p += k;
        dst += k;
        n -= k;
    }
    return true;
}

static bool stream_skip(Stream *s, uint32_t n)
{
    uint32_t buffered = (uint32_t)(s->end - s->p);
    if (n <= buffered) {
        s->p += n;
        return true;
    }
    n -= buffered;
    s->p = s->end;
    if (!s->read || n > s->len - s->file_pos) {
        s->file_pos = s->len;
        s->eof = true;
        return false;
    }
    s->file_pos += n;
    return true;
}

/* Slow-path bit refill: handles 0xFF byte stuffing, markers, and buffer refill. */
static void bits_fill_slow(Stream *s)
{
    while (s->bitcnt <= 24) {
        if (s->hit_marker || s->eof) {
            s->bitcnt += 8;
            continue;
        }
        int c = stream_getc(s);
        if (c < 0) {
            s->eof = true;
            s->bitcnt += 8;
            continue;
        }
        if (c == 0xFF) {
            int c2;
            do {
                c2 = stream_getc(s);
            } while (c2 == 0xFF);
            if (c2 < 0) {
                s->eof = true;
                s->bitcnt += 8;
                continue;
            }
            if (c2 != 0x00) {
                s->hit_marker = true;
                s->marker = (uint8_t)c2;
                s->bitcnt += 8;
                continue;
            }
        }
        s->bitbuf |= (uint32_t)c << (24 - s->bitcnt);
        s->bitcnt += 8;
    }
}

/* --------------------------------------------------------------- Huffman */

static bool huff_build_impl(const uint8_t bits[16], const uint8_t vals[256],
                            int32_t maxcode[17], int32_t valoffset[17],
                            int16_t *lut, int16_t *skip_lut, int lut_bits)
{
    int32_t code = 0;
    int32_t idx = 0;
    uint32_t lut_size = 1u << lut_bits;

    for (uint32_t i = 0; i < lut_size; i++) {
        lut[i] = -1;
        if (skip_lut)
            skip_lut[i] = 0;
    }

    maxcode[0] = -1;
    valoffset[0] = 0;

    for (int len = 1; len <= 16; len++) {
        int cnt = bits[len - 1];
        if (cnt == 0) {
            maxcode[len] = -1;
            valoffset[len] = 0;
        } else {
            valoffset[len] = idx - code;
            if (idx + cnt > 256)
                return false;
            for (int j = 0; j < cnt; j++) {
                uint8_t sym = vals[idx++];
                if (len <= lut_bits) {
                    int shift = lut_bits - len;
                    uint32_t base = (uint32_t)code << shift;
                    uint32_t span = 1u << shift;
                    int16_t entry = (int16_t)((len << 8) | sym);
                    int16_t sk = 0;
                    if (skip_lut) {
                        if (sym == 0x00u) {
                            sk = (int16_t)(-len);
                        } else if (sym == 0xF0u) {
                            sk = (int16_t)((len << 8) | 16);
                        } else {
                            int run = sym >> 4;
                            int sz = sym & 0x0F;
                            if (sz > 0 && len + sz <= lut_bits)
                                sk = (int16_t)(((len + sz) << 8) | (run + 1));
                        }
                    }
                    for (uint32_t k = 0; k < span; k++) {
                        lut[base + k] = entry;
                        if (skip_lut)
                            skip_lut[base + k] = sk;
                    }
                }
                code++;
            }
            maxcode[len] = code - 1;
        }
        code <<= 1;
    }
    return true;
}

static int huff_decode_slow(uint32_t *bitbuf_p, int32_t *bitcnt_p,
                            const int32_t maxcode[17], const int32_t valoffset[17],
                            const uint8_t vals[256], int start_len)
{
    uint32_t bitbuf = *bitbuf_p;
    for (int len = start_len; len <= 16; len++) {
        int32_t code = (int32_t)(bitbuf >> (32 - len));
        if (code <= maxcode[len]) {
            *bitbuf_p = bitbuf << len;
            *bitcnt_p -= len;
            return vals[code + valoffset[len]];
        }
    }
    *bitbuf_p = bitbuf << 1;
    *bitcnt_p -= 1;
    return -1;
}

/* ----------------------------------------------------- scaled block decode */

static const uint8_t k_zz_to_4x4[25] = {
    0,  1,  4,  8,  5,  2,  3,  6,
    9, 12, 255, 13, 10,  7, 255, 255,
    255, 11, 14, 255, 255, 255, 255, 255,
    15
};

/* Inline fast refill using register-local bitbuf, bitcnt, p, end. */
#define ENSURE_BITS(need)                                                 \
    do {                                                                  \
        if (bitcnt < (need)) {                                            \
            while (bitcnt <= 24) {                                        \
                if (p < end) {                                            \
                    uint8_t b_ = *p;                                      \
                    if (b_ != 0xFFu) {                                    \
                        p++;                                              \
                        bitbuf |= (uint32_t)b_ << (24 - bitcnt);          \
                        bitcnt += 8;                                      \
                        continue;                                         \
                    }                                                     \
                }                                                         \
                s->p = p;                                                 \
                s->bitbuf = bitbuf;                                       \
                s->bitcnt = bitcnt;                                       \
                bits_fill_slow(s);                                        \
                p = s->p;                                                 \
                end = s->end;                                             \
                bitbuf = s->bitbuf;                                       \
                bitcnt = s->bitcnt;                                       \
                break;                                                    \
            }                                                             \
        }                                                                 \
    } while (0)

#define RECEIVE_EXTEND(dst, nbits)                                        \
    do {                                                                  \
        ENSURE_BITS(nbits);                                               \
        uint32_t v_ = bitbuf >> (32 - (nbits));                           \
        bitbuf <<= (nbits);                                               \
        bitcnt -= (nbits);                                                \
        int32_t vt_ = 1 << ((nbits) - 1);                                 \
        (dst) = ((int32_t)v_ < vt_) ? ((int32_t)v_ - (int32_t)(1u << (nbits)) + 1) \
                                    : (int32_t)v_;                        \
    } while (0)

/* Fast AC discard loop from coefficient index `k` up to 63 (or EOB). */
#define SKIP_REMAINING_AC()                                               \
    do {                                                                  \
        const int16_t *sk_lut_ = ac_tab->skip_lut;                        \
        while (k < 64) {                                                  \
            ENSURE_BITS(JPEG_THUMB_AC_BITS);                              \
            int16_t sk_ = sk_lut_[bitbuf >> (32 - JPEG_THUMB_AC_BITS)];   \
            if (sk_ > 0) {                                                \
                int tot_ = sk_ >> 8;                                      \
                bitbuf <<= tot_;                                          \
                bitcnt -= tot_;                                           \
                k += sk_ & 0xFF;                                          \
                continue;                                                 \
            }                                                             \
            if (sk_ < 0) {                                                \
                int len_ = -sk_;                                          \
                bitbuf <<= len_;                                          \
                bitcnt -= len_;                                           \
                break;                                                    \
            }                                                             \
            ENSURE_BITS(16);                                              \
            int16_t fast_ = ac_lut[bitbuf >> (32 - JPEG_THUMB_AC_BITS)];  \
            int rs_;                                                      \
            if (fast_ >= 0) {                                             \
                int len_ = fast_ >> 8;                                    \
                bitbuf <<= len_;                                          \
                bitcnt -= len_;                                           \
                rs_ = fast_ & 0xFF;                                       \
            } else {                                                      \
                rs_ = huff_decode_slow(&bitbuf, &bitcnt, ac_tab->maxcode, \
                                       ac_tab->valoffset, ac_tab->vals,   \
                                       JPEG_THUMB_AC_BITS + 1);           \
            }                                                             \
            if (rs_ <= 0)                                                 \
                break;                                                    \
            int run_ = rs_ >> 4;                                          \
            int sz_ = rs_ & 0x0F;                                         \
            if (sz_ == 0) {                                               \
                if (run_ == 15) {                                         \
                    k += 16;                                              \
                    continue;                                             \
                }                                                         \
                break;                                                    \
            }                                                             \
            k += run_ + 1;                                                \
            ENSURE_BITS(sz_);                                             \
            bitbuf <<= sz_;                                               \
            bitcnt -= sz_;                                                \
        }                                                                 \
    } while (0)

/* Fast DC decode into `f00` using register-local state. */
#define DECODE_DC(f00_dst)                                                \
    do {                                                                  \
        ENSURE_BITS(16);                                                  \
        int16_t dc_fast_ = dc_tab->lut[bitbuf >> (32 - JPEG_THUMB_DC_BITS)]; \
        int s_dc_;                                                        \
        if (dc_fast_ >= 0) {                                              \
            int len_ = dc_fast_ >> 8;                                     \
            bitbuf <<= len_;                                              \
            bitcnt -= len_;                                               \
            s_dc_ = dc_fast_ & 0xFF;                                      \
        } else {                                                          \
            s_dc_ = huff_decode_slow(&bitbuf, &bitcnt, dc_tab->maxcode,   \
                                     dc_tab->valoffset, dc_tab->vals,     \
                                     JPEG_THUMB_DC_BITS + 1);             \
        }                                                                 \
        int32_t diff_ = 0;                                                \
        if (s_dc_ > 0 && s_dc_ <= 11)                                     \
            RECEIVE_EXTEND(diff_, s_dc_);                                 \
        *dc_pred += diff_;                                                \
        (f00_dst) = (*dc_pred) * (int32_t)qt[0];                          \
    } while (0)

/* 1/8 scale (DC-only): outputs 1 pixel in out[0]. */
static void decode_block_1_8(Stream *s, const JpegDcTable *dc_tab, const JpegAcTable *ac_tab,
                             const uint16_t qt[64], int32_t *dc_pred, uint8_t *out)
{
    uint32_t bitbuf = s->bitbuf;
    int32_t bitcnt = s->bitcnt;
    const uint8_t *p = s->p;
    const uint8_t *end = s->end;
    const int16_t *ac_lut = ac_tab->lut;

    int32_t f00;
    DECODE_DC(f00);

    int k = 1;
    SKIP_REMAINING_AC();

    s->bitbuf = bitbuf;
    s->bitcnt = bitcnt;
    s->p = p;
    s->end = end;

    out[0] = clamp_u8(((f00 + 4) >> 3) + 128);
}

/* 1/4 scale (2x2 quadrant average): keeps only k in {0, 1, 2, 4} in 4 scalar
 * registers, then immediately enters the single-lookup skip_lut loop. */
static void decode_block_1_4(Stream *s, const JpegDcTable *dc_tab, const JpegAcTable *ac_tab,
                             const uint16_t qt[64], int32_t *dc_pred, uint8_t out[4])
{
    uint32_t bitbuf = s->bitbuf;
    int32_t bitcnt = s->bitcnt;
    const uint8_t *p = s->p;
    const uint8_t *end = s->end;
    const int16_t *ac_lut = ac_tab->lut;

    int32_t c0, c1 = 0, c4 = 0, c5 = 0;
    DECODE_DC(c0);

    int k = 1;
    while (k <= 4) {
        ENSURE_BITS(16);
        int16_t fast = ac_lut[bitbuf >> (32 - JPEG_THUMB_AC_BITS)];
        int rs;
        if (fast >= 0) {
            int len = fast >> 8;
            bitbuf <<= len;
            bitcnt -= len;
            rs = fast & 0xFF;
        } else {
            rs = huff_decode_slow(&bitbuf, &bitcnt, ac_tab->maxcode,
                                  ac_tab->valoffset, ac_tab->vals, JPEG_THUMB_AC_BITS + 1);
        }
        if (rs <= 0) {
            k = 64;
            break;
        }
        int run = rs >> 4;
        int sz = rs & 0x0F;
        if (sz == 0) {
            if (run == 15) {
                k += 16;
                break;
            }
            k = 64;
            break;
        }
        k += run;
        if (k <= 4) {
            if (k != 3) {               /* k==3 is (2,0), weight 0 in 2x2 avg */
                int32_t val;
                RECEIVE_EXTEND(val, sz);
                int32_t coeff = val * (int32_t)qt[k];
                if (k == 1)
                    c1 = coeff;
                else if (k == 2)
                    c4 = coeff;
                else
                    c5 = coeff;
            } else {
                ENSURE_BITS(sz);
                bitbuf <<= sz;
                bitcnt -= sz;
            }
        } else {
            ENSURE_BITS(sz);
            bitbuf <<= sz;
            bitcnt -= sz;
        }
        k++;
    }

    if (k < 64)
        SKIP_REMAINING_AC();

    s->bitbuf = bitbuf;
    s->bitcnt = bitcnt;
    s->p = p;
    s->end = end;

    int32_t s0 = (232 * c1) >> 8;
    int32_t s1 = (232 * c5) >> 8;
    int32_t t00 = c0 + s0, t01 = c0 - s0;
    int32_t cs0 = (232 * (c4 + s1)) >> 8;
    int32_t cs1 = (232 * (c4 - s1)) >> 8;

    out[0] = clamp_u8(((t00 + cs0 + 4) >> 3) + 128);
    out[1] = clamp_u8(((t01 + cs1 + 4) >> 3) + 128);
    out[2] = clamp_u8(((t00 - cs0 + 4) >> 3) + 128);
    out[3] = clamp_u8(((t01 - cs1 + 4) >> 3) + 128);
}

/* 1/2 scale (4x4 pair average): separable 4-point butterfly for small covers. */
static void decode_block_1_2(Stream *s, const JpegDcTable *dc_tab, const JpegAcTable *ac_tab,
                             const uint16_t qt[64], int32_t *dc_pred, uint8_t out[16])
{
    uint32_t bitbuf = s->bitbuf;
    int32_t bitcnt = s->bitcnt;
    const uint8_t *p = s->p;
    const uint8_t *end = s->end;
    const int16_t *ac_lut = ac_tab->lut;

    int32_t c[16];
    memset(c, 0, sizeof(c));
    DECODE_DC(c[0]);

    int k = 1;
    while (k <= 24) {
        ENSURE_BITS(16);
        int16_t fast = ac_lut[bitbuf >> (32 - JPEG_THUMB_AC_BITS)];
        int rs;
        if (fast >= 0) {
            int len = fast >> 8;
            bitbuf <<= len;
            bitcnt -= len;
            rs = fast & 0xFF;
        } else {
            rs = huff_decode_slow(&bitbuf, &bitcnt, ac_tab->maxcode,
                                  ac_tab->valoffset, ac_tab->vals, JPEG_THUMB_AC_BITS + 1);
        }
        if (rs <= 0) {
            k = 64;
            break;
        }
        int run = rs >> 4;
        int sz = rs & 0x0F;
        if (sz == 0) {
            if (run == 15) {
                k += 16;
                continue;
            }
            k = 64;
            break;
        }
        k += run;
        if (k >= 64)
            break;
        if (k <= 24) {
            uint8_t pos = k_zz_to_4x4[k];
            if (pos != 255) {
                int32_t val;
                RECEIVE_EXTEND(val, sz);
                c[pos] = val * (int32_t)qt[k];
            } else {
                ENSURE_BITS(sz);
                bitbuf <<= sz;
                bitcnt -= sz;
            }
        } else {
            ENSURE_BITS(sz);
            bitbuf <<= sz;
            bitcnt -= sz;
        }
        k++;
    }

    if (k < 64)
        SKIP_REMAINING_AC();

    s->bitbuf = bitbuf;
    s->bitcnt = bitcnt;
    s->p = p;
    s->end = end;

    int32_t tmp[16];
    for (int r = 0; r < 4; r++) {
        int32_t f0 = c[r * 4 + 0];
        int32_t f1 = c[r * 4 + 1];
        int32_t f2 = c[r * 4 + 2];
        int32_t f3 = c[r * 4 + 3];
        int32_t e0 = f0 * 256 + 237 * f2;
        int32_t e1 = f0 * 256 - 237 * f2;
        int32_t o0 = 328 * f1 + 115 * f3;
        int32_t o1 = 136 * f1 - 278 * f3;
        tmp[r * 4 + 0] = (e0 + o0) >> 8;
        tmp[r * 4 + 1] = (e1 + o1) >> 8;
        tmp[r * 4 + 2] = (e1 - o1) >> 8;
        tmp[r * 4 + 3] = (e0 - o0) >> 8;
    }
    for (int col = 0; col < 4; col++) {
        int32_t f0 = tmp[0 * 4 + col];
        int32_t f1 = tmp[1 * 4 + col];
        int32_t f2 = tmp[2 * 4 + col];
        int32_t f3 = tmp[3 * 4 + col];
        int32_t e0 = f0 * 256 + 237 * f2;
        int32_t e1 = f0 * 256 - 237 * f2;
        int32_t o0 = 328 * f1 + 115 * f3;
        int32_t o1 = 136 * f1 - 278 * f3;
        out[0 * 4 + col] = clamp_u8(((e0 + o0 + 1024) >> 11) + 128);
        out[1 * 4 + col] = clamp_u8(((e1 + o1 + 1024) >> 11) + 128);
        out[2 * 4 + col] = clamp_u8(((e1 - o1 + 1024) >> 11) + 128);
        out[3 * 4 + col] = clamp_u8(((e0 - o0 + 1024) >> 11) + 128);
    }
}

static void decode_block(Stream *s, const JpegDcTable *dc_tab, const JpegAcTable *ac_tab,
                         const uint16_t qt[64], int32_t *dc_pred, int scale_shift,
                         uint8_t out[16])
{
    if (scale_shift == 2)
        decode_block_1_4(s, dc_tab, ac_tab, qt, dc_pred, out);
    else if (scale_shift == 3)
        decode_block_1_8(s, dc_tab, ac_tab, qt, dc_pred, out);
    else
        decode_block_1_2(s, dc_tab, ac_tab, qt, dc_pred, out);
}

#undef ENSURE_BITS
#undef RECEIVE_EXTEND
#undef SKIP_REMAINING_AC
#undef DECODE_DC

/* ----------------------------------------------------- YCbCr & downscale */

static inline void ycbcr_to_rgb(int32_t y, int32_t cb, int32_t cr, uint8_t dst[3])
{
    int32_t dcb = cb - 128;
    int32_t dcr = cr - 128;
    int32_t r = y + ((359 * dcr + 128) >> 8);
    int32_t g = y - ((88 * dcb + 183 * dcr + 128) >> 8);
    int32_t b = y + ((454 * dcb + 128) >> 8);
    dst[0] = clamp_u8(r);
    dst[1] = clamp_u8(g);
    dst[2] = clamp_u8(b);
}

/* Fast 4:2:0 1/4-scale MCU (4x4 pixels): each chroma sample covers one 2x2
 * Y block, so YCbCr chroma terms are computed once per 4 pixels. */
static inline void emit_mcu_420_1_4(JpegThumbWork *work, uint32_t sx_base, uint32_t sw,
                                    uint32_t strip_rows)
{
    for (uint32_t q = 0; q < 4u; q++) {
        uint32_t by = q >> 1;
        uint32_t bx = q & 1u;
        uint32_t y0 = by * 2u;
        if (y0 >= strip_rows)
            continue;
        uint32_t x0 = sx_base + bx * 2u;
        if (x0 >= sw)
            continue;

        int32_t dcb = (int32_t)work->mcu_cb[q] - 128;
        int32_t dcr = (int32_t)work->mcu_cr[q] - 128;
        int32_t cr_r = (359 * dcr + 128) >> 8;
        int32_t cbcr_g = -((88 * dcb + 183 * dcr + 128) >> 8);
        int32_t cb_b = (454 * dcb + 128) >> 8;

        const uint8_t *yb = work->mcu_y[q];
        uint8_t *r0 = work->strip_rgb[y0] + x0 * 3u;
        int32_t yv = yb[0];
        r0[0] = clamp_u8(yv + cr_r);
        r0[1] = clamp_u8(yv + cbcr_g);
        r0[2] = clamp_u8(yv + cb_b);
        if (x0 + 1u < sw) {
            yv = yb[1];
            r0[3] = clamp_u8(yv + cr_r);
            r0[4] = clamp_u8(yv + cbcr_g);
            r0[5] = clamp_u8(yv + cb_b);
        }
        if (y0 + 1u < strip_rows) {
            uint8_t *r1 = work->strip_rgb[y0 + 1u] + x0 * 3u;
            yv = yb[2];
            r1[0] = clamp_u8(yv + cr_r);
            r1[1] = clamp_u8(yv + cbcr_g);
            r1[2] = clamp_u8(yv + cb_b);
            if (x0 + 1u < sw) {
                yv = yb[3];
                r1[3] = clamp_u8(yv + cr_r);
                r1[4] = clamp_u8(yv + cbcr_g);
                r1[5] = clamp_u8(yv + cb_b);
            }
        }
    }
}

static void accum_row(JpegThumbWork *work, const uint8_t *src_rgb, uint32_t sw, uint32_t dw)
{
    uint32_t acc = 0;
    uint32_t dx = 0;
    for (uint32_t sx = 0; sx < sw; sx++) {
        work->row_r[dx] += src_rgb[sx * 3 + 0];
        work->row_g[dx] += src_rgb[sx * 3 + 1];
        work->row_b[dx] += src_rgb[sx * 3 + 2];
        work->row_w[dx] += 1u;
        acc += dw;
        if (acc >= sw) {
            acc -= sw;
            dx++;
            if (dx >= dw)
                dx = dw - 1u;
        }
    }
}

/* Fixed-point reciprocals round(65536 / w) for w = 0..16, avoiding MIPS divu. */
static const uint32_t k_recip16[17] = {
    0u, 65536u, 32768u, 21845u, 16384u, 13107u, 10923u, 9362u,
    8192u, 7282u, 6554u, 5958u, 5461u, 5041u, 4681u, 4369u, 4096u
};

static void flush_out_row(JpegThumbWork *work, uint8_t *bgr_out, uint32_t stride,
                          uint16_t out_w, uint16_t out_h, uint32_t dy)
{
    if (dy >= out_h)
        return;
    uint8_t *dst = bgr_out + (uint32_t)(out_h - 1u - dy) * stride;
    for (uint32_t x = 0; x < out_w; x++) {
        uint32_t w = work->row_w[x];
        if (w > 0 && w <= 16u) {
            uint32_t inv = k_recip16[w];
            dst[x * 3 + 0] = (uint8_t)((work->row_b[x] * inv + 32768u) >> 16);
            dst[x * 3 + 1] = (uint8_t)((work->row_g[x] * inv + 32768u) >> 16);
            dst[x * 3 + 2] = (uint8_t)((work->row_r[x] * inv + 32768u) >> 16);
        } else if (w > 0) {
            uint32_t half = w >> 1;
            dst[x * 3 + 0] = (uint8_t)((work->row_b[x] + half) / w);
            dst[x * 3 + 1] = (uint8_t)((work->row_g[x] + half) / w);
            dst[x * 3 + 2] = (uint8_t)((work->row_r[x] + half) / w);
        } else {
            dst[x * 3 + 0] = 0;
            dst[x * 3 + 1] = 0;
            dst[x * 3 + 2] = 0;
        }
    }
    for (uint32_t p = (uint32_t)out_w * 3u; p < stride; p++)
        dst[p] = 0;

    memset(work->row_r, 0, out_w * sizeof(work->row_r[0]));
    memset(work->row_g, 0, out_w * sizeof(work->row_g[0]));
    memset(work->row_b, 0, out_w * sizeof(work->row_b[0]));
    memset(work->row_w, 0, out_w * sizeof(work->row_w[0]));
}

/* ----------------------------------------------------------- main decode */

typedef struct {
    uint8_t id;
    uint8_t h;
    uint8_t v;
    uint8_t qid;
    uint8_t dc_id;
    uint8_t ac_id;
} Comp;

static bool parse_dqt(Stream *s, JpegThumbWork *work, uint32_t seg_rem)
{
    while (seg_rem > 0) {
        int pq_tq = stream_getc(s);
        if (pq_tq < 0)
            return false;
        seg_rem--;
        int pq = pq_tq >> 4;
        int tq = pq_tq & 0x0F;
        if (tq > 3 || (pq != 0 && pq != 1))
            return false;
        uint32_t need = pq == 0 ? 64u : 128u;
        if (seg_rem < need)
            return false;
        if (pq == 0) {
            uint8_t tmp[64];
            if (!stream_read_bytes(s, tmp, 64))
                return false;
            for (int i = 0; i < 64; i++)
                work->qt[tq][i] = tmp[i];
        } else {
            uint8_t tmp[128];
            if (!stream_read_bytes(s, tmp, 128))
                return false;
            for (int i = 0; i < 64; i++)
                work->qt[tq][i] = (uint16_t)(((uint16_t)tmp[i * 2] << 8) | tmp[i * 2 + 1]);
        }
        work->qt_valid[tq] = 1;
        seg_rem -= need;
    }
    return true;
}

static bool parse_dht(Stream *s, JpegThumbWork *work, uint32_t seg_rem)
{
    while (seg_rem > 0) {
        int tc_th = stream_getc(s);
        if (tc_th < 0)
            return false;
        seg_rem--;
        int tc = tc_th >> 4;
        int th = tc_th & 0x0F;
        if ((tc != 0 && tc != 1) || th > 3 || seg_rem < 16u)
            return false;
        uint8_t *bits = tc == 0 ? work->dc[th].bits : work->ac[th].bits;
        uint8_t *vals = tc == 0 ? work->dc[th].vals : work->ac[th].vals;
        if (!stream_read_bytes(s, bits, 16))
            return false;
        seg_rem -= 16u;
        uint32_t total = 0;
        for (int i = 0; i < 16; i++)
            total += bits[i];
        if (total > 256u || seg_rem < total)
            return false;
        if (total > 0 && !stream_read_bytes(s, vals, total))
            return false;
        seg_rem -= total;
        if (tc == 0) {
            if (!huff_build_impl(bits, vals, work->dc[th].maxcode,
                                 work->dc[th].valoffset, work->dc[th].lut, NULL,
                                 JPEG_THUMB_DC_BITS))
                return false;
            work->dc[th].valid = true;
        } else {
            if (!huff_build_impl(bits, vals, work->ac[th].maxcode,
                                 work->ac[th].valoffset, work->ac[th].lut,
                                 work->ac[th].skip_lut, JPEG_THUMB_AC_BITS))
                return false;
            work->ac[th].valid = true;
        }
    }
    return true;
}

static bool decode_stream(Stream *st, JpegThumbWork *work, uint8_t *bgr_out,
                          uint16_t *out_w, uint16_t *out_h)
{
    memset(work->qt_valid, 0, sizeof(work->qt_valid));
    for (int i = 0; i < 4; i++) {
        work->dc[i].valid = false;
        work->ac[i].valid = false;
    }

    if (stream_getc(st) != 0xFF || stream_getc(st) != 0xD8)
        return false;

    uint16_t width = 0, height = 0;
    uint8_t nf = 0;
    Comp comp[3];
    memset(comp, 0, sizeof(comp));
    uint16_t restart_interval = 0;
    bool have_sof = false;
    bool have_sos = false;

    while (!have_sos) {
        int c = stream_getc(st);
        if (c != 0xFF)
            return false;
        int m;
        do {
            m = stream_getc(st);
            if (m < 0)
                return false;
        } while (m == 0xFF);

        if (m == 0xD9)
            return false;
        if (m == 0x01 || (m >= 0xD0 && m <= 0xD7))
            continue;

        uint8_t len_b[2];
        if (!stream_read_bytes(st, len_b, 2))
            return false;
        uint32_t seg_len = ((uint32_t)len_b[0] << 8) | len_b[1];
        if (seg_len < 2u)
            return false;
        uint32_t rem = seg_len - 2u;

        if (m == 0xDB) {
            if (!parse_dqt(st, work, rem))
                return false;
        } else if (m == 0xC4) {
            if (!parse_dht(st, work, rem))
                return false;
        } else if (m == 0xDD) {
            if (rem != 2u)
                return false;
            uint8_t dri_b[2];
            if (!stream_read_bytes(st, dri_b, 2))
                return false;
            restart_interval = (uint16_t)(((uint16_t)dri_b[0] << 8) | dri_b[1]);
        } else if (m == 0xC0) {
            if (rem < 6u)
                return false;
            uint8_t hdr[6];
            if (!stream_read_bytes(st, hdr, 6))
                return false;
            if (hdr[0] != 8u)
                return false;
            height = (uint16_t)(((uint16_t)hdr[1] << 8) | hdr[2]);
            width = (uint16_t)(((uint16_t)hdr[3] << 8) | hdr[4]);
            nf = hdr[5];
            if (width == 0 || height == 0 || (nf != 1u && nf != 3u) ||
                rem != 6u + (uint32_t)nf * 3u)
                return false;
            for (uint8_t i = 0; i < nf; i++) {
                uint8_t cb[3];
                if (!stream_read_bytes(st, cb, 3))
                    return false;
                comp[i].id = cb[0];
                comp[i].h = cb[1] >> 4;
                comp[i].v = cb[1] & 0x0F;
                comp[i].qid = cb[2];
                if (comp[i].qid > 3u || comp[i].h == 0 || comp[i].v == 0)
                    return false;
            }
            if (nf == 1u) {
                if (comp[0].h != 1u || comp[0].v != 1u)
                    return false;
            } else {
                if (comp[0].h > 2u || comp[0].v > 2u ||
                    comp[1].h != 1u || comp[1].v != 1u ||
                    comp[2].h != 1u || comp[2].v != 1u)
                    return false;
            }
            have_sof = true;
        } else if (m >= 0xC1 && m <= 0xCF) {
            return false;
        } else if (m == 0xDA) {
            if (!have_sof || rem < 1u)
                return false;
            int ns = stream_getc(st);
            if (ns != (int)nf || rem != 1u + (uint32_t)ns * 2u + 3u)
                return false;
            for (int i = 0; i < ns; i++) {
                uint8_t sb[2];
                if (!stream_read_bytes(st, sb, 2))
                    return false;
                int found = -1;
                for (int j = 0; j < nf; j++) {
                    if (comp[j].id == sb[0]) {
                        found = j;
                        break;
                    }
                }
                if (found != i)
                    return false;
                comp[i].dc_id = sb[1] >> 4;
                comp[i].ac_id = sb[1] & 0x0F;
                if (comp[i].dc_id > 3u || comp[i].ac_id > 3u)
                    return false;
            }
            uint8_t tail[3];
            if (!stream_read_bytes(st, tail, 3))
                return false;
            if (tail[0] != 0 || tail[1] != 63 || tail[2] != 0)
                return false;
            have_sos = true;
        } else {
            if (!stream_skip(st, rem))
                return false;
        }
    }

    for (int i = 0; i < nf; i++) {
        if (!work->qt_valid[comp[i].qid] ||
            !work->dc[comp[i].dc_id].valid ||
            !work->ac[comp[i].ac_id].valid)
            return false;
    }

    uint16_t dw, dh;
    jpeg_thumb_dims(width, height, &dw, &dh);

    uint16_t max_dim = width > height ? width : height;
    int scale_shift = (max_dim >= 512u) ? 3 : ((max_dim >= 256u) ? 2 : 1);
    uint32_t sw = ((uint32_t)width + (1u << scale_shift) - 1u) >> scale_shift;
    uint32_t sh = ((uint32_t)height + (1u << scale_shift) - 1u) >> scale_shift;
    while (scale_shift > 1 && (sw < dw || sh < dh)) {
        scale_shift--;
        sw = ((uint32_t)width + (1u << scale_shift) - 1u) >> scale_shift;
        sh = ((uint32_t)height + (1u << scale_shift) - 1u) >> scale_shift;
    }
    uint32_t blk_shift = (uint32_t)(3 - scale_shift);
    uint32_t blk_dim = 1u << blk_shift;
    uint32_t blk_mask = blk_dim - 1u;
    if (sw == 0 || sh == 0 || sw > STRIP_MAX_W || sw < dw || sh < dh)
        return false;

    uint32_t stride = jpeg_thumb_row_stride(dw);
    *out_w = dw;
    *out_h = dh;

    uint32_t h_max = comp[0].h;
    uint32_t v_max = comp[0].v;
    uint32_t mcu_px_w = h_max * 8u;
    uint32_t mcu_px_h = v_max * 8u;
    uint32_t mcu_cols = ((uint32_t)width + mcu_px_w - 1u) / mcu_px_w;
    uint32_t mcu_rows = ((uint32_t)height + mcu_px_h - 1u) / mcu_px_h;
    uint32_t mcu_sw = h_max << blk_shift;
    uint32_t mcu_sh = v_max << blk_shift;

    memset(work->row_r, 0, dw * sizeof(work->row_r[0]));
    memset(work->row_g, 0, dw * sizeof(work->row_g[0]));
    memset(work->row_b, 0, dw * sizeof(work->row_b[0]));
    memset(work->row_w, 0, dw * sizeof(work->row_w[0]));

    int32_t dc_pred[3] = { 0, 0, 0 };
    uint32_t mcu_until_rst = restart_interval;
    uint32_t y_acc = 0;
    uint32_t dy = 0;

    const JpegDcTable *y_dc = &work->dc[comp[0].dc_id];
    const JpegAcTable *y_ac = &work->ac[comp[0].ac_id];
    const uint16_t *y_qt = work->qt[comp[0].qid];
    const JpegDcTable *cb_dc = nf == 3u ? &work->dc[comp[1].dc_id] : NULL;
    const JpegAcTable *cb_ac = nf == 3u ? &work->ac[comp[1].ac_id] : NULL;
    const uint16_t *cb_qt = nf == 3u ? work->qt[comp[1].qid] : NULL;
    const JpegDcTable *cr_dc = nf == 3u ? &work->dc[comp[2].dc_id] : NULL;
    const JpegAcTable *cr_ac = nf == 3u ? &work->ac[comp[2].ac_id] : NULL;
    const uint16_t *cr_qt = nf == 3u ? work->qt[comp[2].qid] : NULL;
    uint32_t y_blocks = h_max * v_max;
    bool fast_420_1_4 = (nf == 3u && h_max == 2u && v_max == 2u && scale_shift == 2);

    for (uint32_t my = 0; my < mcu_rows; my++) {
        uint32_t sy_base = my * mcu_sh;
        uint32_t strip_rows = (sy_base + mcu_sh <= sh) ? mcu_sh : (sh > sy_base ? sh - sy_base : 0);

        for (uint32_t mx = 0; mx < mcu_cols; mx++) {
            if (restart_interval > 0 && mcu_until_rst == 0) {
                st->bitbuf = 0;
                st->bitcnt = 0;
                if (st->hit_marker) {
                    st->hit_marker = false;
                } else {
                    int b;
                    while ((b = stream_getc(st)) >= 0) {
                        if (b != 0xFF)
                            continue;
                        do {
                            b = stream_getc(st);
                        } while (b == 0xFF);
                        if (b < 0 || (b >= 0xD0 && b <= 0xD7) || b == 0xD9)
                            break;
                    }
                }
                dc_pred[0] = dc_pred[1] = dc_pred[2] = 0;
                mcu_until_rst = restart_interval;
            }
            if (restart_interval > 0)
                mcu_until_rst--;

            if (fast_420_1_4) {
                decode_block_1_4(st, y_dc, y_ac, y_qt, &dc_pred[0], work->mcu_y[0]);
                decode_block_1_4(st, y_dc, y_ac, y_qt, &dc_pred[0], work->mcu_y[1]);
                decode_block_1_4(st, y_dc, y_ac, y_qt, &dc_pred[0], work->mcu_y[2]);
                decode_block_1_4(st, y_dc, y_ac, y_qt, &dc_pred[0], work->mcu_y[3]);
                decode_block_1_4(st, cb_dc, cb_ac, cb_qt, &dc_pred[1], work->mcu_cb);
                decode_block_1_4(st, cr_dc, cr_ac, cr_qt, &dc_pred[2], work->mcu_cr);
                emit_mcu_420_1_4(work, mx * 4u, sw, strip_rows);
                continue;
            }

            for (uint32_t b = 0; b < y_blocks; b++) {
                decode_block(st, y_dc, y_ac, y_qt, &dc_pred[0], scale_shift, work->mcu_y[b]);
            }
            if (nf == 3u) {
                decode_block(st, cb_dc, cb_ac, cb_qt, &dc_pred[1], scale_shift, work->mcu_cb);
                decode_block(st, cr_dc, cr_ac, cr_qt, &dc_pred[2], scale_shift, work->mcu_cr);
            }

            uint32_t sx_base = mx * mcu_sw;
            uint32_t lx_max = (sx_base + mcu_sw <= sw) ? mcu_sw : (sw - sx_base);
            for (uint32_t ly = 0; ly < strip_rows; ly++) {
                uint32_t by = ly >> blk_shift;
                uint32_t py = ly & blk_mask;
                uint32_t cy = v_max == 2u ? (ly >> 1) : ly;
                uint8_t *row_dst = work->strip_rgb[ly] + sx_base * 3u;

                for (uint32_t lx = 0; lx < lx_max; lx++) {
                    uint32_t bx = lx >> blk_shift;
                    uint32_t px = lx & blk_mask;
                    uint8_t yv = work->mcu_y[by * h_max + bx][(py << blk_shift) + px];
                    if (nf == 1u) {
                        row_dst[lx * 3 + 0] = yv;
                        row_dst[lx * 3 + 1] = yv;
                        row_dst[lx * 3 + 2] = yv;
                    } else {
                        uint32_t cx = h_max == 2u ? (lx >> 1) : lx;
                        uint32_t cidx = (cy << blk_shift) + cx;
                        ycbcr_to_rgb(yv, work->mcu_cb[cidx], work->mcu_cr[cidx],
                                     row_dst + lx * 3u);
                    }
                }
            }
        }

        for (uint32_t ly = 0; ly < strip_rows; ly++) {
            accum_row(work, work->strip_rgb[ly], sw, dw);
            y_acc += dh;
            if (y_acc >= sh) {
                y_acc -= sh;
                flush_out_row(work, bgr_out, stride, dw, dh, dy);
                dy++;
            }
        }
    }

    while (dy < dh) {
        flush_out_row(work, bgr_out, stride, dw, dh, dy);
        dy++;
    }

    return true;
}

bool jpeg_thumb_decode_bgr(FlacReadFn read, void *ctx, uint32_t offset, uint32_t length,
                           JpegThumbWork *work, uint8_t *bgr_out,
                           uint16_t *out_w, uint16_t *out_h)
{
    if (!read || !work || !bgr_out || !out_w || !out_h || length < 16u)
        return false;
    Stream st;
    memset(&st, 0, sizeof(st));
    st.read = read;
    st.ctx = ctx;
    st.base = offset;
    st.len = length;
    st.inbuf = work->inbuf;
    st.p = work->inbuf;
    st.end = work->inbuf;
    return decode_stream(&st, work, bgr_out, out_w, out_h);
}

bool jpeg_thumb_decode_mem_bgr(const uint8_t *jpeg, uint32_t length,
                               JpegThumbWork *work, uint8_t *bgr_out,
                               uint16_t *out_w, uint16_t *out_h)
{
    if (!jpeg || !work || !bgr_out || !out_w || !out_h || length < 16u)
        return false;
    Stream st;
    memset(&st, 0, sizeof(st));
    st.len = length;
    st.p = jpeg;
    st.end = jpeg + length;
    return decode_stream(&st, work, bgr_out, out_w, out_h);
}
