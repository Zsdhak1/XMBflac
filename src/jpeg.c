/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - JPEG frame header lookup (see jpeg.h).
 *
 * A JPEG is a sequence of segments "FF <marker> <16-bit length> <data>",
 * starting with SOI (FF D8). The frame header (SOFn) gives the dimensions
 * and, through n, the coding process. For Baseline DCT (SOF0), probing
 * continues through the remaining header segments to SOS so `fast_thumb` is
 * only enabled when the image is a standard single-scan YCbCr or grayscale
 * stream with embedded Huffman tables (guaranteeing jpeg_thumb can decode it).
 */
#include "jpeg.h"

#define MAX_SEGMENTS 64             /* headers come early in practice */

static bool is_sof(uint8_t m)
{
    /* C0..CF, except DHT (C4), JPG (C8) and DAC (CC). */
    return m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC;
}

bool jpeg_probe(FlacReadFn read, void *ctx, uint32_t offset, uint32_t len, JpegInfo *info)
{
    uint8_t b[9];

    if (len < 4 || read(ctx, offset, b, 2) != 2 || b[0] != 0xFF || b[1] != 0xD8)
        return false;

    bool have_sof = false;
    bool sof_fast_ok = false;
    bool seen_dht = false;
    bool adobe_rgb = false;
    uint8_t sof_nf = 0;
    uint8_t sof_ids[3] = { 0, 0, 0 };

    uint32_t p = 2;
    for (int i = 0; i < MAX_SEGMENTS && p + 4u <= len; i++) {
        uint32_t avail = len - p;
        uint32_t want = avail < sizeof(b) ? avail : sizeof(b);
        if (read(ctx, offset + p, b, want) != (int)want || b[0] != 0xFF)
            return have_sof;
        uint8_t m = b[1];
        if (m == 0xFF) {                /* fill byte before a marker */
            p++;
            continue;
        }
        if (m == 0xD9)                  /* EOI */
            return have_sof;
        if (m == 0x01 || (m >= 0xD0 && m <= 0xD7)) {
            p += 2;
            continue;
        }
        uint32_t seg = ((uint32_t)b[2] << 8) | b[3];
        if (seg < 2u || p + 2u + seg > len)
            return have_sof;

        if (m == 0xC4) {                /* DHT */
            seen_dht = true;
        } else if (m == 0xEE && seg >= 14u) {   /* APP14: Adobe colorspace */
            uint8_t app[12];
            if (read(ctx, offset + p + 4u, app, sizeof(app)) == (int)sizeof(app) &&
                app[0] == 'A' && app[1] == 'd' && app[2] == 'o' &&
                app[3] == 'b' && app[4] == 'e' && app[11] != 1u)
                adobe_rgb = true;       /* 0 = RGB/CMYK, 2 = YCCK; only 1 is YCbCr */
        } else if (is_sof(m) && !have_sof) {
            if (want < sizeof(b))
                return false;
            info->height = (uint16_t)(((uint32_t)b[5] << 8) | b[6]);
            info->width = (uint16_t)(((uint32_t)b[7] << 8) | b[8]);
            info->huffman_dct = m <= 0xC2;
            info->fast_thumb = false;
            have_sof = true;

            if (m != 0xC0)
                return true;            /* non-baseline: no need to scan further */

            if (b[4] == 8u && p + 10u <= len) {
                uint8_t nf_buf[10];
                uint32_t nf_avail = len - (p + 9u);
                uint32_t nf_want = nf_avail < sizeof(nf_buf) ? nf_avail : sizeof(nf_buf);
                if (nf_want >= 4u &&
                    read(ctx, offset + p + 9u, nf_buf, nf_want) == (int)nf_want) {
                    uint8_t nf = nf_buf[0];
                    if (nf == 1u && seg == 11u && nf_buf[2] == 0x11u && nf_buf[3] <= 3u) {
                        sof_nf = 1;
                        sof_ids[0] = nf_buf[1];
                        sof_fast_ok = true;
                    } else if (nf == 3u && seg == 17u && nf_want == 10u &&
                               nf_buf[1] == 1u && nf_buf[4] == 2u && nf_buf[7] == 3u &&
                               nf_buf[3] <= 3u && nf_buf[6] <= 3u && nf_buf[9] <= 3u) {
                        uint8_t h0 = nf_buf[2] >> 4, v0 = nf_buf[2] & 0x0Fu;
                        if ((h0 == 1u || h0 == 2u) && (v0 == 1u || v0 == 2u) &&
                            nf_buf[5] == 0x11u && nf_buf[8] == 0x11u) {
                            sof_nf = 3;
                            sof_ids[0] = 1;
                            sof_ids[1] = 2;
                            sof_ids[2] = 3;
                            sof_fast_ok = true;
                        }
                    }
                }
            }
            if (!sof_fast_ok)
                return true;
        } else if (m == 0xDA) {         /* SOS */
            if (!have_sof)
                return false;
            if (sof_fast_ok && seen_dht && !adobe_rgb &&
                seg == 6u + (uint32_t)sof_nf * 2u) {
                uint8_t sos[10];        /* 1 + 3*2 + 3 = 10 bytes max */
                uint32_t need = seg - 2u;
                if (need <= sizeof(sos) &&
                    read(ctx, offset + p + 4u, sos, need) == (int)need &&
                    sos[0] == sof_nf &&
                    sos[need - 3u] == 0u && sos[need - 2u] == 63u && sos[need - 1u] == 0u) {
                    bool order_ok = true;
                    for (uint8_t c = 0; c < sof_nf; c++) {
                        uint8_t cid = sos[1u + c * 2u];
                        uint8_t td_ta = sos[2u + c * 2u];
                        if (cid != sof_ids[c] || (td_ta >> 4) > 3u || (td_ta & 0x0Fu) > 3u) {
                            order_ok = false;
                            break;
                        }
                    }
                    if (order_ok)
                        info->fast_thumb = true;
                }
            }
            return true;
        }
        p += 2u + seg;
    }
    return have_sof;
}
