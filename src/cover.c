/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - the cover image slot (see cover.h).
 */
#include <string.h>

#include "cover.h"
#include "jpeg.h"
#include "jpeg_thumb.h"

#define SOI_SIZE 2

bool cover_prepare(FlacReadFn read, void *ctx, const FlacPicture *picture,
                   uint32_t slot_size, Cover *cover)
{
    JpegInfo jpeg;
    memset(cover, 0, sizeof(*cover));

    if (picture->length <= SOI_SIZE || COVER_LEAD + picture->length - SOI_SIZE > slot_size)
        return false;
    if (!jpeg_probe(read, ctx, picture->offset, picture->length, &jpeg))
        return false;
    if (!jpeg.huffman_dct || jpeg.width == 0 || jpeg.height == 0 ||
        jpeg.width > COVER_MAX_DIM || jpeg.height > COVER_MAX_DIM)
        return false;

    cover->offset = picture->offset;
    cover->length = picture->length;
    cover->width = jpeg.width;
    cover->height = jpeg.height;
    cover->fast_thumb = (jpeg.fast_thumb &&
                         (jpeg.width >= JPEG_THUMB_MIN_SRC ||
                          jpeg.height >= JPEG_THUMB_MIN_SRC)) ? 1u : 0u;
    return true;
}

void cover_read(const Cover *cover, uint32_t pos, uint8_t *dst, uint32_t len,
                FlacReadFn read, void *ctx)
{
    static const uint8_t lead[] = {
        0xFF, 0xD8, 0xFF, 0xFE, (COVER_LEAD - 4) >> 8, (COVER_LEAD - 4) & 0xFF,
    };

    memset(dst, 0, len);
    if (cover->length == 0)
        return;
    for (uint32_t i = pos; i < sizeof(lead) && i - pos < len; i++)
        dst[i - pos] = lead[i];

    /* The JPEG after its SOI; a short read leaves zeros. */
    uint32_t jpeg_end = COVER_LEAD + cover->length - SOI_SIZE;
    if (pos + len <= COVER_LEAD || pos >= jpeg_end)
        return;
    uint32_t from = pos > COVER_LEAD ? pos : COVER_LEAD;
    uint32_t to = pos + len < jpeg_end ? pos + len : jpeg_end;
    read(ctx, cover->offset + SOI_SIZE + (from - COVER_LEAD), dst + (from - pos), to - from);
}

void cover_read_bmp(const Cover *cover, uint32_t pos, uint8_t *dst, uint32_t len,
                    const uint8_t *pixels, uint32_t pixel_len)
{
    memset(dst, 0, len);
    if (cover->length == 0)
        return;

    if (pos < JPEG_THUMB_BMP_HDR) {
        uint8_t hdr[JPEG_THUMB_BMP_HDR];
        uint16_t tw, th;
        jpeg_thumb_dims(cover->width, cover->height, &tw, &th);
        jpeg_thumb_write_bmp_header(tw, th, JPEG_THUMB_BMP_HDR, hdr);
        uint32_t avail = JPEG_THUMB_BMP_HDR - pos;
        uint32_t n = avail < len ? avail : len;
        memcpy(dst, hdr + pos, n);
    }

    if (!pixels || pixel_len == 0)
        return;
    uint32_t pix_end = JPEG_THUMB_BMP_HDR + pixel_len;
    if (pos + len <= JPEG_THUMB_BMP_HDR || pos >= pix_end)
        return;
    uint32_t from = pos > JPEG_THUMB_BMP_HDR ? pos : JPEG_THUMB_BMP_HDR;
    uint32_t to = pos + len < pix_end ? pos + len : pix_end;
    memcpy(dst + (from - pos), pixels + (from - JPEG_THUMB_BMP_HDR), to - from);
}
