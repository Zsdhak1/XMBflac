/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - just enough JPEG parsing to vet a cover image. Pure code.
 */
#ifndef XMBFLAC_JPEG_H
#define XMBFLAC_JPEG_H

#include <stdbool.h>
#include <stdint.h>

#include "flac_meta.h"              /* FlacReadFn */

typedef struct {
    uint16_t width;
    uint16_t height;
    bool huffman_dct;               /* SOF0-2: baseline, extended or progressive */
    bool fast_thumb;                /* 8-bit SOF0 suitable for jpeg_thumb_decode_bgr */
} JpegInfo;

/*
 * Reads the JPEG at [offset, offset + len) up to its frame header. Returns
 * false if it does not start with SOI or no frame header comes before the
 * image data.
 */
bool jpeg_probe(FlacReadFn read, void *ctx, uint32_t offset, uint32_t len, JpegInfo *info);

#endif /* XMBFLAC_JPEG_H */
