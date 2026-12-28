/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - 80-tap SADIE II D1 HRIR virtual surround convolver.
 *
 * Uses symmetric Mid/Side decomposition to halve convolution count and
 * 4-phase aligned 84-float (21 VFPU quad) reversed kernels so lv.q is always
 * 16-byte aligned on PSP.
 */
#ifndef XMBFLAC_HRIR_H
#define XMBFLAC_HRIR_H

#include <stdint.h>

typedef struct HrirState HrirState;

/* Allocates and initializes an HRIR convolver state (16-byte aligned via mem_alloc). */
HrirState *hrir_create(uint32_t rate);

/* Frees an HRIR state (accepts NULL). */
void hrir_destroy(HrirState *s);

/* Clears convolution history and LFE filter state (called after seeking). */
void hrir_reset(HrirState *s);

/* Convolves `frames` interleaved 3..8-channel int16_t frames into stereo int16_t `dst`. */
void hrir_process(HrirState *s, const int16_t *src, int16_t *dst,
                  uint32_t frames, unsigned ch);

#endif /* XMBFLAC_HRIR_H */
