/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - tests for hrir.c: the output against a direct convolution of each
 * channel with the response of its speaker to each ear, for every layout. The
 * low-frequency channel is filtered instead, and goes to both ears alike.
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

#include "hrir.h"
#include "hrir_data.h"
#include "test.h"

#define FRAMES 4000
#define RATE   48000

typedef const float (*Filter)[HRIR_PADDED];

/* The FLAC format's channel order. */
enum { NONE, FL, FR, FC, LFE, BL, BR, SL, SR, BC };
static const uint8_t k_layouts[9][8] = {
    [3] = { FL, FR, FC },
    [4] = { FL, FR, BL, BR },
    [5] = { FL, FR, FC, BL, BR },
    [6] = { FL, FR, FC, LFE, BL, BR },
    [7] = { FL, FR, FC, LFE, BC, SL, SR },
    [8] = { FL, FR, FC, LFE, BL, BR, SL, SR },
};

static double tap(Filter f, int t)
{
    return f[0][HRIR_TAPS - 1 - t];
}

/* What sample `t` of a speaker's response adds to the left and right ears. */
static void response(int speaker, int t, double *left, double *right)
{
    Filter mid, side;
    switch (speaker) {
    case FC: *left = *right = tap(k_hrir_fc, t); return;
    case BC: *left = *right = tap(k_hrir_bc, t); return;
    case FL: case FR: mid = k_hrir_fl_mid; side = k_hrir_fl_side; break;
    case BL: case BR: mid = k_hrir_bl_mid; side = k_hrir_bl_side; break;
    default: mid = k_hrir_sl_mid; side = k_hrir_sl_side; break;
    }
    double near = tap(mid, t) + tap(side, t);
    double far = tap(mid, t) - tap(side, t);
    bool is_left = speaker == FL || speaker == BL || speaker == SL;
    *left = is_left ? near : far;
    *right = is_left ? far : near;
}

static void against_convolution(unsigned channels)
{
    static int16_t in[FRAMES * 8], out[FRAMES * 2];
    srand(channels);
    for (unsigned i = 0; i < FRAMES * channels; i++)
        in[i] = (int16_t)(rand() % 8000 - 4000);

    /* In pieces of any size: they must join without a seam. */
    HrirState *s = hrir_create(RATE);
    CHECK(s != NULL);
    for (unsigned done = 0; done < FRAMES;) {
        unsigned n = 1 + (unsigned)rand() % 700;
        if (n > FRAMES - done)
            n = FRAMES - done;
        hrir_process(s, in + done * channels, out + done * 2, n, channels);
        done += n;
    }
    hrir_destroy(s);

    double worst = 0, low = 0;
    for (int i = 0; i < FRAMES; i++) {
        double ears[2] = { 0, 0 };
        for (unsigned c = 0; c < channels; c++) {
            int speaker = k_layouts[channels][c];
            if (speaker == LFE) {           /* one-pole low-pass at 240 Hz */
                low += 1508.0 / RATE * (in[(unsigned)i * channels + c] - low);
                ears[0] += 0.28 * low;
                ears[1] += 0.28 * low;
                continue;
            }
            for (int t = 0; t < HRIR_TAPS && t <= i; t++) {
                double x = in[(unsigned)(i - t) * channels + c], left, right;
                response(speaker, t, &left, &right);
                ears[0] += x * left;
                ears[1] += x * right;
            }
        }
        for (int ear = 0; ear < 2; ear++)
            worst = fmax(worst, fabs(out[i * 2 + ear] - ears[ear]));
    }
    CHECK(worst < 0.6);                     /* only the rounding */
}

/* The tables themselves: a left speaker sounds louder, and first, in the left
 * ear. Returns how many samples later it reaches the right one. */
static int ear_delay(int speaker)
{
    double energy[2] = { 0, 0 }, peak[2] = { 0, 0 };
    int arrival[2] = { 0, 0 };
    for (int t = 0; t < HRIR_TAPS; t++) {
        double ears[2];
        response(speaker, t, &ears[0], &ears[1]);
        for (int e = 0; e < 2; e++) {
            energy[e] += ears[e] * ears[e];
            if (fabs(ears[e]) > peak[e]) {
                peak[e] = fabs(ears[e]);
                arrival[e] = t;
            }
        }
    }
    CHECK(energy[0] > 2 * energy[1]);
    CHECK(arrival[0] < arrival[1]);
    return arrival[1] - arrival[0];
}

/* The VFPU reads whole groups of 4: each copy must be the same, shifted. */
static void aligned_copies(Filter f)
{
    CHECK_EQ((uintptr_t)f % 16, 0);
    for (int p = 0; p < 4; p++)
        for (int i = 0; i < HRIR_PADDED; i++)
            CHECK(f[p][i] == (i >= p && i < p + HRIR_TAPS ? f[0][i - p] : 0.0f));
}

void test_hrir(void)
{
    const Filter filters[] = { k_hrir_fc, k_hrir_bc, k_hrir_fl_mid, k_hrir_fl_side,
                               k_hrir_sl_mid, k_hrir_sl_side, k_hrir_bl_mid, k_hrir_bl_side };
    for (unsigned i = 0; i < sizeof(filters) / sizeof(filters[0]); i++)
        aligned_copies(filters[i]);
    int side_delay = ear_delay(SL);         /* the longest way around the head */
    CHECK(side_delay > ear_delay(FL));
    CHECK(side_delay > ear_delay(BL));
    for (unsigned channels = 3; channels <= 8; channels++)
        against_convolution(channels);
}
