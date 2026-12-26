/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - FLAC decoder (see flac_decoder.h). Compiled with -O3.
 *
 * Supports 1..8 channels (VFPU-accelerated 80-tap SADIE II D1 HRIR virtual
 * surround by default, or ITU-R BS.775 Q14 downmix with
 * -DXMBFLAC_VIRTUAL_SURROUND=0)
 * and all FLAC sample rates up to 655350 Hz (11-tap half-band anti-aliased
 * FIR decimation for even integer ratios like 96->48, 192->48, 384->48 kHz;
 * box-average decimation for odd ratios; division-free rational linear
 * interpolation for non-integer ratios like 64->48 kHz).
 *
 * Standard 1/2-channel files at native XMB rates use MODE_PASSTHROUGH with
 * zero extra allocation and zero resampling overhead.
 *
 * Sequential reads bypass dr_flac's CRC-16 check (~30% CPU savings on PSP),
 * while seeks re-enable full CRC-8 + CRC-16 validation for binary search.
 */
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "drflac_config.h"
#include "flac_decoder.h"
#include "hrir.h"
#include "mem.h"
#include "wav.h"

/* 16 KiB heap-backed read-ahead window (zero kernel stack cost): serves
 * dr_flac's 8 KiB refills and tiny header reads in larger Memory Stick batches. */
#define WINDOW_SIZE     16384

/* Frames decoded aside for reads that start mid-frame or into an odd
 * address (dr_flac writes int16_t, which must be 2-byte aligned). */
#define BOUNCE_FRAMES   256

/* Scratch sample buffer for multi-channel downmixing (8 KiB). */
#define RAW_BUF_SAMPLES 4096

/* Enable VFPU-accelerated SADIE II D1 HRIR virtual surround for 3..8-channel
 * FLACs (OpenAL Soft Default HRTF). Set to 0 to build the plain ITU-R BS.775
 * linear stereo downmixer. */
#ifndef XMBFLAC_VIRTUAL_SURROUND
#define XMBFLAC_VIRTUAL_SURROUND 1
#endif

/* Chunk sizes for half-band FIR decimation and multi-channel HRIR batching. */
#define DECIM_CHUNK     256
#define DECIM_MC_CHUNK  128
#define MAX_IN_CH       8

/* 11-tap symmetric half-band FIR (unity DC gain = 32768, zero at Nyquist):
 *   h = [459, 0, -2195, 0, 9928, 16384, 9928, 0, -2195, 0, 459] / 32768
 * Needs 10 history samples at the 2x intermediate rate:
 *   out[m] = FIR(in2x[2*m - 5 .. 2*m + 5]). */
#define FIR_HIST_LEN    10
#define FIR_HALF        5
#define FIR_C0          16384
#define FIR_C1          9928
#define FIR_C3          (-2195)
#define FIR_C5          459

/* Max sequential skip in MODE_RESAMPLE before issuing a binary seek. */
#define RESAMP_SKIP_MAX 32

typedef enum {
    MODE_PASSTHROUGH,
    MODE_DOWNMIX,
    MODE_DECIMATE,
    MODE_RESAMPLE,
} DecodeMode;

struct FlacDecoder {
    FlacReadFn read;
    void *ctx;
    uint32_t file_size;
    uint32_t pos;                   /* dr_flac's position in the file */
    uint32_t window_offset;
    uint32_t window_len;
    drflac *flac;
    uint32_t in_rate, out_rate;
    uint8_t in_channels, out_channels;
    uint32_t block_align;           /* bytes per output PCM frame */
    uint64_t out_total_frames;
    uint64_t next_frame;            /* where the previous output read ended */
    DecodeMode mode;
    uint32_t decim;                 /* in_rate / out_rate in MODE_DECIMATE */
    uint32_t resamp_inv_q15;        /* (1 << 32) / out_rate in MODE_RESAMPLE */
    int16_t *raw_buf;               /* allocated only when mode != MODE_PASSTHROUGH */
#if XMBFLAC_VIRTUAL_SURROUND
    HrirState *hrir;                /* allocated only when in_channels >= 3 */
#endif
    int16_t fir_hist[FIR_HIST_LEN * MAX_IN_CH];
    bool fir_valid;
    uint64_t cache_idx;             /* input frame index of cache_pair[0] */
    int16_t cache_pair[2 * MAX_IN_CH]; /* adjacent input frames (raw for mc, stereo else) */
    bool cache_valid;
    FlacStepFn step_fn;
    void *step_arg;
    FlacDecoderStats stats;
    uint8_t window[WINDOW_SIZE];
    int16_t bounce[BOUNCE_FRAMES * 2];
};

/* ------------------------------------------------------ dr_flac callbacks */

static void *on_malloc(size_t size, void *user)
{
    (void)user;
    return mem_alloc(size);
}

static void *on_realloc(void *p, size_t size, void *user)
{
    (void)user;
    return mem_realloc(p, size);
}

static void on_free(void *p, void *user)
{
    (void)user;
    mem_free(p);
}

static const drflac_allocation_callbacks k_alloc = { NULL, on_malloc, on_realloc, on_free };

static int read_file(FlacDecoder *d, uint32_t offset, void *buf, uint32_t len)
{
    d->stats.io_reads++;
    return d->read(d->ctx, offset, buf, len);
}

static size_t on_read(void *user, void *buf, size_t len)
{
    FlacDecoder *d = user;
    uint8_t *out = buf;
    size_t done = 0;

    while (done < len && d->pos < d->file_size) {
        uint32_t want = (uint32_t)(len - done);

        if (d->pos >= d->window_offset && d->pos < d->window_offset + d->window_len) {
            uint32_t at = d->pos - d->window_offset;
            uint32_t n = d->window_len - at;
            if (n > want)
                n = want;
            memcpy(out + done, d->window + at, n);
            done += n;
            d->pos += n;
            continue;
        }

        if (want >= WINDOW_SIZE) {
            int r = read_file(d, d->pos, out + done, want);
            if (r <= 0)
                break;
            done += (size_t)r;
            d->pos += (uint32_t)r;
            continue;
        }

        int r = read_file(d, d->pos, d->window, WINDOW_SIZE);
        if (r <= 0) {
            d->window_len = 0;
            break;
        }
        d->window_offset = d->pos;
        d->window_len = (uint32_t)r;
    }
    return done;
}

static drflac_bool32 on_seek(void *user, int offset, drflac_seek_origin origin)
{
    FlacDecoder *d = user;
    int64_t base = origin == DRFLAC_SEEK_SET ? 0
                 : origin == DRFLAC_SEEK_CUR ? (int64_t)d->pos
                                             : (int64_t)d->file_size;
    int64_t target = base + offset;
    if (target < 0 || target > d->file_size)
        return DRFLAC_FALSE;
    d->pos = (uint32_t)target;
    return DRFLAC_TRUE;
}

static drflac_bool32 on_tell(void *user, drflac_int64 *cursor)
{
    *cursor = ((FlacDecoder *)user)->pos;
    return DRFLAC_TRUE;
}

/* ---------------------------------------------------------- DSP helpers */

static inline int16_t clamp_s16(int32_t v)
{
    if (v > 32767)
        return 32767;
    if (v < -32768)
        return -32768;
    return (int16_t)v;
}

#if !XMBFLAC_VIRTUAL_SURROUND
/* ITU-R BS.775 Q14 fixed-point downmix of standard FLAC channel layouts
 * (3..8 channels) to interleaved stereo. */
static void downmix_to_stereo(const int16_t *src, int16_t *dst, uint32_t frames,
                              unsigned ch)
{
    switch (ch) {
    case 3: /* FL, FR, FC */
        for (uint32_t i = 0; i < frames; i++, src += 3, dst += 2) {
            int32_t fc = (int32_t)src[2] * 8192;
            dst[0] = clamp_s16(((int32_t)src[0] * 11585 + fc) >> 14);
            dst[1] = clamp_s16(((int32_t)src[1] * 11585 + fc) >> 14);
        }
        break;
    case 4: /* FL, FR, BL, BR */
        for (uint32_t i = 0; i < frames; i++, src += 4, dst += 2) {
            dst[0] = clamp_s16(((int32_t)src[0] * 11585 + (int32_t)src[2] * 8192) >> 14);
            dst[1] = clamp_s16(((int32_t)src[1] * 11585 + (int32_t)src[3] * 8192) >> 14);
        }
        break;
    case 5: /* FL, FR, FC, BL, BR */
        for (uint32_t i = 0; i < frames; i++, src += 5, dst += 2) {
            int32_t fc = (int32_t)src[2] * 8192;
            dst[0] = clamp_s16(((int32_t)src[0] * 11585 + fc + (int32_t)src[3] * 8192) >> 14);
            dst[1] = clamp_s16(((int32_t)src[1] * 11585 + fc + (int32_t)src[4] * 8192) >> 14);
        }
        break;
    case 6: /* FL, FR, FC, LFE, BL, BR */
        for (uint32_t i = 0; i < frames; i++, src += 6, dst += 2) {
            int32_t common = (int32_t)src[2] * 7241 + (int32_t)src[3] * 3620;
            dst[0] = clamp_s16(((int32_t)src[0] * 10240 + common + (int32_t)src[4] * 7241) >> 14);
            dst[1] = clamp_s16(((int32_t)src[1] * 10240 + common + (int32_t)src[5] * 7241) >> 14);
        }
        break;
    case 7: /* FL, FR, FC, LFE, BC, SL, SR */
        for (uint32_t i = 0; i < frames; i++, src += 7, dst += 2) {
            int32_t common = (int32_t)src[2] * 6788 + (int32_t)src[3] * 3394 +
                             (int32_t)src[4] * 4800;
            dst[0] = clamp_s16(((int32_t)src[0] * 9600 + common + (int32_t)src[5] * 6788) >> 14);
            dst[1] = clamp_s16(((int32_t)src[1] * 9600 + common + (int32_t)src[6] * 6788) >> 14);
        }
        break;
    default: /* 8: FL, FR, FC, LFE, BL, BR, SL, SR */
        for (uint32_t i = 0; i < frames; i++, src += 8, dst += 2) {
            int32_t common = (int32_t)src[2] * 6505 + (int32_t)src[3] * 3253;
            dst[0] = clamp_s16(((int32_t)src[0] * 9200 + common +
                                (int32_t)src[4] * 5793 + (int32_t)src[6] * 5793) >> 14);
            dst[1] = clamp_s16(((int32_t)src[1] * 9200 + common +
                                (int32_t)src[5] * 5793 + (int32_t)src[7] * 5793) >> 14);
        }
        break;
    }
}
#endif

/* Seeks the backing FLAC stream with full CRC-8 + CRC-16 validation enabled
 * so binary search cannot lock onto a false frame header. */
static bool seek_input(FlacDecoder *d, uint64_t in_frame)
{
    drflac *flac = d->flac;
    if (flac->currentPCMFrame == in_frame)
        return true;
    flac->bs.skipCRC16 = DRFLAC_FALSE;
    drflac_bool32 ok = drflac_seek_to_pcm_frame(flac, in_frame);
    flac->bs.skipCRC16 = DRFLAC_TRUE;
#if XMBFLAC_VIRTUAL_SURROUND
    hrir_reset(d->hrir);
#endif
    return ok != DRFLAC_FALSE;
}

static uint32_t read_input_raw(FlacDecoder *d, int16_t *dst, uint32_t frames)
{
    drflac *flac = d->flac;
    flac->bs.skipCRC16 = DRFLAC_TRUE;
    return (uint32_t)drflac_read_pcm_frames_s16(flac, frames, dst);
}

/* Reads up to `frames` input frames into `dst` (out_channels interleaved),
 * downmixing 3..8 channels to stereo. Bypasses CRC-16 on sequential reads. */
static uint32_t read_input_stereo(FlacDecoder *d, int16_t *dst, uint32_t frames)
{
    drflac *flac = d->flac;
    flac->bs.skipCRC16 = DRFLAC_TRUE;

    if (d->in_channels <= 2)
        return (uint32_t)drflac_read_pcm_frames_s16(flac, frames, dst);

    uint32_t max_chunk = RAW_BUF_SAMPLES / d->in_channels;
    uint32_t done = 0;
    while (done < frames) {
        uint32_t want = frames - done;
        if (want > max_chunk)
            want = max_chunk;
        uint32_t got = (uint32_t)drflac_read_pcm_frames_s16(flac, want, d->raw_buf);
        if (got == 0)
            break;
#if XMBFLAC_VIRTUAL_SURROUND
        hrir_process(d->hrir, d->raw_buf, dst + done * 2, got, d->in_channels);
#else
        downmix_to_stereo(d->raw_buf, dst + done * 2, got, d->in_channels);
#endif
        done += got;
        if (got < want)
            break;
    }
    return done;
}

/* Reads `count` raw multi-channel frames at the 2x intermediate rate using
 * caller-supplied heap scratch `tmp` (of size `tmp_frames * ch` samples). */
static uint32_t read_2x_raw_frames(FlacDecoder *d, int16_t *dst, uint32_t count,
                                   uint32_t p, int16_t *tmp, uint32_t tmp_frames)
{
    if (p == 1)
        return read_input_raw(d, dst, count);

    unsigned ch = d->in_channels;
    uint32_t max_batch = tmp_frames / p;
    uint32_t done = 0;

    while (done < count) {
        uint32_t batch = max_batch ? count - done : 1;
        if (max_batch && batch > max_batch)
            batch = max_batch;

        if (max_batch > 0) {
            uint32_t got = read_input_raw(d, tmp, batch * p);
            uint32_t full = got / p;
            for (uint32_t i = 0; i < full; i++) {
                for (unsigned c = 0; c < ch; c++) {
                    int32_t sum = 0;
                    for (uint32_t j = 0; j < p; j++)
                        sum += tmp[(i * p + j) * ch + c];
                    dst[(done + i) * ch + c] =
                        (int16_t)((sum + (int32_t)(p >> 1)) / (int32_t)p);
                }
            }
            done += full;
            if (full < batch)
                break;
        } else {
            int32_t sum[MAX_IN_CH] = { 0 };
            uint32_t got_total = 0;
            while (got_total < p) {
                uint32_t want = p - got_total;
                if (want > tmp_frames)
                    want = tmp_frames;
                uint32_t got = read_input_raw(d, tmp, want);
                if (got == 0)
                    break;
                for (uint32_t j = 0; j < got; j++)
                    for (unsigned c = 0; c < ch; c++)
                        sum[c] += tmp[j * ch + c];
                got_total += got;
                if (got < want)
                    break;
            }
            if (got_total < p)
                break;
            for (unsigned c = 0; c < ch; c++)
                dst[done * ch + c] = (int16_t)((sum[c] + (int32_t)(p >> 1)) / (int32_t)p);
            done++;
        }
    }
    return done;
}

/* Reads `count` frames at the 2x intermediate rate by averaging `p` input
 * frames per 2x sample (for p == 1, passes straight through). */
static uint32_t read_2x_frames(FlacDecoder *d, int16_t *dst, uint32_t count, uint32_t p)
{
    if (p == 1)
        return read_input_stereo(d, dst, count);

    unsigned ch = d->out_channels;
    int16_t tmp[DECIM_CHUNK * 2];
    uint32_t max_batch = DECIM_CHUNK / p;
    uint32_t done = 0;

    while (done < count) {
        uint32_t batch = max_batch ? count - done : 1;
        if (max_batch && batch > max_batch)
            batch = max_batch;

        if (max_batch > 0) {
            uint32_t got = read_input_stereo(d, tmp, batch * p);
            uint32_t full = got / p;
            for (uint32_t i = 0; i < full; i++) {
                for (unsigned c = 0; c < ch; c++) {
                    int32_t sum = 0;
                    for (uint32_t j = 0; j < p; j++)
                        sum += tmp[(i * p + j) * ch + c];
                    dst[(done + i) * ch + c] = (int16_t)((sum + (int32_t)(p >> 1)) / (int32_t)p);
                }
            }
            done += full;
            if (full < batch)
                break;
        } else {
            /* Theoretical edge case if p > DECIM_CHUNK (cannot happen for <=655350 Hz). */
            int32_t sum[2] = { 0, 0 };
            uint32_t got_total = 0;
            while (got_total < p) {
                uint32_t want = p - got_total;
                if (want > DECIM_CHUNK)
                    want = DECIM_CHUNK;
                uint32_t got = read_input_stereo(d, tmp, want);
                if (got == 0)
                    break;
                for (uint32_t j = 0; j < got; j++)
                    for (unsigned c = 0; c < ch; c++)
                        sum[c] += tmp[j * ch + c];
                got_total += got;
                if (got < want)
                    break;
            }
            if (got_total < p)
                break;
            for (unsigned c = 0; c < ch; c++)
                dst[done * ch + c] = (int16_t)((sum[c] + (int32_t)(p >> 1)) / (int32_t)p);
            done++;
        }
    }
    return done;
}

/* Primes the 10-frame half-band FIR history for output frame `out_frame`,
 * covering 2x frames [2*out_frame - 5 .. 2*out_frame + 4]. */
static bool prime_fir_hist(FlacDecoder *d, uint64_t out_frame, uint32_t p, uint64_t total_2x)
{
    int use_mc = (d->in_channels >= 3);
    unsigned ch = use_mc ? d->in_channels : d->out_channels;
    memset(d->fir_hist, 0, sizeof(d->fir_hist));
#if XMBFLAC_VIRTUAL_SURROUND
    if (use_mc)
        hrir_reset(d->hrir);
#endif

    int64_t first = (int64_t)(out_frame * 2) - FIR_HALF;
    int64_t last = first + FIR_HIST_LEN;        /* exclusive */
    int64_t lo = first < 0 ? 0 : first;
    int64_t hi = last > (int64_t)total_2x ? (int64_t)total_2x : last;
    if (lo < hi) {
        if (!seek_input(d, (uint64_t)lo * p))
            return false;
        uint32_t dst_idx = (uint32_t)(lo - first);
        uint32_t want = (uint32_t)(hi - lo);
        if (use_mc)
            read_2x_raw_frames(d, d->fir_hist + dst_idx * ch, want, p,
                               d->raw_buf, RAW_BUF_SAMPLES / ch);
        else
            read_2x_frames(d, d->fir_hist + dst_idx * ch, want, p);
    }
    d->fir_valid = true;
    return true;
}

/* Decimates 3..8-channel audio to the output rate (e.g. 96/192 -> 48 kHz)
 * with the 11-tap half-band FIR first, then runs HRIR once at 48 kHz.
 * Uses d->raw_buf on the heap so stack usage stays minimal. */
static uint32_t decode_decimate_even_mc(FlacDecoder *d, uint64_t frame, int16_t *out,
                                        uint32_t frames)
{
    uint32_t p = d->decim / 2;
    uint64_t total_2x = d->flac->totalPCMFrameCount / p;
    unsigned ch = d->in_channels;

    if (!d->fir_valid || frame != d->next_frame) {
        if (!prime_fir_hist(d, frame, p, total_2x)) {
            d->fir_valid = false;
            return 0;
        }
    }

    size_t work_samples = (FIR_HIST_LEN + 2 * DECIM_MC_CHUNK) * ch;
    size_t out_mc_samples = DECIM_MC_CHUNK * ch;
    int16_t *work = d->raw_buf;
    int16_t *out_mc = work + work_samples;
    int16_t *tmp = out_mc + out_mc_samples;
    uint32_t tmp_frames = (uint32_t)((RAW_BUF_SAMPLES - work_samples - out_mc_samples) / ch);

    uint32_t done = 0;
    while (done < frames) {
        if (done > 0 && d->step_fn)
            d->step_fn(d->step_arg);

        uint32_t chunk = frames - done;
        if (chunk > DECIM_MC_CHUNK)
            chunk = DECIM_MC_CHUNK;

        uint64_t cur_out = frame + done;
        uint64_t idx_2x = cur_out * 2 + FIR_HALF;
        uint32_t need_2x = chunk * 2;
        uint32_t avail_2x = idx_2x < total_2x
            ? (uint32_t)((total_2x - idx_2x) < need_2x ? (total_2x - idx_2x) : need_2x)
            : 0;

        memcpy(work, d->fir_hist, FIR_HIST_LEN * ch * sizeof(int16_t));
        uint32_t got_2x = 0;
        if (avail_2x > 0)
            got_2x = read_2x_raw_frames(d, work + FIR_HIST_LEN * ch, avail_2x, p,
                                        tmp, tmp_frames);
        if (got_2x < need_2x) {
            memset(work + (FIR_HIST_LEN + got_2x) * ch, 0,
                   (need_2x - got_2x) * ch * sizeof(int16_t));
        }

        for (uint32_t k = 0; k < chunk; k++) {
            const int16_t *w = work + (k * 2) * ch;
            for (unsigned c = 0; c < ch; c++) {
                int32_t acc = FIR_C0 * (int32_t)w[5 * ch + c]
                            + FIR_C1 * ((int32_t)w[4 * ch + c] + (int32_t)w[6 * ch + c])
                            + FIR_C3 * ((int32_t)w[2 * ch + c] + (int32_t)w[8 * ch + c])
                            + FIR_C5 * ((int32_t)w[0 * ch + c] + (int32_t)w[10 * ch + c]);
                out_mc[k * ch + c] = clamp_s16((acc + 16384) >> 15);
            }
        }

#if XMBFLAC_VIRTUAL_SURROUND
        hrir_process(d->hrir, out_mc, out + done * 2, chunk, ch);
#else
        downmix_to_stereo(out_mc, out + done * 2, chunk, ch);
#endif
        memcpy(d->fir_hist, work + need_2x * ch, FIR_HIST_LEN * ch * sizeof(int16_t));
        done += chunk;
    }
    return done;
}

/* Decodes even-integer-decimated output using an 11-tap half-band FIR. */
static uint32_t decode_decimate_even(FlacDecoder *d, uint64_t frame, int16_t *out,
                                     uint32_t frames)
{
    if (d->in_channels >= 3)
        return decode_decimate_even_mc(d, frame, out, frames);

    uint32_t p = d->decim / 2;
    uint64_t total_2x = d->flac->totalPCMFrameCount / p;
    unsigned ch = d->out_channels;

    if (!d->fir_valid || frame != d->next_frame) {
        if (!prime_fir_hist(d, frame, p, total_2x)) {
            d->fir_valid = false;
            return 0;
        }
    }

    int16_t work[(FIR_HIST_LEN + 2 * DECIM_CHUNK) * 2];
    uint32_t done = 0;

    while (done < frames) {
        if (done > 0 && d->step_fn)
            d->step_fn(d->step_arg);

        uint32_t chunk = frames - done;
        if (chunk > DECIM_CHUNK)
            chunk = DECIM_CHUNK;

        uint64_t cur_out = frame + done;
        uint64_t idx_2x = cur_out * 2 + FIR_HALF;
        uint32_t need_2x = chunk * 2;
        uint32_t avail_2x = idx_2x < total_2x
            ? (uint32_t)((total_2x - idx_2x) < need_2x ? (total_2x - idx_2x) : need_2x)
            : 0;

        memcpy(work, d->fir_hist, FIR_HIST_LEN * ch * sizeof(int16_t));
        uint32_t got_2x = 0;
        if (avail_2x > 0)
            got_2x = read_2x_frames(d, work + FIR_HIST_LEN * ch, avail_2x, p);
        if (got_2x < need_2x) {
            memset(work + (FIR_HIST_LEN + got_2x) * ch, 0,
                   (need_2x - got_2x) * ch * sizeof(int16_t));
        }

        int16_t *dst = out + done * ch;
        for (uint32_t k = 0; k < chunk; k++) {
            const int16_t *w = work + (k * 2) * ch;
            for (unsigned c = 0; c < ch; c++) {
                int32_t acc = FIR_C0 * (int32_t)w[5 * ch + c]
                            + FIR_C1 * ((int32_t)w[4 * ch + c] + (int32_t)w[6 * ch + c])
                            + FIR_C3 * ((int32_t)w[2 * ch + c] + (int32_t)w[8 * ch + c])
                            + FIR_C5 * ((int32_t)w[0 * ch + c] + (int32_t)w[10 * ch + c]);
                dst[k * ch + c] = clamp_s16((acc + 16384) >> 15);
            }
        }

        memcpy(d->fir_hist, work + need_2x * ch, FIR_HIST_LEN * ch * sizeof(int16_t));
        done += chunk;
    }
    return done;
}

/* Decodes odd-integer-decimated output by box averaging `decim` frames. */
static uint32_t decode_decimate_odd(FlacDecoder *d, uint64_t frame, int16_t *out,
                                    uint32_t frames)
{
    uint32_t decim = d->decim;
    uint64_t in_start = frame * decim;
    if (!seek_input(d, in_start))
        return 0;

    if (d->in_channels >= 3) {
        unsigned ch = d->in_channels;
#if XMBFLAC_VIRTUAL_SURROUND
        if (frame != d->next_frame)
            hrir_reset(d->hrir);
#endif
        int16_t *out_mc = d->raw_buf;
        int16_t *tmp = out_mc + DECIM_MC_CHUNK * ch;
        uint32_t tmp_frames = (uint32_t)((RAW_BUF_SAMPLES - DECIM_MC_CHUNK * ch) / ch);
        uint32_t max_batch = tmp_frames / decim;
        if (max_batch > DECIM_MC_CHUNK)
            max_batch = DECIM_MC_CHUNK;
        uint32_t done = 0;

        while (done < frames && max_batch > 0) {
            if (done > 0 && d->step_fn)
                d->step_fn(d->step_arg);
            uint32_t batch = frames - done;
            if (batch > max_batch)
                batch = max_batch;
            uint32_t got = read_input_raw(d, tmp, batch * decim);
            uint32_t full = got / decim;
            for (uint32_t i = 0; i < full; i++) {
                for (unsigned c = 0; c < ch; c++) {
                    int32_t sum = 0;
                    for (uint32_t j = 0; j < decim; j++)
                        sum += tmp[(i * decim + j) * ch + c];
                    out_mc[i * ch + c] =
                        (int16_t)((sum + (int32_t)(decim >> 1)) / (int32_t)decim);
                }
            }
            if (full == 0)
                break;
#if XMBFLAC_VIRTUAL_SURROUND
            hrir_process(d->hrir, out_mc, out + done * 2, full, ch);
#else
            downmix_to_stereo(out_mc, out + done * 2, full, ch);
#endif
            done += full;
            if (full < batch)
                break;
        }
        return done;
    }

    unsigned ch = d->out_channels;
    int16_t tmp[DECIM_CHUNK * 2];
    uint32_t max_batch = DECIM_CHUNK / decim;
    uint32_t done = 0;

    while (done < frames) {
        if (done > 0 && d->step_fn)
            d->step_fn(d->step_arg);

        uint32_t batch = max_batch ? frames - done : 1;
        if (max_batch && batch > max_batch)
            batch = max_batch;

        if (max_batch > 0) {
            uint32_t got = read_input_stereo(d, tmp, batch * decim);
            uint32_t full = got / decim;
            for (uint32_t i = 0; i < full; i++) {
                for (unsigned c = 0; c < ch; c++) {
                    int32_t sum = 0;
                    for (uint32_t j = 0; j < decim; j++)
                        sum += tmp[(i * decim + j) * ch + c];
                    out[(done + i) * ch + c] =
                        (int16_t)((sum + (int32_t)(decim >> 1)) / (int32_t)decim);
                }
            }
            done += full;
            if (full < batch)
                break;
        } else {
            break;
        }
    }
    return done;
}

/* Ensures `d->cache_pair` holds input frames `in[idx]` and `in[idx + 1]`
 * (raw `in_channels` for multi-channel, stereo/mono otherwise). */
static bool load_resamp_pair(FlacDecoder *d, uint64_t idx, unsigned ch,
                             int16_t *skip_scratch)
{
    uint64_t total_in = d->flac->totalPCMFrameCount;
    int use_mc = (d->in_channels >= 3);

    if (idx >= total_in)
        return false;
    if (d->cache_valid && idx == d->cache_idx)
        return true;

    if (d->cache_valid && idx > d->cache_idx && idx - d->cache_idx <= RESAMP_SKIP_MAX) {
        uint64_t delta = idx - d->cache_idx;
        if (delta == 1) {
            memcpy(d->cache_pair, d->cache_pair + ch, ch * sizeof(int16_t));
            if (idx + 1 < total_in && d->flac->currentPCMFrame == idx + 1) {
                uint32_t got = use_mc
                    ? read_input_raw(d, d->cache_pair + ch, 1)
                    : read_input_stereo(d, d->cache_pair + ch, 1);
                if (got == 0)
                    memcpy(d->cache_pair + ch, d->cache_pair, ch * sizeof(int16_t));
            } else {
                memcpy(d->cache_pair + ch, d->cache_pair, ch * sizeof(int16_t));
            }
            d->cache_idx = idx;
            return true;
        }
        uint64_t start = d->cache_idx + 2;
        if (d->flac->currentPCMFrame == start && start < total_in) {
            uint32_t need = (uint32_t)delta;
            uint32_t avail = (uint32_t)((total_in - start) < need ? (total_in - start) : need);
            uint32_t got = use_mc
                ? read_input_raw(d, skip_scratch, avail)
                : read_input_stereo(d, skip_scratch, avail);
            if (got == avail && avail == need) {
                memcpy(d->cache_pair, skip_scratch + (need - 2) * ch, 2 * ch * sizeof(int16_t));
                d->cache_idx = idx;
                return true;
            }
            if (got == avail && avail + 1 == need) {
                memcpy(d->cache_pair, skip_scratch + (avail - 1) * ch, ch * sizeof(int16_t));
                memcpy(d->cache_pair + ch, d->cache_pair, ch * sizeof(int16_t));
                d->cache_idx = idx;
                return true;
            }
        }
    }

    if (!seek_input(d, idx)) {
        d->cache_valid = false;
        return false;
    }
    uint32_t want = (idx + 1 < total_in) ? 2u : 1u;
    uint32_t got = use_mc
        ? read_input_raw(d, d->cache_pair, want)
        : read_input_stereo(d, d->cache_pair, want);
    if (got == 0) {
        d->cache_valid = false;
        return false;
    }
    if (got == 1)
        memcpy(d->cache_pair + ch, d->cache_pair, ch * sizeof(int16_t));
    d->cache_idx = idx;
    d->cache_valid = true;
    return true;
}

/* General rational linear-interpolation resampler with exact stepping and
 * division-free Q15 fraction calculation. For 3..8ch, interpolates raw
 * channels first and runs HRIR once at the output rate. */
static uint32_t decode_resample(FlacDecoder *d, uint64_t frame, int16_t *out,
                                uint32_t frames)
{
    uint64_t num = frame * (uint64_t)d->in_rate;
    uint64_t idx = num / d->out_rate;
    uint32_t rem = (uint32_t)(num % d->out_rate);

    if (d->in_channels >= 3) {
        unsigned ch = d->in_channels;
#if XMBFLAC_VIRTUAL_SURROUND
        if (frame != d->next_frame)
            hrir_reset(d->hrir);
#endif
        int16_t *out_mc = d->raw_buf;
        int16_t *skip_buf = out_mc + DECIM_MC_CHUNK * ch;
        uint32_t done = 0;

        while (done < frames) {
            if (done > 0 && d->step_fn)
                d->step_fn(d->step_arg);
            uint32_t batch = frames - done;
            if (batch > DECIM_MC_CHUNK)
                batch = DECIM_MC_CHUNK;
            uint32_t got = 0;
            for (uint32_t k = 0; k < batch; k++) {
                if (!load_resamp_pair(d, idx, ch, skip_buf))
                    break;
                uint32_t frac = (uint32_t)(((uint64_t)rem * d->resamp_inv_q15) >> 17);
                if (frac > 32767u)
                    frac = 32767u;
                for (unsigned c = 0; c < ch; c++) {
                    int32_t s0 = d->cache_pair[c];
                    int32_t s1 = d->cache_pair[ch + c];
                    out_mc[k * ch + c] = (int16_t)(s0 + (((s1 - s0) * (int32_t)frac) >> 15));
                }
                got++;
                rem += d->in_rate;
                while (rem >= d->out_rate) {
                    rem -= d->out_rate;
                    idx++;
                }
            }
            if (got == 0)
                break;
#if XMBFLAC_VIRTUAL_SURROUND
            hrir_process(d->hrir, out_mc, out + done * 2, got, ch);
#else
            downmix_to_stereo(out_mc, out + done * 2, got, ch);
#endif
            done += got;
            if (got < batch)
                break;
        }
        return done;
    }

    int16_t skip_buf[(RESAMP_SKIP_MAX + 2) * 2];
    unsigned ch = d->out_channels;
    uint32_t done = 0;

    for (uint32_t k = 0; k < frames; k++) {
        if (k > 0 && (k & 255u) == 0 && d->step_fn)
            d->step_fn(d->step_arg);

        if (!load_resamp_pair(d, idx, ch, skip_buf))
            break;

        uint32_t frac = (uint32_t)(((uint64_t)rem * d->resamp_inv_q15) >> 17);
        if (frac > 32767u)
            frac = 32767u;
        for (unsigned c = 0; c < ch; c++) {
            int32_t s0 = d->cache_pair[c];
            int32_t s1 = d->cache_pair[ch + c];
            out[k * ch + c] = (int16_t)(s0 + (((s1 - s0) * (int32_t)frac) >> 15));
        }
        done++;

        rem += d->in_rate;
        while (rem >= d->out_rate) {
            rem -= d->out_rate;
            idx++;
        }
    }
    return done;
}

/* ------------------------------------------------------------------- API */

FlacDecoder *flac_decoder_open(FlacReadFn read, void *ctx, uint32_t file_size)
{
    FlacDecoder *d = mem_alloc(sizeof(*d));
    if (!d)
        return NULL;
    memset(d, 0, offsetof(FlacDecoder, window));
    d->read = read;
    d->ctx = ctx;
    d->file_size = file_size;

    d->flac = drflac_open(on_read, on_seek, on_tell, d, &k_alloc);
    if (!d->flac) {
        mem_free(d);
        return NULL;
    }

    uint32_t out_rate = wav_output_rate(d->flac->sampleRate);
    uint16_t out_ch = wav_output_channels((uint8_t)d->flac->channels);
    uint64_t out_frames = wav_output_frames(d->flac->totalPCMFrameCount,
                                            d->flac->sampleRate, out_rate);
    if (out_rate == 0 || out_ch == 0 || out_frames == 0) {
        drflac_close(d->flac);
        mem_free(d);
        return NULL;
    }

    d->in_rate = d->flac->sampleRate;
    d->out_rate = out_rate;
    d->in_channels = (uint8_t)d->flac->channels;
    d->out_channels = (uint8_t)out_ch;
    d->block_align = out_ch * sizeof(int16_t);
    d->out_total_frames = out_frames;

    if (d->in_rate == d->out_rate && d->in_channels <= 2) {
        d->mode = MODE_PASSTHROUGH;
    } else if (d->in_rate == d->out_rate) {
        d->mode = MODE_DOWNMIX;
    } else if (d->in_rate > d->out_rate && (d->in_rate % d->out_rate) == 0) {
        d->mode = MODE_DECIMATE;
        d->decim = d->in_rate / d->out_rate;
    } else {
        d->mode = MODE_RESAMPLE;
        d->resamp_inv_q15 = (uint32_t)(((uint64_t)1 << 32) / d->out_rate);
    }

    if (d->mode != MODE_PASSTHROUGH) {
        d->raw_buf = mem_alloc(RAW_BUF_SAMPLES * sizeof(int16_t));
        if (!d->raw_buf) {
            drflac_close(d->flac);
            mem_free(d);
            return NULL;
        }
    }
#if XMBFLAC_VIRTUAL_SURROUND
    if (d->in_channels >= 3) {
        d->hrir = hrir_create(d->out_rate);
        if (!d->hrir) {
            mem_free(d->raw_buf);
            drflac_close(d->flac);
            mem_free(d);
            return NULL;
        }
    }
#endif

    /*
     * Ignore the file's seek table and always use dr_flac's binary search
     * (available because CRC checks are enabled during seeks). Tables
     * usually have a point every 10 s, and dr_flac decodes forward from
     * the point before the target. Binary search has a much lower worst
     * case and makes broken tables harmless.
     */
    d->flac->seekpointCount = 0;
    return d;
}

void flac_decoder_close(FlacDecoder *d)
{
    if (!d)
        return;
    drflac_close(d->flac);
#if XMBFLAC_VIRTUAL_SURROUND
    hrir_destroy(d->hrir);
#endif
    mem_free(d->raw_buf);
    mem_free(d);
}

void flac_decoder_set_step_hook(FlacDecoder *d, FlacStepFn fn, void *arg)
{
    d->step_fn = fn;
    d->step_arg = arg;
}

/* Decodes up to `frames` output frames starting at `frame`. Returns how many. */
static uint32_t decode(FlacDecoder *d, uint64_t frame, int16_t *out, uint32_t frames)
{
    if (d->step_fn)
        d->step_fn(d->step_arg);
    if (frame >= d->out_total_frames)
        return 0;
    uint64_t left = d->out_total_frames - frame;
    if (frames > left)
        frames = (uint32_t)left;
    if (frame != d->next_frame)
        d->stats.seeks++;

    uint32_t got;
    switch (d->mode) {
    case MODE_PASSTHROUGH:
    case MODE_DOWNMIX:
        if (!seek_input(d, frame)) {
            d->next_frame = ~(uint64_t)0;
            return 0;
        }
        got = read_input_stereo(d, out, frames);
        break;
    case MODE_DECIMATE:
        got = (d->decim % 2 == 0)
            ? decode_decimate_even(d, frame, out, frames)
            : decode_decimate_odd(d, frame, out, frames);
        break;
    default: /* MODE_RESAMPLE */
        got = decode_resample(d, frame, out, frames);
        break;
    }

    d->next_frame = frame + got;
    return got;
}

void flac_decoder_read_pcm(FlacDecoder *d, uint32_t offset, void *dst, uint32_t len)
{
    uint8_t *out = dst;
    uint32_t ba = d->block_align;
    uint64_t frame = offset / ba;
    uint32_t skip = offset % ba;

    while (len > 0) {
        uint32_t frames, got, n;

        if (skip == 0 && len >= ba && ((uintptr_t)out & 1) == 0) {
            /* Whole frames straight into the caller's buffer. */
            frames = len / ba;
            if (frames > FLAC_DECODER_STEP_FRAMES)
                frames = FLAC_DECODER_STEP_FRAMES;
            got = decode(d, frame, (int16_t *)out, frames);
            n = frames * ba;
            memset(out + got * ba, 0, n - got * ba);
        } else {
            /* A partial frame or a misaligned buffer: through the bounce
             * buffer (a single frame if it is the first, partial one). */
            frames = skip ? 1 : (len + ba - 1) / ba;
            if (frames > BOUNCE_FRAMES)
                frames = BOUNCE_FRAMES;
            got = decode(d, frame, d->bounce, frames);
            memset((uint8_t *)d->bounce + got * ba, 0, (frames - got) * ba);
            n = frames * ba - skip;
            if (n > len)
                n = len;
            memcpy(out, (uint8_t *)d->bounce + skip, n);
            skip = 0;
        }

        out += n;
        len -= n;
        frame += frames;
        if (got == 0) {             /* end of stream or decode error */
            memset(out, 0, len);
            break;
        }
    }
}

void flac_decoder_stats(const FlacDecoder *d, FlacDecoderStats *stats)
{
    *stats = d->stats;
}
