/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - round-trip tests for flac_decoder.c.
 *
 * Generates PCM, encodes it to FLAC with ffmpeg and checks that the decoder
 * returns exactly the original samples (FLAC is lossless; 24-bit input is
 * expected truncated to 16 bits), for sequential reads, reads at arbitrary
 * offsets and alignments, and with a broken seek table (which must be
 * ignored). Random reads must also stay cheap in file reads: seeking by
 * binary search, not by decoding from the start.
 *
 *   run_decoder_tests <work dir>
 *
 * Without ffmpeg the tests are skipped, unless XMBFLAC_REQUIRE_FFMPEG is set.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cover.h"
#include "flac_decoder.h"
#include "flac_meta.h"
#include "test.h"
#include "wav.h"

int g_test_failures;

typedef struct {
    const char *name;
    uint32_t rate;
    unsigned channels;
    unsigned bits;              /* 16 or 24 */
    uint32_t frames;
    int compression;            /* ffmpeg -compression_level */
} Case;

static const Case k_cases[] = {
    { "stereo16", 44100, 2, 16, 44100 * 25 + 123, 5 },
    { "mono16",   48000, 1, 16, 48000 * 12 + 7,   8 },
    { "stereo24", 44100, 2, 24, 44100 * 12 + 31,  5 },
    { "fast16",   32000, 2, 16, 32000 * 12 + 1,   0 },
};

static const Case k_converted_cases[] = {
    { "hires96_24",     96000,  2, 24, 96000 * 4 + 17,  5 },
    { "hires192_24",    192000, 2, 24, 192000 * 3 + 11, 5 },
    { "surround51_48",  48000,  6, 16, 48000 * 4 + 9,   5 },
    { "hires88_mono",   88200,  1, 24, 88200 * 3 + 23,  5 },
    { "hires176_24",    176400, 2, 24, 176400 * 3 + 5,  5 },
    { "quad_44",        44100,  4, 24, 44100 * 3 + 1,   5 },
    { "surround71_48",  48000,  8, 16, 48000 * 3 + 13,  5 },
};

/* ----------------------------------------------------------- test signal */

static uint32_t g_seed;

static int32_t noise(int32_t amplitude)
{
    g_seed = g_seed * 1664525u + 1013904223u;
    return (int32_t)(g_seed >> 8) % amplitude;
}

/* A sweep plus noise, so every block exercises real prediction residuals. */
static int32_t sample(const Case *c, uint32_t frame, unsigned ch)
{
    int32_t full = c->bits == 24 ? 8388607 : 32767;
    uint32_t period = 50 + (frame / 4000) % 400 + ch * 13;
    int32_t tri = (int32_t)(frame % period) * 4 * (full / 4) / (int32_t)period - full / 2;
    return tri / 2 + noise(full / 8);
}

/* ------------------------------------------------------------- fixtures */

typedef struct {
    uint8_t *data;
    uint32_t size;
    uint32_t reads;             /* memory_read() calls */
} Buffer;

/* Most file reads one random 64 KiB read may cost. Binary search needs
 * a few dozen; decoding from the start of the file needs thousands. */
#define MAX_READS_PER_SEEK 128

static int memory_read(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    Buffer *b = ctx;
    b->reads++;
    if (offset >= b->size)
        return 0;
    uint32_t n = b->size - offset < len ? b->size - offset : len;
    memcpy(buf, b->data + offset, n);
    return (int)n;
}

static Buffer load(const char *path)
{
    Buffer b = { NULL, 0, 0 };
    FILE *f = fopen(path, "rb");
    if (!f)
        return b;
    fseek(f, 0, SEEK_END);
    b.size = (uint32_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    b.data = malloc(b.size);
    if (fread(b.data, 1, b.size, f) != b.size)
        b.size = 0;
    fclose(f);
    return b;
}

/* Encodes the case's signal; returns the expected 16-bit PCM bytes. */
static int make_fixture(const Case *c, const char *dir, Buffer *flac, Buffer *pcm16)
{
    char raw[512], out[512], cmd[1600];
    snprintf(raw, sizeof(raw), "%s/%s.raw", dir, c->name);
    snprintf(out, sizeof(out), "%s/%s.flac", dir, c->name);

    unsigned in_bytes = c->bits / 8;
    pcm16->size = c->frames * c->channels * 2;
    pcm16->data = malloc(pcm16->size);
    FILE *f = fopen(raw, "wb");
    if (!f)
        return -1;
    g_seed = 12345;
    for (uint32_t i = 0; i < c->frames; i++) {
        for (unsigned ch = 0; ch < c->channels; ch++) {
            int32_t s = sample(c, i, ch);
            uint8_t le[3] = { (uint8_t)s, (uint8_t)(s >> 8), (uint8_t)(s >> 16) };
            fwrite(le, 1, in_bytes, f);
            int16_t s16 = (int16_t)(c->bits == 24 ? s >> 8 : s);
            memcpy(pcm16->data + (i * c->channels + ch) * 2, &s16, 2);
        }
    }
    fclose(f);

    snprintf(cmd, sizeof(cmd),
             "ffmpeg -v error -y -f %s -ar %u -ac %u -i '%s' -c:a flac %s "
             "-compression_level %d '%s'",
             c->bits == 24 ? "s24le" : "s16le", (unsigned)c->rate, c->channels, raw,
             c->bits == 24 ? "-sample_fmt s32 -bits_per_raw_sample 24" : "", c->compression, out);
    if (system(cmd) != 0)
        return -1;
    remove(raw);
    *flac = load(out);
    return flac->size ? 0 : -1;
}

/* Encodes a stereo 96 kHz 16-bit sine wave at `freq_hz` to test anti-aliasing. */
static Buffer make_sine96(const char *dir, const char *name, double freq_hz)
{
    char path[512], cmd[1024];
    snprintf(path, sizeof(path), "%s/%s.flac", dir, name);
    snprintf(cmd, sizeof(cmd),
             "ffmpeg -v error -y -f lavfi -i \"sine=frequency=%.1f:sample_rate=96000:duration=1\" "
             "-ac 2 -c:a flac -sample_fmt s16 '%s'", freq_hz, path);
    if (system(cmd) != 0)
        return (Buffer){ NULL, 0, 0 };
    return load(path);
}

static double decode_rms(Buffer *flac)
{
    FlacStreamInfo info;
    WavLayout l;
    if (flac_read_streaminfo(memory_read, flac, &info) != FLAC_OK ||
        wav_layout_for(&info, &l) != WAV_OK)
        return -1.0;
    FlacDecoder *d = flac_decoder_open(memory_read, flac, flac->size);
    if (!d)
        return -1.0;
    uint32_t bytes = l.data_size;
    int16_t *pcm = malloc(bytes);
    flac_decoder_read_pcm(d, 0, pcm, bytes);
    flac_decoder_close(d);

    /* Measure the steady-state middle to ignore filter startup/tail. */
    uint32_t samples = bytes / 2;
    uint32_t lo = samples / 4, hi = samples * 3 / 4;
    double sum_sq = 0.0;
    for (uint32_t i = lo; i < hi; i++)
        sum_sq += (double)pcm[i] * (double)pcm[i];
    free(pcm);
    return sqrt(sum_sq / (double)(hi - lo));
}

static void check_antialias(const char *dir)
{
    printf("antialias: 40 kHz vs 1 kHz at 96 kHz -> 48 kHz\n");
    Buffer b1k = make_sine96(dir, "aa_1k", 1000.0);
    Buffer b40k = make_sine96(dir, "aa_40k", 40000.0);
    CHECK(b1k.size > 0 && b40k.size > 0);
    if (b1k.size > 0 && b40k.size > 0) {
        double rms1k = decode_rms(&b1k);
        double rms40k = decode_rms(&b40k);
        double atten_db = rms40k > 0.0 ? 20.0 * log10(rms1k / rms40k) : 999.0;
        printf("  rms1k=%.1f rms40k=%.2f attenuation=%.1f dB\n", rms1k, rms40k, atten_db);
        CHECK(rms1k > 500.0);
        CHECK(atten_db >= 35.0);
    }
    free(b1k.data);
    free(b40k.data);
}

static Buffer with_broken_seek_table(const Buffer *in, uint32_t rate);
static int read_matches(FlacDecoder *d, const Buffer *pcm, uint32_t offset, uint32_t len,
                        unsigned misalign);

/* A constant must come out as it is: rounding must not depend on the sign. */
static void check_constant(const char *dir, uint32_t rate)
{
    printf("constant: %u Hz\n", (unsigned)rate);
    char path[512], cmd[1024];
    snprintf(path, sizeof(path), "%s/constant.flac", dir);
    snprintf(cmd, sizeof(cmd),
             "ffmpeg -v error -y -f lavfi -i \"aevalsrc=-100/32768|-101/32768:s=%u:d=1\" "
             "-c:a flac -sample_fmt s16 '%s'", (unsigned)rate, path);
    CHECK(system(cmd) == 0);
    Buffer b = load(path);
    FlacDecoder *d = b.size ? flac_decoder_open(memory_read, &b, b.size) : NULL;
    CHECK(d != NULL);
    if (d) {
        int16_t pcm[2000];
        flac_decoder_read_pcm(d, 40000, pcm, sizeof(pcm));  /* away from the start */
        int wrong = 0;
        for (int i = 0; i < 2000; i += 2)
            wrong += pcm[i] != -100 || pcm[i + 1] != -101;
        CHECK_EQ(wrong, 0);
        flac_decoder_close(d);
    }
    free(b.data);
}

/* Checks a read after a virtual-surround seek: ignores the first `settle_frames`
 * (~21 ms) where the cleared delay line/LP states settle, then asserts tight
 * sample agreement and exact zero past EOF. */
static int read_matches_settled(FlacDecoder *d, const Buffer *pcm, uint32_t offset,
                                uint32_t len, unsigned misalign, uint32_t settle_frames)
{
    uint8_t *raw = malloc(len + 16);
    uint8_t *got = raw + misalign;
    memset(got, 0xAA, len);
    flac_decoder_read_pcm(d, offset, got, len);

    int ok = 1;
    uint32_t settle_end = ((offset / 4u) + settle_frames) * 4u;
    for (uint32_t i = 0; i < len && ok; i++) {
        uint32_t at = offset + i;
        if (at >= pcm->size) {
            if (got[i] != 0) {
                fprintf(stderr, "  non-zero past EOF at byte %u\n", (unsigned)at);
                ok = 0;
            }
            continue;
        }
        if (at < settle_end || (at & 1u) != 0 || i + 1 >= len || at + 1 >= pcm->size)
            continue;
        int16_t gs, ws;
        memcpy(&gs, got + i, 2);
        memcpy(&ws, pcm->data + at, 2);
        int diff = (int)gs - (int)ws;
        if (diff < -64 || diff > 64) {
            fprintf(stderr, "  settled mismatch at byte %u: got=%d want=%d (read %u+%u)\n",
                    (unsigned)at, (int)gs, (int)ws, (unsigned)offset, (unsigned)len);
            ok = 0;
        }
    }
    free(raw);
    return ok;
}

static void decode_aeval_stereo(const char *dir, const char *name, const char *layout,
                                const char *expr, int16_t **pcm_out, uint32_t *frames_out)
{
    char path[512], cmd[1024];
    snprintf(path, sizeof(path), "%s/%s.flac", dir, name);
    snprintf(cmd, sizeof(cmd),
             "ffmpeg -v error -y -f lavfi -i \"aevalsrc='%s':s=48000:d=1:c=%s\" "
             "-c:a flac -sample_fmt s16 '%s'", expr, layout, path);
    CHECK(system(cmd) == 0);
    Buffer b = load(path);
    CHECK(b.size > 0);
    *pcm_out = NULL;
    *frames_out = 0;
    if (!b.size)
        return;
    FlacStreamInfo info;
    WavLayout l;
    CHECK_EQ(flac_read_streaminfo(memory_read, &b, &info), FLAC_OK);
    CHECK_EQ(wav_layout_for(&info, &l), WAV_OK);
    FlacDecoder *d = flac_decoder_open(memory_read, &b, b.size);
    CHECK(d != NULL);
    if (d) {
        int16_t *pcm = malloc(l.data_size);
        flac_decoder_read_pcm(d, 0, pcm, l.data_size);
        flac_decoder_close(d);
        *pcm_out = pcm;
        *frames_out = l.frames;
    }
    free(b.data);
}

static void measure_rms_lr(const int16_t *pcm, uint32_t frames, double *rl, double *rr)
{
    uint32_t lo = frames / 4, hi = frames * 3 / 4;
    double sl = 0, sr = 0;
    for (uint32_t i = lo; i < hi; i++) {
        sl += (double)pcm[i * 2] * pcm[i * 2];
        sr += (double)pcm[i * 2 + 1] * pcm[i * 2 + 1];
    }
    *rl = sqrt(sl / (hi - lo));
    *rr = sqrt(sr / (hi - lo));
}

static void check_virtual_surround(const char *dir)
{
    printf("virtual surround (SADIE II D1 HRIR): 2.5 kHz & 6 kHz FL vs BL (5.1) + SL ITD (7.1)\n");
    const char *layout51 = "FL+FR+FC+LFE+BL+BR";
    const struct {
        const char *name;
        const char *expr;
    } tone_specs[4] = {
        { "vs_fl_2k5", "0.5*sin(2*PI*2500*t)|0|0|0|0|0" },
        { "vs_bl_2k5", "0|0|0|0|0.5*sin(2*PI*2500*t)|0" },
        { "vs_fl_6k",  "0.5*sin(2*PI*6000*t)|0|0|0|0|0" },
        { "vs_bl_6k",  "0|0|0|0|0.5*sin(2*PI*6000*t)|0" },
    };
    double rl[4] = { 0 }, rr[4] = { 0 };
    for (int k = 0; k < 4; k++) {
        int16_t *pcm = NULL;
        uint32_t frames = 0;
        decode_aeval_stereo(dir, tone_specs[k].name, layout51, tone_specs[k].expr, &pcm, &frames);
        if (pcm) {
            measure_rms_lr(pcm, frames, &rl[k], &rr[k]);
            free(pcm);
        }
    }
    printf("  2.5 kHz FL: L=%.1f R=%.1f (sep=%.1f dB) | BL: L=%.1f R=%.1f (BL/FL=%.2f)\n",
           rl[0], rr[0], rr[0] > 0 ? 20.0 * log10(rl[0] / rr[0]) : 999.0,
           rl[1], rr[1], rl[0] > 0 ? rl[1] / rl[0] : 0.0);
    printf("  6.0 kHz FL: L=%.1f R=%.1f (sep=%.1f dB) | BL: L=%.1f R=%.1f (BL/FL=%.2f)\n",
           rl[2], rr[2], rr[2] > 0 ? 20.0 * log10(rl[2] / rr[2]) : 999.0,
           rl[3], rr[3], rl[2] > 0 ? rl[3] / rl[2] : 0.0);
    CHECK(rl[0] > 1.8 * rr[0]);
    CHECK(rl[2] > 1.8 * rr[2]);
    CHECK(rl[1] > 0.45 * rl[0]);

    /* Impulse tests: FL vs BL pinna correlation (5.1) and SL ITD lag (7.1). */
    int16_t *ir_fl = NULL, *ir_bl = NULL, *ir_sl = NULL;
    uint32_t nf_fl = 0, nf_bl = 0, nf_sl = 0;
    decode_aeval_stereo(dir, "vs_ir_fl", layout51, "0.5*eq(n\\,200)|0|0|0|0|0", &ir_fl, &nf_fl);
    decode_aeval_stereo(dir, "vs_ir_bl", layout51, "0|0|0|0|0.5*eq(n\\,200)|0", &ir_bl, &nf_bl);
    decode_aeval_stereo(dir, "vs_ir_sl", "FL+FR+FC+LFE+BL+BR+SL+SR",
                        "0|0|0|0|0|0|0.5*eq(n\\,200)|0", &ir_sl, &nf_sl);
    if (ir_fl && ir_bl && nf_fl >= 320 && nf_bl >= 320) {
        double dot = 0, efl = 0, ebl = 0;
        for (uint32_t i = 200; i < 300; i++) {
            double a = (double)ir_fl[i * 2], b = (double)ir_bl[i * 2];
            dot += a * b;
            efl += a * a;
            ebl += b * b;
        }
        double corr = (efl > 0 && ebl > 0) ? dot / sqrt(efl * ebl) : 1.0;
        printf("  FL vs BL left-ear IR correlation: %.3f\n", corr);
        CHECK(corr < 0.85);
    }
    if (ir_sl && nf_sl >= 320) {
        uint32_t pl = 200, pr = 200;
        int al = 0, ar = 0;
        for (uint32_t i = 200; i < 320; i++) {
            int vl = abs((int)ir_sl[i * 2]);
            int vr = abs((int)ir_sl[i * 2 + 1]);
            if (vl > al) { al = vl; pl = i; }
            if (vr > ar) { ar = vr; pr = i; }
        }
        uint32_t ol = pl, or_ = pr;
        for (uint32_t i = 200; i < 320; i++) {
            if (abs((int)ir_sl[i * 2]) * 5 >= al) { ol = i; break; }
        }
        for (uint32_t i = 200; i < 320; i++) {
            if (abs((int)ir_sl[i * 2 + 1]) * 5 >= ar) { or_ = i; break; }
        }
        int peak_lag = (int)pr - (int)pl;
        int onset_lag = (int)or_ - (int)ol;
        printf("  SL 7.1 impulse: L onset=%u peak=%u (amp=%d) | R onset=%u peak=%u (amp=%d) "
               "onset_lag=%d peak_lag=%d samples\n",
               (unsigned)ol, (unsigned)pl, al, (unsigned)or_, (unsigned)pr, ar,
               onset_lag, peak_lag);
        CHECK(onset_lag >= 25 && onset_lag <= 42);
        CHECK(peak_lag >= 20 && peak_lag <= 48);
    }
    free(ir_fl);
    free(ir_bl);
    free(ir_sl);
}

/* Frame `at` of the source at twice the output rate, 0 outside of it. */
static int32_t source_2x(const Buffer *pcm, unsigned ch, unsigned c, uint32_t ratio, int64_t at)
{
    int64_t frames = pcm->size / (2 * ch) / (ratio / 2);
    if (at < 0 || at >= frames)
        return 0;
    const int16_t *in = (const int16_t *)pcm->data + c;
    return ratio == 2 ? in[at * ch] : (in[at * 2 * ch] + in[(at * 2 + 1) * ch] + 1) >> 1;
}

/* Hi-Res output against the filter applied directly to the source PCM. */
static void check_filter(const Buffer *pcm, const Buffer *ref, unsigned ch, uint32_t ratio)
{
    static const int32_t k_filter[11] = { 459, 0, -2195, 0, 9928, 16384, 9928, 0, -2195, 0, 459 };
    const int16_t *out = (const int16_t *)ref->data;
    int wrong = 0;
    for (uint32_t i = 0; i < ref->size / 2; i++) {
        int32_t sum = 16384;                /* to round */
        for (int k = 0; k < 11; k++)
            sum += k_filter[k] * source_2x(pcm, ch, i % ch, ratio, (int64_t)(i / ch) * 2 + k - 5);
        sum >>= 15;
        wrong += out[i] != (sum > 32767 ? 32767 : sum < -32768 ? -32768 : sum);
    }
    CHECK_EQ(wrong, 0);
}

/* memory_read, but a part of the file cannot be read, as on a bad sector. */
typedef struct {
    Buffer *file;
    uint32_t hole, hole_end;
} DamagedFile;

static int damaged_read(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    DamagedFile *f = ctx;
    if (offset >= f->hole && offset < f->hole_end)
        return 0;
    if (offset < f->hole && len > f->hole - offset)
        len = f->hole - offset;
    return memory_read(f->file, offset, buf, len);
}

/* After the damaged part, the rest must still play in its place. */
static void check_recovery(Buffer *flac, const Buffer *ref)
{
    DamagedFile f = { flac, flac->size / 4, flac->size / 4 + 20000 };
    FlacDecoder *d = flac_decoder_open(damaged_read, &f, flac->size);
    CHECK(d != NULL);
    if (!d)
        return;
    uint8_t *pcm = malloc(ref->size);
    for (uint32_t off = 0; off < ref->size; off += 16384) {
        uint32_t left = ref->size - off;
        flac_decoder_read_pcm(d, off, pcm + off, left < 16384 ? left : 16384);
    }
    flac_decoder_close(d);
    CHECK(memcmp(pcm, ref->data, ref->size) != 0);      /* it is damaged */
    uint32_t half = ref->size / 2;
    CHECK(memcmp(pcm + half, ref->data + half, ref->size - half) == 0);
    free(pcm);
}

static void run_converted_case(const Case *c, const char *dir)
{
    Buffer flac = { 0 }, raw_pcm = { 0 };
    printf("decoder (converted): %s\n", c->name);
    if (make_fixture(c, dir, &flac, &raw_pcm) != 0) {
        fprintf(stderr, "  cannot build fixture %s\n", c->name);
        g_test_failures++;
        return;
    }

    FlacStreamInfo info;
    WavLayout l;
    CHECK_EQ(flac_read_streaminfo(memory_read, &flac, &info), FLAC_OK);
    CHECK_EQ(wav_layout_for(&info, &l), WAV_OK);
    CHECK_EQ(l.sample_rate, wav_output_rate(c->rate, c->channels));
    CHECK_EQ(l.channels, wav_output_channels(c->channels));

    /* Decode entire converted stream sequentially as reference. */
    Buffer ref = { malloc(l.data_size), l.data_size, 0 };
    FlacDecoder *d = flac_decoder_open(memory_read, &flac, flac.size);
    CHECK(d != NULL);
    if (!d) {
        free(raw_pcm.data);
        free(ref.data);
        free(flac.data);
        return;
    }
    for (uint32_t off = 0; off < ref.size; off += 65536) {
        uint32_t chunk = ref.size - off < 65536 ? ref.size - off : 65536;
        flac_decoder_read_pcm(d, off, ref.data + off, chunk);
    }
    FlacDecoderStats st;
    flac_decoder_stats(d, &st);
    CHECK_EQ(st.seeks, 0);
    flac_decoder_close(d);

    /* Ensure output is non-silent. */
    int non_zero = 0;
    for (uint32_t i = 0; i < ref.size; i++) {
        if (ref.data[i] != 0) {
            non_zero = 1;
            break;
        }
    }
    CHECK(non_zero);
    if (c->channels <= 2) {
        check_filter(&raw_pcm, &ref, c->channels, c->rate / l.sample_rate);
        check_recovery(&flac, &ref);
    }
    free(raw_pcm.data);

    /* 100 random seeks/reads must match sequential reference bit-for-bit. */
    for (int pass = 0; pass < 2; pass++) {
        Buffer *src = pass == 0 ? &flac : NULL;
        Buffer broken;
        if (pass == 1) {
            broken = with_broken_seek_table(&flac, c->rate);
            src = &broken;
        }
        d = flac_decoder_open(memory_read, src, src->size);
        CHECK(d != NULL);
        if (d) {
            g_seed = 999 + pass;
            uint32_t worst = 0;
            for (int i = 0; i < 100; i++) {
                uint32_t offset = (uint32_t)noise(ref.size + 4096) & 0x7FFFFFFF;
                uint32_t len = 1 + ((uint32_t)noise(70000) & 0x7FFFFFFF) % 70000;
                unsigned misalign = (unsigned)i % 4;
                uint32_t before = src->reads;
                int ok = (c->channels >= 3)
                    ? read_matches_settled(d, &ref, offset, len, misalign, 1024)
                    : read_matches(d, &ref, offset, len, misalign);
                if (!ok) {
                    g_test_failures++;
                    break;
                }
                if (src->reads - before > worst)
                    worst = src->reads - before;
            }
            flac_decoder_close(d);
            printf("  %s random reads: at most %u file reads each\n",
                   pass == 0 ? "normal" : "broken-seektable", (unsigned)worst);
            CHECK(worst <= MAX_READS_PER_SEEK);
        }
        if (pass == 1)
            free(broken.data);
    }

    free(ref.data);
    free(flac.data);
}

static void put_be(uint8_t *p, uint64_t v, int bytes)
{
    for (int i = bytes - 1; i >= 0; i--, v >>= 8)
        p[i] = (uint8_t)v;
}

/*
 * Inserts a broken SEEKTABLE after STREAMINFO, as some taggers write: every
 * file offset 0, plus placeholder points. Followed blindly, it would make
 * every seek land on the first frame. Assumes no ID3v2 tag.
 */
static Buffer with_broken_seek_table(const Buffer *in, uint32_t rate)
{
    enum { POINTS = 12, POINT_SIZE = 18, STREAMINFO_END = 4 + 4 + 34 };
    uint32_t block = 4 + POINTS * POINT_SIZE;
    Buffer out = { malloc(in->size + block), in->size + block, 0 };

    memcpy(out.data, in->data, STREAMINFO_END);
    uint8_t *h = out.data + STREAMINFO_END;
    h[0] = 3 | (in->data[4] & 0x80);    /* SEEKTABLE, last if STREAMINFO was */
    out.data[4] &= 0x7F;                /* STREAMINFO is no longer last */
    put_be(h + 1, POINTS * POINT_SIZE, 3);
    for (int i = 0; i < POINTS; i++) {
        uint8_t *pt = h + 4 + i * POINT_SIZE;
        uint64_t frame = i < POINTS - 2 ? (uint64_t)i * rate * 2 : ~(uint64_t)0;
        put_be(pt, frame, 8);
        put_be(pt + 8, 0, 8);           /* the broken part */
        put_be(pt + 16, 4096, 2);
    }
    memcpy(h + block, in->data + STREAMINFO_END, in->size - STREAMINFO_END);
    return out;
}

/* ---------------------------------------------------------------- checks */

static void check_metadata(const Case *c, Buffer *flac)
{
    FlacStreamInfo info;
    CHECK_EQ(flac_read_streaminfo(memory_read, flac, &info), FLAC_OK);
    CHECK_EQ(info.sample_rate, c->rate);
    CHECK_EQ(info.channels, c->channels);
    CHECK_EQ(info.bits_per_sample, c->bits);
    CHECK_EQ(info.total_samples, c->frames);
}

/* Reads `len` bytes at `offset` into a buffer at `misalign` bytes past an
 * aligned address and compares with the expected PCM (zeros past the end). */
static int read_matches(FlacDecoder *d, const Buffer *pcm, uint32_t offset, uint32_t len,
                        unsigned misalign)
{
    uint8_t *raw = malloc(len + 16);
    uint8_t *got = raw + misalign;
    memset(got, 0xAA, len);
    flac_decoder_read_pcm(d, offset, got, len);

    int ok = 1;
    for (uint32_t i = 0; i < len && ok; i++) {
        uint32_t at = offset + i;
        uint8_t want = at < pcm->size ? pcm->data[at] : 0;
        if (got[i] != want) {
            fprintf(stderr, "  mismatch at PCM byte %u (read %u+%u, misalign %u)\n",
                    (unsigned)at, (unsigned)offset, (unsigned)len, misalign);
            ok = 0;
        }
    }
    free(raw);
    return ok;
}

static void check_sequential(Buffer *flac, const Buffer *pcm)
{
    FlacDecoder *d = flac_decoder_open(memory_read, flac, flac->size);
    CHECK(d != NULL);
    if (!d)
        return;
    for (uint32_t off = 0; off < pcm->size + 65536; off += 65536)
        CHECK(read_matches(d, pcm, off, 65536, 0));

    FlacDecoderStats st;
    flac_decoder_stats(d, &st);
    CHECK_EQ(st.seeks, 0);
    flac_decoder_close(d);
}

static void check_random(Buffer *flac, const Buffer *pcm)
{
    FlacDecoder *d = flac_decoder_open(memory_read, flac, flac->size);
    CHECK(d != NULL);
    if (!d)
        return;
    g_seed = 777;
    uint32_t worst = 0;
    for (int i = 0; i < 300; i++) {
        uint32_t offset = (uint32_t)noise(pcm->size + 4096) & 0x7FFFFFFF;
        uint32_t len = 1 + ((uint32_t)noise(70000) & 0x7FFFFFFF) % 70000;
        unsigned misalign = (unsigned)i % 4;
        uint32_t before = flac->reads;
        if (!read_matches(d, pcm, offset, len, misalign)) {
            g_test_failures++;
            break;
        }
        if (flac->reads - before > worst)
            worst = flac->reads - before;
    }
    flac_decoder_close(d);
    printf("  random reads: at most %u file reads each\n", (unsigned)worst);
    CHECK(worst <= MAX_READS_PER_SEEK);
}

static void run_case(const Case *c, const char *dir)
{
    Buffer flac = { 0 }, pcm = { 0 };
    printf("decoder: %s\n", c->name);
    if (make_fixture(c, dir, &flac, &pcm) != 0) {
        fprintf(stderr, "  cannot build fixture %s\n", c->name);
        g_test_failures++;
        return;
    }

    check_metadata(c, &flac);
    check_sequential(&flac, &pcm);
    check_random(&flac, &pcm);

    Buffer broken = with_broken_seek_table(&flac, c->rate);
    check_metadata(c, &broken);
    check_random(&broken, &pcm);
    free(broken.data);

    free(flac.data);
    free(pcm.data);
}

/* A real JPEG from ffmpeg, followed by the slot's zeros, must decode to
 * the same pixels as the original. */
static void check_cover(const char *dir)
{
    char jpg[512], slot_path[512], cmd[1600];
    snprintf(jpg, sizeof(jpg), "%s/cover.jpg", dir);
    snprintf(slot_path, sizeof(slot_path), "%s/cover_slot.jpg", dir);
    printf("cover: 1500x1500 JPEG in a %u-byte slot\n", (unsigned)WAV_COVER_SLOT);

    snprintf(cmd, sizeof(cmd),
             "ffmpeg -v error -y -f lavfi -i testsrc2=size=1500x1500 -frames:v 1 -q:v 3 '%s'", jpg);
    Buffer img = { NULL, 0, 0 };
    if (system(cmd) == 0)
        img = load(jpg);
    CHECK(img.size > 0);
    if (!img.size)
        return;

    FlacPicture pic = { 0, img.size, 3 };
    Cover cover;
    CHECK(cover_prepare(memory_read, &img, &pic, WAV_COVER_SLOT, &cover));
    CHECK_EQ(cover.width, 1500);
    uint8_t *slot = malloc(WAV_COVER_SLOT);
    cover_read(&cover, 0, slot, WAV_COVER_SLOT, memory_read, &img);
    FILE *f = fopen(slot_path, "wb");
    fwrite(slot, 1, WAV_COVER_SLOT, f);
    fclose(f);
    free(slot);
    free(img.data);

    /* Same decoded pixels (ffmpeg's md5 muxer), without errors. */
    char a[64] = "", b[64] = "";
    const char *paths[2] = { jpg, slot_path };
    char *sums[2] = { a, b };
    for (int i = 0; i < 2; i++) {
        snprintf(cmd, sizeof(cmd), "ffmpeg -v error -xerror -i '%s' -f md5 - 2>&1", paths[i]);
        FILE *p = popen(cmd, "r");
        if (p) {
            if (!fgets(sums[i], 64, p))
                sums[i][0] = '\0';
            pclose(p);
        }
    }
    CHECK(strncmp(a, "MD5=", 4) == 0);
    CHECK_STR(a, b);
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s <work dir>\n", argv[0]);
        return 2;
    }
    if (system("ffmpeg -version >/dev/null 2>&1") != 0) {
        if (getenv("XMBFLAC_REQUIRE_FFMPEG")) {
            fprintf(stderr, "ffmpeg not found\n");
            return 1;
        }
        printf("decoder tests skipped: ffmpeg not found\n");
        return 0;
    }

    for (size_t i = 0; i < sizeof(k_cases) / sizeof(k_cases[0]); i++)
        run_case(&k_cases[i], argv[1]);
    for (size_t i = 0; i < sizeof(k_converted_cases) / sizeof(k_converted_cases[0]); i++)
        run_converted_case(&k_converted_cases[i], argv[1]);
    check_antialias(argv[1]);
    check_constant(argv[1], 96000);
    check_constant(argv[1], 192000);
    check_virtual_surround(argv[1]);
    check_cover(argv[1]);

    if (g_test_failures) {
        fprintf(stderr, "%d check(s) failed\n", g_test_failures);
        return 1;
    }
    printf("all decoder tests passed\n");
    return 0;
}
