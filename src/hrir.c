/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - virtual surround for multi-channel files (see hrir.h).
 */
#include <stddef.h>
#include <string.h>

#include "hrir.h"
#include "hrir_data.h"
#include "mem.h"
#include "vfpu_worker.h"

#define LFE_GAIN   0.28f             /* follows HEADROOM_GAIN in tools/gen_hrir.py */
#define HRIR_CHUNK 128
#define HRIR_HIST  (HRIR_TAPS - 1)   /* 79 */
#define HRIR_BUF   216               /* >= 79 + 128 + 4, multiple of 4 (864 B, 16-byte aligned) */

enum {
    SIG_FC = 0,
    SIG_FM,
    SIG_FS,
    SIG_SM,
    SIG_SS,
    SIG_BM,  /* reused for BC in 6.1 (ch == 7) */
    SIG_BS,
    SIG_COUNT
};

struct HrirState {
    /* Must stay first so each row is 16-byte aligned (mem_alloc aligns to 16 B). */
    _Alignas(16) float sig[SIG_COUNT][HRIR_BUF];
    float lp_lfe;
    float lfe_alpha;
};

static inline float hrir_dot84_c(const float *x, const float *h)
{
    float acc = 0.0f;
    for (int i = 0; i < HRIR_PADDED; i++)
        acc += x[i] * h[i];
    return acc;
}

#ifdef __PSP__
static inline float hrir_dot84_vfpu(const float *x, const float *h)
{
    float res;
    int cnt = 5;
    __asm__ volatile (
        "vzero.s s000\n"
        "1:\n"
        "lv.q    C100,  0(%0)\n"
        "lv.q    C110, 16(%0)\n"
        "lv.q    C120, 32(%0)\n"
        "lv.q    C130, 48(%0)\n"
        "lv.q    C200,  0(%1)\n"
        "lv.q    C210, 16(%1)\n"
        "lv.q    C220, 32(%1)\n"
        "lv.q    C230, 48(%1)\n"
        "vdot.q  s010, C100, C200\n"
        "vdot.q  s020, C110, C210\n"
        "vdot.q  s030, C120, C220\n"
        "vdot.q  s300, C130, C230\n"
        "vadd.s  s010, s010, s020\n"
        "vadd.s  s030, s030, s300\n"
        "vadd.s  s010, s010, s030\n"
        "vadd.s  s000, s000, s010\n"
        "addiu   %0, %0, 64\n"
        "addiu   %1, %1, 64\n"
        "addiu   %2, %2, -1\n"
        "bnez    %2, 1b\n"
        "lv.q    C100,  0(%0)\n"
        "lv.q    C200,  0(%1)\n"
        "vdot.q  s010, C100, C200\n"
        "vadd.s  s000, s000, s010\n"
        "sv.s    s000, 0(%3)\n"
        : "+r"(x), "+r"(h), "+r"(cnt)
        : "r"(&res)
        : "memory"
    );
    return res;
}
#endif

static inline int16_t clamp_f_s16(float v)
{
    if (v > 32767.0f)
        return 32767;
    if (v < -32768.0f)
        return -32768;
    return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

typedef struct {
    HrirState *s;
    const int16_t *src;
    int16_t *dst;
    uint32_t frames;
    unsigned ch;
} HrirJob;

static void run_chunk_loop(HrirState *s, const int16_t *src, int16_t *dst,
                           uint32_t frames, unsigned ch, int use_vfpu)
{
#ifndef __PSP__
    (void)use_vfpu;
#endif
    const int has_fc   = (ch == 3 || ch >= 5);
    const int has_lfe  = (ch >= 6);
    const int has_side = (ch >= 7);
    const int has_back = (ch >= 4 && ch != 7);
    const int has_bc   = (ch == 7);
    const float alpha  = s->lfe_alpha;
    float lp_lfe = s->lp_lfe;

    uint32_t done = 0;
    while (done < frames) {
        uint32_t n = frames - done;
        if (n > HRIR_CHUNK)
            n = HRIR_CHUNK;

        /* Load Mid/Side float inputs after the 79-sample history tail. */
        const int16_t *sp = src + done * ch;
        for (uint32_t i = 0; i < n; i++, sp += ch) {
            float fl = (float)sp[0];
            float fr = (float)sp[1];
            float fc = 0.0f, bl = 0.0f, br = 0.0f, sl = 0.0f, sr = 0.0f, bc = 0.0f;
            switch (ch) {
            case 3: fc = (float)sp[2]; break;
            case 4: bl = (float)sp[2]; br = (float)sp[3]; break;
            case 5: fc = (float)sp[2]; bl = (float)sp[3]; br = (float)sp[4]; break;
            case 6: fc = (float)sp[2]; bl = (float)sp[4]; br = (float)sp[5]; break;
            case 7:
                fc = (float)sp[2]; bc = (float)sp[4];
                sl = (float)sp[5]; sr = (float)sp[6];
                break;
            default: /* 8 */
                fc = (float)sp[2]; bl = (float)sp[4]; br = (float)sp[5];
                sl = (float)sp[6]; sr = (float)sp[7];
                break;
            }
            uint32_t w = HRIR_HIST + i;
            s->sig[SIG_FM][w] = fl + fr;
            s->sig[SIG_FS][w] = fl - fr;
            if (has_fc)
                s->sig[SIG_FC][w] = fc;
            if (has_side) {
                s->sig[SIG_SM][w] = sl + sr;
                s->sig[SIG_SS][w] = sl - sr;
            }
            if (has_back) {
                s->sig[SIG_BM][w] = bl + br;
                s->sig[SIG_BS][w] = bl - br;
            } else if (has_bc) {
                s->sig[SIG_BM][w] = bc;
            }
        }

        /* Zero 4 trailing floats so phase 0..3 aligned 84-float reads never see garbage. */
        uint32_t z = HRIR_HIST + n;
        for (int k = 0; k < 4; k++) {
            s->sig[SIG_FM][z + k] = 0.0f;
            s->sig[SIG_FS][z + k] = 0.0f;
            if (has_fc)
                s->sig[SIG_FC][z + k] = 0.0f;
            if (has_side) {
                s->sig[SIG_SM][z + k] = 0.0f;
                s->sig[SIG_SS][z + k] = 0.0f;
            }
            if (has_back) {
                s->sig[SIG_BM][z + k] = 0.0f;
                s->sig[SIG_BS][z + k] = 0.0f;
            } else if (has_bc) {
                s->sig[SIG_BM][z + k] = 0.0f;
            }
        }

        /* Convolve chunk using 4-phase aligned reversed SADIE II D1 HRIRs. */
        int16_t *dp = dst + done * 2;
        const int16_t *lp_src = src + done * ch;
        for (uint32_t i = 0; i < n; i++, dp += 2, lp_src += ch) {
            uint32_t base = i & ~3u;
            uint32_t p = i & 3u;
            float out_m, out_s;

#ifdef __PSP__
            if (use_vfpu) {
                out_m = hrir_dot84_vfpu(&s->sig[SIG_FM][base], k_hrir_fl_mid[p]);
                out_s = hrir_dot84_vfpu(&s->sig[SIG_FS][base], k_hrir_fl_side[p]);
                if (has_fc)
                    out_m += hrir_dot84_vfpu(&s->sig[SIG_FC][base], k_hrir_fc[p]);
                if (has_side) {
                    out_m += hrir_dot84_vfpu(&s->sig[SIG_SM][base], k_hrir_sl_mid[p]);
                    out_s += hrir_dot84_vfpu(&s->sig[SIG_SS][base], k_hrir_sl_side[p]);
                }
                if (has_back) {
                    out_m += hrir_dot84_vfpu(&s->sig[SIG_BM][base], k_hrir_bl_mid[p]);
                    out_s += hrir_dot84_vfpu(&s->sig[SIG_BS][base], k_hrir_bl_side[p]);
                } else if (has_bc) {
                    out_m += hrir_dot84_vfpu(&s->sig[SIG_BM][base], k_hrir_bc[p]);
                }
            } else
#endif
            {
                out_m = hrir_dot84_c(&s->sig[SIG_FM][base], k_hrir_fl_mid[p]);
                out_s = hrir_dot84_c(&s->sig[SIG_FS][base], k_hrir_fl_side[p]);
                if (has_fc)
                    out_m += hrir_dot84_c(&s->sig[SIG_FC][base], k_hrir_fc[p]);
                if (has_side) {
                    out_m += hrir_dot84_c(&s->sig[SIG_SM][base], k_hrir_sl_mid[p]);
                    out_s += hrir_dot84_c(&s->sig[SIG_SS][base], k_hrir_sl_side[p]);
                }
                if (has_back) {
                    out_m += hrir_dot84_c(&s->sig[SIG_BM][base], k_hrir_bl_mid[p]);
                    out_s += hrir_dot84_c(&s->sig[SIG_BS][base], k_hrir_bl_side[p]);
                } else if (has_bc) {
                    out_m += hrir_dot84_c(&s->sig[SIG_BM][base], k_hrir_bc[p]);
                }
            }

            if (has_lfe) {
                float x = (float)lp_src[3];
                lp_lfe += alpha * (x - lp_lfe);
                out_m += lp_lfe * LFE_GAIN;
            }

            dp[0] = clamp_f_s16(out_m + out_s);
            dp[1] = clamp_f_s16(out_m - out_s);
        }

        /* Slide last 79 input samples to the start of each active row. */
        memmove(s->sig[SIG_FM], s->sig[SIG_FM] + n, HRIR_HIST * sizeof(float));
        memmove(s->sig[SIG_FS], s->sig[SIG_FS] + n, HRIR_HIST * sizeof(float));
        if (has_fc)
            memmove(s->sig[SIG_FC], s->sig[SIG_FC] + n, HRIR_HIST * sizeof(float));
        if (has_side) {
            memmove(s->sig[SIG_SM], s->sig[SIG_SM] + n, HRIR_HIST * sizeof(float));
            memmove(s->sig[SIG_SS], s->sig[SIG_SS] + n, HRIR_HIST * sizeof(float));
        }
        if (has_back) {
            memmove(s->sig[SIG_BM], s->sig[SIG_BM] + n, HRIR_HIST * sizeof(float));
            memmove(s->sig[SIG_BS], s->sig[SIG_BS] + n, HRIR_HIST * sizeof(float));
        } else if (has_bc) {
            memmove(s->sig[SIG_BM], s->sig[SIG_BM] + n, HRIR_HIST * sizeof(float));
        }

        done += n;
    }

    s->lp_lfe = lp_lfe;
}

static void hrir_vfpu_job(void *arg)
{
    HrirJob *j = arg;
    run_chunk_loop(j->s, j->src, j->dst, j->frames, j->ch, 1);
}

HrirState *hrir_create(uint32_t rate)
{
    HrirState *s = mem_alloc(sizeof(*s));
    if (!s)
        return NULL;
    memset(s, 0, sizeof(*s));
    /* ~240 Hz 1-pole LP coefficient: 2*pi*240 / rate ~= 1508 / rate. */
    float a = rate ? (1508.0f / (float)rate) : 0.0314f;
    if (a > 0.5f)
        a = 0.5f;
    s->lfe_alpha = a;
    vfpu_worker_start();
    return s;
}

void hrir_destroy(HrirState *s)
{
    mem_free(s);
}

void hrir_reset(HrirState *s)
{
    if (!s)
        return;
    memset(s->sig, 0, sizeof(s->sig));
    s->lp_lfe = 0.0f;
}

void hrir_process(HrirState *s, const int16_t *src, int16_t *dst,
                  uint32_t frames, unsigned ch)
{
    if (!s || frames == 0 || ch < 3 || ch > 8)
        return;
    HrirJob job = { s, src, dst, frames, ch };
    if (!vfpu_worker_run(hrir_vfpu_job, &job))
        run_chunk_loop(s, src, dst, frames, ch, 0);
}
