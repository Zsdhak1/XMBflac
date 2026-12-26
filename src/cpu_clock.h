/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - 3-tier dynamic CPU clock floor while FLAC is being decoded.
 *
 * Callers serialise the calls (vfile's lock) and run with k1 = 0.
 */
#ifndef XMBFLAC_CPU_CLOCK_H
#define XMBFLAC_CPU_CLOCK_H

#include <stdint.h>

#define CPU_CLOCK_LOW_MHZ   133     /* <= 48 kHz mono/stereo */
#define CPU_CLOCK_MID_MHZ   222     /* 88.2/96 kHz stereo, 44.1/48 kHz 3-4 ch */
#define CPU_CLOCK_HIGH_MHZ  333     /* >= 176.4 kHz or 5.1-7.1 surround */

/* Picks the minimum CPU clock needed for an input stream format. */
int cpu_clock_floor_for(uint32_t sample_rate, uint8_t channels);

/*
 * Raises the clock to at least `min_mhz` if it is below. Cheap when it is
 * not: call it often (vfile does before each decoding step), since the
 * screen may turn off at any moment. If raising fails for a tier, it is
 * not retried at or below that tier until cpu_clock_release.
 */
void cpu_clock_hold(int min_mhz);

/* Playback is over: puts back the clock the system had set, unless the
 * system has set another one since. */
void cpu_clock_release(void);

/* The current CPU clock in MHz, for logging. */
int cpu_clock_mhz(void);

#endif /* XMBFLAC_CPU_CLOCK_H */
