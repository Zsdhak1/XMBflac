/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - a CPU clock floor while FLAC is being decoded.
 *
 * With the screen off the XMB asks for a clock too low to decode FLAC. Its
 * requests are hooked: while a track plays, one below the floor gets the
 * floor instead, and any other passes as it is. So the XMB stays in charge
 * of the clock, and the plugin never has to put anything back.
 */
#ifndef XMBFLAC_CPU_CLOCK_H
#define XMBFLAC_CPU_CLOCK_H

#include <stdint.h>

/* The floors in MHz: frequencies of the PLL (see cpu_clock.c), as any other
 * runs the PLL faster than the CPU needs. */
#define CPU_CLOCK_LOW_MHZ   95      /* up to 48 kHz stereo */
#define CPU_CLOCK_MID_MHZ   222     /* 88.2/96 kHz stereo, 3-4 channels at 48 kHz */
#define CPU_CLOCK_HIGH_MHZ  333     /* above: 176.4/192 kHz, 5.1, 7.1 */

/* The floor a file of this format needs. */
int cpu_clock_floor_for(uint32_t sample_rate, uint8_t channels);

/* Installs the hook. Call once at module start, before the XMB sets its first
 * clock. Returns 0, or a negative value: then there is no floor. */
int cpu_clock_install(void);

/*
 * Sets the floor, in place of any other, and takes it off. If the XMB's last
 * request was below it (for the lowest one, only when the screen is off), the
 * clock changes right away, which can take a tenth of a second or more. The
 * caller serialises the calls (vfile's lock) and runs with k1 = 0.
 */
void cpu_clock_hold(int mhz);
void cpu_clock_release(void);

/* The current CPU clock in MHz, for logging. */
int cpu_clock_mhz(void);

#endif /* XMBFLAC_CPU_CLOCK_H */
