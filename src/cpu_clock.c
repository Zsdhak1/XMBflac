/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - dynamic CPU clock floor (see cpu_clock.h).
 *
 * scePowerSetClockFrequency takes PLL, CPU and bus clocks. The system's
 * screen-off clock is 36 MHz with a 37 MHz bus (74 MHz PLL): the PLL is
 * put back as twice the bus. Clocks sometimes read back 1-2 MHz lower
 * than requested (e.g. 133 -> 132, 333 -> 332).
 */
#define LOG_TAG "clock"

#include <psppower.h>
#include <stdbool.h>

#include "cpu_clock.h"
#include "log.h"

static enum {
    CLOCK_SYSTEM,           /* the system's clock, untouched */
    CLOCK_RAISED,           /* ours: restore_* hold the system's */
    CLOCK_GAVE_UP,          /* raising failed: not retried at/below g_active_floor */
} g_state;

static int g_restore_cpu, g_restore_bus;
static int g_raised_mhz;    /* what the system reported after raising */
static int g_active_floor;  /* highest tier requested since release */

int cpu_clock_floor_for(uint32_t sample_rate, uint8_t channels)
{
    uint64_t sps = (uint64_t)sample_rate * channels;
    if (sps <= 100000u)
        return CPU_CLOCK_LOW_MHZ;
    if (sps <= 220000u)
        return CPU_CLOCK_MID_MHZ;
    return CPU_CLOCK_HIGH_MHZ;
}

static int quantize_tier(int min_mhz, int *bus_out)
{
    if (min_mhz <= CPU_CLOCK_LOW_MHZ) {
        *bus_out = 66;
        return CPU_CLOCK_LOW_MHZ;
    }
    if (min_mhz <= CPU_CLOCK_MID_MHZ) {
        *bus_out = 111;
        return CPU_CLOCK_MID_MHZ;
    }
    *bus_out = 166;
    return CPU_CLOCK_HIGH_MHZ;
}

static bool meets_floor(int mhz, int target)
{
    return mhz >= target - 2;
}

void cpu_clock_hold(int min_mhz)
{
    int bus_target;
    int target = quantize_tier(min_mhz, &bus_target);

    if (g_state == CLOCK_GAVE_UP && target <= g_active_floor)
        return;

    int cpu = scePowerGetCpuClockFrequencyInt();
    if (meets_floor(cpu, target)) {
        if (target > g_active_floor)
            g_active_floor = target;
        return;
    }

    /* Below target: save the system's clock only if we haven't already raised
     * it ourselves (or if the system changed it underneath us, e.g. screen off). */
    int bus = scePowerGetBusClockFrequencyInt();
    if (g_state != CLOCK_RAISED || cpu != g_raised_mhz) {
        g_restore_cpu = cpu;
        g_restore_bus = bus;
    }

    int ret = scePowerSetClockFrequency(target, target, bus_target);
    int now = scePowerGetCpuClockFrequencyInt();
    if (ret < 0 || !meets_floor(now, target)) {
        LOG_W("cannot raise the CPU from %d MHz to %d MHz (%08X, now %d MHz): giving up",
              cpu, target, (unsigned)ret, now);
        g_active_floor = target;
        g_state = CLOCK_GAVE_UP;
        return;
    }
    LOG_I("CPU raised from %d/%d MHz to %d/%d MHz (target %d)", cpu, bus, now,
          scePowerGetBusClockFrequencyInt(), target);
    g_raised_mhz = now;
    g_active_floor = target;
    g_state = CLOCK_RAISED;
}

void cpu_clock_release(void)
{
    if (g_state == CLOCK_RAISED) {
        int cpu = scePowerGetCpuClockFrequencyInt();
        if (cpu == g_raised_mhz) {
            int pll = g_restore_bus * 2;
            if (pll < g_restore_cpu)
                pll = g_restore_cpu;
            int ret = scePowerSetClockFrequency(pll, g_restore_cpu, g_restore_bus);
            if (ret < 0)
                LOG_W("cannot restore the CPU to %d/%d MHz: %08X", g_restore_cpu,
                      g_restore_bus, (unsigned)ret);
            else
                LOG_I("CPU restored to %d/%d MHz", g_restore_cpu, g_restore_bus);
        } else {
            LOG_D("CPU at %d MHz, set by the system: left as is", cpu);
        }
    }
    g_active_floor = 0;
    g_state = CLOCK_SYSTEM;
}

int cpu_clock_mhz(void)
{
    return scePowerGetCpuClockFrequencyInt();
}
