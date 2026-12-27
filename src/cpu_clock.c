/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - CPU clock floor (see cpu_clock.h).
 *
 * What the firmware does, as read in 6.61's vshmain.prx and power.prx:
 *
 * - The XMB sets the PLL, CPU and bus clocks together, through
 *   scePower_469989AD: 74/37/37 MHz when the screen turns off (95/47/47 on a
 *   PSP-1000) and 222/222/111 when it turns on. It remembers what it asked
 *   for and does not ask again, so a clock changed behind its back stays.
 * - The PLL only runs at 19, 37, 74, 95, 111, 133, 148, 166, 190, 222, 266 or
 *   333 MHz. A request gets the next one up: 100 would run it at 111.
 * - Changing the PLL takes a mutex and waits for the next vertical blank.
 *   Other requests may come in the meantime.
 * - Clocks read back rounded down, 37 as 36 and 95 as 94: a reading must never
 *   be used as a request, or the clock drops a little every time.
 */
#define LOG_TAG "clock"

#include <pspintrman.h>
#include <psppower.h>
#include <stdbool.h>
#include <stdint.h>

#include "cpu_clock.h"
#include "hook.h"
#include "log.h"
#include "sysctrl.h"

#define SET_CLOCKS_NID 0x469989AD

typedef struct {
    int pll, cpu, bus;
} Clocks;

/* The clock should be g_request, raised to g_floor if below. Both change with
 * interrupts suspended, and g_version with them. */
static Clocks g_request;            /* the XMB's last one; all 0 until then */
static int g_floor;                 /* in MHz; 0 if there is none */
static volatile u32 g_version;

static HookTrampoline g_trampoline;
static int (*g_set_clocks)(int pll, int cpu, int bus);  /* the original */

int cpu_clock_floor_for(uint32_t sample_rate, uint8_t channels)
{
    uint64_t samples = (uint64_t)sample_rate * channels;
    if (samples <= 100000)
        return CPU_CLOCK_LOW_MHZ;
    if (samples <= 220000)
        return CPU_CLOCK_MID_MHZ;
    return CPU_CLOCK_HIGH_MHZ;
}

static bool below_floor(Clocks c, int floor)
{
    return c.cpu > 0 && c.cpu < floor;
}

static Clocks raise_to_floor(Clocks c, int floor)
{
    if (c.pll < floor)
        c.pll = floor;
    if (c.bus < floor / 2)
        c.bus = floor / 2;
    c.cpu = floor;
    return c;
}

/*
 * Sets the clock the request and the floor call for. The XMB's threads and
 * ours may be in here at once, waiting for each other's change to finish, in
 * any order. Each one starts over if something changed since it looked, so
 * the last one to finish always leaves the right clock.
 */
static int apply(void)
{
    u32 version;
    int ret;
    do {
        int intr = sceKernelCpuSuspendIntr();
        version = g_version;
        Clocks asked = g_request;
        int floor = g_floor;
        sceKernelCpuResumeIntr(intr);

        bool raise = below_floor(asked, floor);
        Clocks c = raise ? raise_to_floor(asked, floor) : asked;
        ret = g_set_clocks(c.pll, c.cpu, c.bus);
        LOG_I("XMB's request of %d/%d/%d MHz %s: %08X, CPU at %d, bus at %d", asked.pll,
              asked.cpu, asked.bus, raise ? "raised to the floor" : "set as it is", (unsigned)ret,
              scePowerGetCpuClockFrequencyInt(), scePowerGetBusClockFrequencyInt());
    } while (version != g_version);
    return ret;
}

static int set_clocks_hook(int pll, int cpu, int bus)
{
    int intr = sceKernelCpuSuspendIntr();
    g_request = (Clocks){ pll, cpu, bus };
    g_version++;
    sceKernelCpuResumeIntr(intr);
    return apply();
}

int cpu_clock_install(void)
{
    u32 addr = sctrlHENFindFunction("scePower_Service", "scePower", SET_CLOCKS_NID);
    if (!addr) {
        LOG_E("scePower_%08X not found", (unsigned)SET_CLOCKS_NID);
        return -1;
    }
    HookStatus s = hook_inline((void *)(uintptr_t)addr, set_clocks_hook, &g_trampoline,
                               (void **)&g_set_clocks);
    if (s != HOOK_OK) {
        LOG_E("cannot hook scePower_%08X: %d", (unsigned)SET_CLOCKS_NID, s);
        return -1;
    }
    LOG_I("hook installed");
    return 0;
}

static void set_floor(int mhz)
{
    int intr = sceKernelCpuSuspendIntr();
    bool changed = g_floor != mhz;
    bool matters = below_floor(g_request, g_floor) || below_floor(g_request, mhz);
    if (changed) {
        g_floor = mhz;
        g_version++;
    }
    sceKernelCpuResumeIntr(intr);

    /* A request at or above both floors is the same with either: leave the
     * clock alone, someone else may have set it (ARK-4 can fix the XMB's
     * clock). Without the hook there is never a request. */
    if (changed && matters)
        apply();
}

void cpu_clock_hold(int mhz)
{
    set_floor(mhz);
}

void cpu_clock_release(void)
{
    set_floor(0);
}

int cpu_clock_mhz(void)
{
    return scePowerGetCpuClockFrequencyInt();
}
