/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - dedicated PSP_THREAD_ATTR_VFPU kernel worker thread.
 */
#include "vfpu_worker.h"

#ifdef __PSP__

#define LOG_TAG "vfpu"

#include <pspkernel.h>
#include <pspthreadman.h>

#include "kernel_util.h"
#include "log.h"

#define VFPU_STACK_SIZE (8 * 1024)
#define VFPU_THREAD_PRIO 0x18   /* above the default, 0x20: a read waits for it */

static bool g_running;
static SceUID g_thid = -1;
static SceUID g_req_sema = -1;
static SceUID g_done_sema = -1;

static volatile VfpuJobFn g_job_fn;
static void *volatile g_job_arg;

static int vfpu_thread_main(SceSize args, void *argp)
{
    (void)args;
    (void)argp;

    while (sceKernelWaitSema(g_req_sema, 1, NULL) >= 0) {
        g_job_fn(g_job_arg);
        sceKernelSignalSema(g_done_sema, 1);
    }
    return 0;
}

/* Requires k1 = 0. */
static bool create_worker(void)
{
    g_req_sema = sceKernelCreateSema("xmbflac_vfpu_req", 0, 0, 1, NULL);
    if (g_req_sema < 0) {
        LOG_W("cannot create vfpu req sema: %08X", (unsigned)g_req_sema);
        goto fail;
    }
    g_done_sema = sceKernelCreateSema("xmbflac_vfpu_done", 0, 0, 1, NULL);
    if (g_done_sema < 0) {
        LOG_W("cannot create vfpu done sema: %08X", (unsigned)g_done_sema);
        goto fail;
    }
    g_thid = sceKernelCreateThread("xmbflac_vfpu", vfpu_thread_main,
                                   VFPU_THREAD_PRIO, VFPU_STACK_SIZE,
                                   PSP_THREAD_ATTR_VFPU, NULL);
    if (g_thid < 0) {
        LOG_W("cannot create vfpu thread: %08X", (unsigned)g_thid);
        goto fail;
    }
    int ret = sceKernelStartThread(g_thid, 0, NULL);
    if (ret < 0) {
        LOG_W("cannot start vfpu thread: %08X", (unsigned)ret);
        goto fail;
    }
    LOG_I("VFPU worker thread started (thid=%d)", (int)g_thid);
    return true;

fail:
    if (g_thid >= 0)
        sceKernelDeleteThread(g_thid);
    if (g_done_sema >= 0)
        sceKernelDeleteSema(g_done_sema);
    if (g_req_sema >= 0)
        sceKernelDeleteSema(g_req_sema);
    g_thid = g_done_sema = g_req_sema = -1;
    return false;
}

void vfpu_worker_start(void)
{
    if (g_running)
        return;
    u32 k1 = k1_enter_kernel();
    g_running = create_worker();
    k1_restore(k1);
}

bool vfpu_worker_run(VfpuJobFn fn, void *arg)
{
    if (!g_running)
        return false;

    u32 k1 = k1_enter_kernel();
    g_job_fn = fn;
    g_job_arg = arg;
    bool ok = sceKernelSignalSema(g_req_sema, 1) >= 0 &&
              sceKernelWaitSema(g_done_sema, 1, NULL) >= 0;
    k1_restore(k1);
    return ok;
}

#else /* host build */

void vfpu_worker_start(void)
{
}

bool vfpu_worker_run(VfpuJobFn fn, void *arg)
{
    fn(arg);
    return true;
}

#endif /* __PSP__ */
