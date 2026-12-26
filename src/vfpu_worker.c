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
#define VFPU_THREAD_PRIO 0x18

enum {
    WORKER_UNINIT = 0,
    WORKER_READY,
    WORKER_FAILED,
};

static int g_state;
static SceUID g_thid = -1;
static SceUID g_req_sema = -1;
static SceUID g_done_sema = -1;

static volatile VfpuJobFn g_job_fn;
static void *volatile g_job_arg;
static volatile int g_stop;

static int vfpu_thread_main(SceSize args, void *argp)
{
    (void)args;
    (void)argp;

    for (;;) {
        if (sceKernelWaitSema(g_req_sema, 1, NULL) < 0)
            break;
        if (g_stop)
            break;
        VfpuJobFn fn = g_job_fn;
        if (fn)
            fn(g_job_arg);
        sceKernelSignalSema(g_done_sema, 1);
    }
    return 0;
}

static void cleanup_locked(void)
{
    if (g_req_sema >= 0) {
        sceKernelDeleteSema(g_req_sema);
        g_req_sema = -1;
    }
    if (g_done_sema >= 0) {
        sceKernelDeleteSema(g_done_sema);
        g_done_sema = -1;
    }
    if (g_thid >= 0) {
        sceKernelDeleteThread(g_thid);
        g_thid = -1;
    }
}

/* Requires k1 = 0. */
static bool init_locked(void)
{
    if (g_state == WORKER_READY)
        return true;
    if (g_state == WORKER_FAILED)
        return false;

    g_stop = 0;
    g_job_fn = NULL;
    g_job_arg = NULL;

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

    g_state = WORKER_READY;
    LOG_I("VFPU worker thread started (thid=%d)", (int)g_thid);
    return true;

fail:
    cleanup_locked();
    g_state = WORKER_FAILED;
    return false;
}

bool vfpu_worker_run(VfpuJobFn fn, void *arg)
{
    if (!fn)
        return false;

    u32 k1 = k1_enter_kernel();
    if (!init_locked()) {
        k1_restore(k1);
        return false;
    }
    g_job_fn = fn;
    g_job_arg = arg;
    __asm__ volatile("" ::: "memory");

    int ok = (sceKernelSignalSema(g_req_sema, 1) >= 0) &&
             (sceKernelWaitSema(g_done_sema, 1, NULL) >= 0);
    g_job_fn = NULL;
    g_job_arg = NULL;
    k1_restore(k1);
    return ok;
}

void vfpu_worker_shutdown(void)
{
    u32 k1 = k1_enter_kernel();
    if (g_state == WORKER_READY) {
        g_stop = 1;
        __asm__ volatile("" ::: "memory");
        sceKernelSignalSema(g_req_sema, 1);
        SceUInt timeout = 100000; /* 100 ms */
        sceKernelWaitThreadEnd(g_thid, &timeout);
        cleanup_locked();
        g_state = WORKER_UNINIT;
    }
    k1_restore(k1);
}

#else /* host build */

bool vfpu_worker_run(VfpuJobFn fn, void *arg)
{
    if (!fn)
        return false;
    fn(arg);
    return true;
}

void vfpu_worker_shutdown(void)
{
}

#endif /* __PSP__ */
