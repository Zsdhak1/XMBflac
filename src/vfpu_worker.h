/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - dedicated PSP_THREAD_ATTR_VFPU kernel worker thread.
 *
 * VSH syscall threads may not have the VFPU attribute enabled, and the XMB
 * uses the VFPU for its wave/visualizer effects. Running VFPU instructions
 * on a dedicated kernel thread with PSP_THREAD_ATTR_VFPU lets the kernel
 * safely save/restore its VFPU context on every thread switch.
 *
 * Not thread-safe: there is one worker, with one job at a time. The decoder
 * only runs with the lock of vfile.c held.
 */
#ifndef XMBFLAC_VFPU_WORKER_H
#define XMBFLAC_VFPU_WORKER_H

#include <stdbool.h>

typedef void (*VfpuJobFn)(void *arg);

/* Creates the thread if it is not running yet; it is never stopped. If that
 * fails, the next call tries again. Does nothing on host builds. */
void vfpu_worker_start(void);

/* Runs fn(arg) on the thread and waits for it (runs it directly on host
 * builds). Returns false if the thread is not running; the caller should
 * fall back to a portable C implementation. */
bool vfpu_worker_run(VfpuJobFn fn, void *arg);

#endif /* XMBFLAC_VFPU_WORKER_H */
