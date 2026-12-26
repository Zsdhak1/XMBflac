/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - dedicated PSP_THREAD_ATTR_VFPU kernel worker thread.
 *
 * VSH syscall threads may not have the VFPU attribute enabled, and the XMB
 * uses the VFPU for its wave/visualizer effects. Running VFPU instructions
 * on a dedicated kernel thread with PSP_THREAD_ATTR_VFPU lets the kernel
 * safely save/restore its VFPU context on every thread switch.
 */
#ifndef XMBFLAC_VFPU_WORKER_H
#define XMBFLAC_VFPU_WORKER_H

#include <stdbool.h>

typedef void (*VfpuJobFn)(void *arg);

/* Runs fn(arg) on the VFPU-enabled kernel thread (or directly on host builds).
 * Returns false if the worker thread could not be created; the caller should
 * fall back to a portable C implementation. */
bool vfpu_worker_run(VfpuJobFn fn, void *arg);

/* Stops the worker thread and frees its kernel UIDs (called in module_stop). */
void vfpu_worker_shutdown(void);

#endif /* XMBFLAC_VFPU_WORKER_H */
