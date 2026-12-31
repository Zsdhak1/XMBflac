/* SPDX-License-Identifier: GPL-3.0-or-later */
/* XMBflac - what the tested code needs of the SDK's pspkernel.h, for the host tests. */
#ifndef XMBFLAC_TEST_PSPKERNEL_H
#define XMBFLAC_TEST_PSPKERNEL_H

#include <pspiofilemgr.h>

SceUID sceKernelCreateSema(const char *name, u32 attr, int count, int max, void *option);
int sceKernelWaitSema(SceUID sema, int count, u32 *timeout);
int sceKernelSignalSema(SceUID sema, int count);
u32 sceKernelGetSystemTimeLow(void);

#endif /* XMBFLAC_TEST_PSPKERNEL_H */
