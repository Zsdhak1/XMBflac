/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - virtual WAV files.
 *
 * Each open virtual file gets a synthetic handle (VFD_BASE); the backing FLAC
 * file is opened lazily when cover bytes or PCM audio are read. It serves the
 * WAV header, cover slot, and decoded PCM audio.
 *
 * Every function may be called from any thread, on behalf of user or kernel
 * callers. Buffers passed in must already be validated for the caller.
 */
#ifndef XMBFLAC_VFILE_H
#define XMBFLAC_VFILE_H

#include <pspiofilemgr.h>
#include <psptypes.h>
#include <stdbool.h>

#include "io_funcs.h"
#include "wav.h"

/* `io` must stay valid; its entries may change (see io_funcs.h). */
int vfile_init(const IoFuncs *io);

/* Layout of the virtual WAV for a FLAC file, without keeping it open, and
 * its STREAMINFO in `info` (may be NULL). `stat` is the file's own: while it
 * is the same, the file is only read once. Returns 0, or a negative value if
 * the file is not a FLAC we can serve. */
int vfile_probe(const char *flac_path, const SceIoStat *stat, WavLayout *layout,
                FlacStreamInfo *info);

/* Answers getstat() from RAM when the FLAC's stream info and stat are cached. */
bool vfile_cached_stat(const char *flac_path, SceIoStat *stat_out);

/* Whether `flac_path` has a supported cached entry (lets hk_open skip probing
 * for a nonexistent .wav file). */
bool vfile_has_cached(const char *flac_path);

/* Opens a FLAC file as a virtual WAV. Returns its fd or a negative error. */
SceUID vfile_open(const char *flac_path);

/* Whether `fd` is a virtual file. Lock-free: a true result is re-checked
 * by the functions below, which fail with SCE_KERNEL_ERROR_BADF if the fd
 * was closed in the meantime. */
bool vfile_owns(SceUID fd);

int vfile_read(SceUID fd, void *buf, u32 len);
SceOff vfile_lseek(SceUID fd, SceOff offset, int whence);
int vfile_close(SceUID fd);

#endif /* XMBFLAC_VFILE_H */
