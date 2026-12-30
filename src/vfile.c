/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - virtual WAV files (see vfile.h).
 *
 * A fixed table of open files, guarded by one kernel semaphore. The XMB
 * keeps at most two fds open per track, plus short-lived ones while
 * listing, so VFILE_MAX leaves plenty of room.
 *
 * The decoder is created on the first read that starts inside the PCM
 * data (never on header reads while listing a folder, which get silence
 * if they spill past the data header) and freed on close. Decoding runs on
 * an extended kernel stack (kstack.h), with the lock held: the PSP has one
 * core, so serialising reads costs nothing, and the XMB's prefetch threads
 * share fds anyway.
 *
 * STREAMINFO, cover geometry, and tags are cached in RAM (meta_cache.h).
 * On a miss, opening runs on the extended stack through a pinned head plus
 * a sliding read window, so STREAMINFO, metadata, and the JPEG frame header
 * share a single pass. The cover bytes themselves are read from the FLAC
 * when the XMB reads the slot, 64 KiB at a time.
 */
#define LOG_TAG "vfile"

#include <pspkernel.h>
#include <pspiofilemgr.h>
#include <string.h>

#include "cover.h"
#include "cpu_clock.h"
#include "flac_decoder.h"
#include "flac_meta.h"
#include "jpeg_thumb.h"
#include "kernel_util.h"
#include "kstack.h"
#include "log.h"
#include "mem.h"
#include "meta_cache.h"
#include "path.h"
#include "vfile.h"
#include "xmb_utf8.h"

#define VFILE_MAX   8
#define FD_FREE     (-1)
#define FD_RESERVED (-2)            /* being set up by vfile_open */
#define VFD_BASE    0x3F100000u     /* synthetic SceUID namespace */

/* Buffers for reading STREAMINFO, metadata, and cover headers on open. */
#define OPEN_HEAD_SIZE     2048
#define OPEN_WIN_SIZE      1024
#define OPEN_META_WIN_SIZE 512

/* Persistent cover read-ahead buffer, kept alive across repeated XMB opens
 * of the same track and released when playback starts. */
#define READ_AHEAD_SIZE    0x10000u

/* A read of 64 KiB holds ~370 ms of 44.1 kHz stereo audio; warn well
 * before decoding gets close to that. Only sequential reads are checked:
 * after a seek, the binary search alone takes most of this. */
#define SLOW_READ_US 60000

typedef struct {
    const IoFuncs *io;
    SceUID fd;
} FdReader;

typedef struct {
    volatile SceUID fd;             /* synthetic vfd, FD_RESERVED, or FD_FREE */
    SceUID real_fd;                 /* backing FLAC fd, or -1 until needed */
    u64 path_hash;
    u32 flac_size;
    u32 mtime;
    char path[PATH_MAX_LEN];
    u32 pos;
    WavLayout layout;
    u8 header[WAV_HEADER_SIZE];
    u8 data_header[WAV_DATA_HEADER_SIZE];
    Cover cover;
    FdReader reader;                /* the decoder's I/O context */
    FlacDecoder *decoder;           /* NULL until the first audio read */
    bool decoder_failed;
    bool read_wav_header;           /* true once pos < WAV_COVER_OFFSET is read */
    u32 next_offset;                /* PCM offset where the last read ended */
    int clock_floor_mhz;            /* the CPU clock it needs */
    u32 reads, read_us, max_read_us;
} VFile;

static VFile g_files[VFILE_MAX];
static SceUID g_lock = -1;
static SceUID g_cover_lock = -1;
static u32 g_vfd_gen;
static const IoFuncs *g_io;
static MetaCache *g_cache;
static bool g_cache_failed;

static struct {
    u64 path_hash;
    u32 file_size;
    u32 mtime;
    u32 offset, length;             /* the part of the FLAC it holds */
    u8 *data;
} g_ahead;

typedef struct {
    u64 path_hash;
    u32 file_size;
    u32 mtime;
    u32 pixel_len;
    u8 pixels[JPEG_THUMB_PIXEL_MAX];
    JpegThumbWork work;
} ThumbScratch;

/* Single active-track decoded 64x64 BMP thumbnail + decoder scratchpad.
 * Allocated lazily while browsing and freed once playback starts. */
static ThumbScratch *g_thumb;

/* ----------------------------------------------------------------- lock */

/* Kernel semaphores reject callers with a user k1, hence the k1 switch. */
static void lock(void)
{
    u32 k1 = k1_enter_kernel();
    sceKernelWaitSema(g_lock, 1, NULL);
    k1_restore(k1);
}

static void unlock(void)
{
    u32 k1 = k1_enter_kernel();
    sceKernelSignalSema(g_lock, 1);
    k1_restore(k1);
}

/* Separate semaphore for g_ahead and g_thumb so cover Memory Stick I/O and
 * thumbnail decoding never stall metadata/title lookups on g_lock.
 * Lock order (never inverted): g_lock -> g_cover_lock. */
static void cover_lock(void)
{
    u32 k1 = k1_enter_kernel();
    sceKernelWaitSema(g_cover_lock, 1, NULL);
    k1_restore(k1);
}

static void cover_unlock(void)
{
    u32 k1 = k1_enter_kernel();
    sceKernelSignalSema(g_cover_lock, 1);
    k1_restore(k1);
}

/* Caller holds the lock. */
static VFile *find(SceUID fd)
{
    for (int i = 0; i < VFILE_MAX; i++)
        if (g_files[i].fd == fd)
            return &g_files[i];
    return NULL;
}

/* Caller holds the lock. */
static SceUID next_vfd(int slot_idx)
{
    g_vfd_gen++;
    return (SceUID)(VFD_BASE | ((g_vfd_gen & 0xFFFFu) << 4) | (u32)(slot_idx & 0x0F));
}

/* ----------------------------------------------------------- stat helpers */

static void dt_from_sce(MetaDateTime *dst, const ScePspDateTime *src)
{
    dst->year = src->year;
    dst->month = (uint8_t)src->month;
    dst->day = (uint8_t)src->day;
    dst->hour = (uint8_t)src->hour;
    dst->minute = (uint8_t)src->minute;
    dst->second = (uint8_t)src->second;
}

static void dt_to_sce(ScePspDateTime *dst, const MetaDateTime *src)
{
    memset(dst, 0, sizeof(*dst));
    dst->year = src->year;
    dst->month = src->month;
    dst->day = src->day;
    dst->hour = src->hour;
    dst->minute = src->minute;
    dst->second = src->second;
}

static void meta_stat_from_sce(MetaFileStat *dst, const SceIoStat *src)
{
    dst->mode = src->st_mode;
    dst->attr = src->st_attr;
    dt_from_sce(&dst->ctime, &src->sce_st_ctime);
    dt_from_sce(&dst->atime, &src->sce_st_atime);
    dt_from_sce(&dst->mtime, &src->sce_st_mtime);
    dst->valid = 1;
}

static void meta_stat_to_sce(SceIoStat *dst, const MetaFileStat *src, u32 file_size)
{
    memset(dst, 0, sizeof(*dst));
    dst->st_mode = src->mode;
    dst->st_attr = src->attr;
    dst->st_size = file_size;
    dt_to_sce(&dst->sce_st_ctime, &src->ctime);
    dt_to_sce(&dst->sce_st_atime, &src->atime);
    dt_to_sce(&dst->sce_st_mtime, &src->mtime);
}

/* --------------------------------------------------------------- probing */

/* FlacReadFn over a kernel fd. Requires k1 = 0. */
static int read_at(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    const FdReader *r = ctx;
    if (r->io->lseek(r->fd, offset, PSP_SEEK_SET) != (SceOff)offset)
        return -1;
    u32 done = 0;
    while (done < len) {
        int n = r->io->read(r->fd, (u8 *)buf + done, len - done);
        if (n <= 0)
            break;
        done += n;
    }
    return (int)done;
}

/* Caller holds the lock, k1 = 0. */
static MetaCache *cache_get(void)
{
    if (!g_cache && !g_cache_failed) {
        g_cache = mem_alloc(sizeof(*g_cache));
        if (g_cache)
            meta_cache_init(g_cache);
        else
            g_cache_failed = true;
    }
    return g_cache;
}

/* Requires k1 = 0. */
static int probe_stream(FlacReadFn read, void *ctx, const char *path,
                        FlacStreamInfo *info, WavLayout *layout)
{
    FlacStatus fs = flac_read_streaminfo(read, ctx, info);
    if (fs != FLAC_OK) {
        LOG_D("not a FLAC (%d): %s", fs, path);
        return -1;
    }
    WavStatus ws = wav_layout_for(info, layout);
    if (ws != WAV_OK) {
        LOG_D("unsupported (%d): %u Hz, %u ch: %s", ws, (unsigned)info->sample_rate,
              (unsigned)info->channels, path);
        return -1;
    }
    return 0;
}

/* Requires k1 = 0. */
static int probe_fd(SceUID fd, const char *path, FlacStreamInfo *info, WavLayout *layout)
{
    FdReader reader = { g_io, fd };
    return probe_stream(read_at, &reader, path, info, layout);
}

static int probe_stat_impl(const char *flac_path, u32 file_size, u32 mtime,
                           const MetaFileStat *stat, WavLayout *layout,
                           FlacStreamInfo *info)
{
    u32 k1 = k1_enter_kernel();
    u64 hash = meta_cache_hash_path(flac_path);

    if (file_size > 0) {
        FlacStreamInfo cached;
        lock();
        MetaState st = meta_cache_get_probe(cache_get(), hash, file_size, mtime, &cached);
        unlock();
        if (st == META_UNSUPPORTED) {
            k1_restore(k1);
            return -1;
        }
        if (st == META_PROBE_OK || st == META_FULL_OK) {
            if (wav_layout_for(&cached, layout) == WAV_OK) {
                if (stat && stat->valid) {
                    lock();
                    meta_cache_put_probe_stat(cache_get(), hash, file_size, mtime,
                                              true, &cached, stat);
                    unlock();
                }
                if (info)
                    *info = cached;
                k1_restore(k1);
                return 0;
            }
        }
    }

    int ret = -1;
    FlacStreamInfo own;
    u32 size = file_size;
    SceUID fd = g_io->open(flac_path, PSP_O_RDONLY, 0);
    if (fd >= 0) {
        ret = probe_fd(fd, flac_path, &own, layout);
        if (size == 0) {
            SceOff raw = g_io->lseek(fd, 0, PSP_SEEK_END);
            if (raw > 0 && raw <= 0xFFFFFFFFLL)
                size = (u32)raw;
        }
        g_io->close(fd);
        if (size > 0) {
            lock();
            meta_cache_put_probe_stat(cache_get(), hash, size, mtime,
                                      ret == 0, &own, stat);
            unlock();
            cover_lock();
            if (g_ahead.path_hash == hash)
                g_ahead.path_hash = 0;
            if (g_thumb && g_thumb->path_hash == hash)
                g_thumb->path_hash = 0;
            cover_unlock();
        }
        if (ret == 0 && info)
            *info = own;
    }
    k1_restore(k1);
    return ret;
}

int vfile_probe_dirent(const char *flac_path, const SceIoStat *st,
                       WavLayout *layout, FlacStreamInfo *info)
{
    u32 size = (st->st_size > 0 && st->st_size <= 0xFFFFFFFFLL) ? (u32)st->st_size : 0;
    u32 mtime = meta_cache_pack_time(st->sce_st_mtime.year,
                                     (uint8_t)st->sce_st_mtime.month,
                                     (uint8_t)st->sce_st_mtime.day,
                                     (uint8_t)st->sce_st_mtime.hour,
                                     (uint8_t)st->sce_st_mtime.minute,
                                     (uint8_t)st->sce_st_mtime.second);
    MetaFileStat ms;
    meta_stat_from_sce(&ms, st);
    return probe_stat_impl(flac_path, size, mtime, &ms, layout, info);
}

bool vfile_cached_stat(const char *flac_path, SceIoStat *stat_out)
{
    u32 k1 = k1_enter_kernel();
    u64 hash = meta_cache_hash_path(flac_path);
    FlacStreamInfo info;
    MetaFileStat ms;
    WavLayout layout;
    bool hit = false;

    lock();
    MetaState st = meta_cache_lookup_by_hash(cache_get(), hash, NULL, &info, &ms);
    unlock();

    if ((st == META_PROBE_OK || st == META_FULL_OK) && ms.valid &&
        wav_layout_for(&info, &layout) == WAV_OK) {
        meta_stat_to_sce(stat_out, &ms, layout.file_size);
        hit = true;
    }
    k1_restore(k1);
    return hit;
}

bool vfile_has_cached(const char *flac_path)
{
    u32 k1 = k1_enter_kernel();
    u64 hash = meta_cache_hash_path(flac_path);

    lock();
    MetaState st = meta_cache_lookup_by_hash(cache_get(), hash, NULL, NULL, NULL);
    unlock();

    k1_restore(k1);
    return st == META_PROBE_OK || st == META_FULL_OK;
}

/* ------------------------------------------------------------ open files */

int vfile_init(const IoFuncs *io)
{
    g_io = io;
    for (int i = 0; i < VFILE_MAX; i++) {
        g_files[i].fd = FD_FREE;
        g_files[i].real_fd = -1;
    }
    g_lock = sceKernelCreateSema("xmbflac_vfile", 0, 1, 1, NULL);
    if (g_lock < 0)
        return g_lock;
    g_cover_lock = sceKernelCreateSema("xmbflac_cover", 0, 1, 1, NULL);
    return g_cover_lock < 0 ? g_cover_lock : 0;
}

typedef struct {
    const IoFuncs *io;
    SceUID fd;
    u64 path_hash;
    u32 flac_size;
    u32 mtime;
    u8 head[OPEN_HEAD_SIZE];
    u32 head_len;
    bool head_loaded;
    u8 win[OPEN_WIN_SIZE];
    u32 win_off;
    u32 win_len;
} BufferedReader;

/* FlacReadFn backed by the warm g_ahead buffer when available, keeping the
 * first OPEN_HEAD_SIZE bytes pinned so STREAMINFO, PICTURE headers, and the
 * JPEG SOF share a single sequential Memory Stick read. */
static int buffered_read(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    BufferedReader *br = ctx;
    FdReader fr = { br->io, br->fd };
    if (!br->head_loaded) {
        int r = read_at(&fr, 0, br->head, sizeof(br->head));
        br->head_len = r > 0 ? (u32)r : 0;
        br->head_loaded = true;
    }

    u8 *out = buf;
    u32 done = 0;
    while (done < len) {
        u32 at = offset + done;
        u32 rem = len - done;
        if (at < OPEN_HEAD_SIZE) {
            if (at >= br->head_len)
                break;
            u32 n = br->head_len - at;
            if (n > rem)
                n = rem;
            memcpy(out + done, br->head + at, n);
            done += n;
            continue;
        }
        if (br->head_len < OPEN_HEAD_SIZE)
            break;
        if (br->win_len == 0 || at < br->win_off || at - br->win_off >= br->win_len) {
            bool copied = false;
            cover_lock();
            if (g_ahead.data && g_ahead.path_hash == br->path_hash &&
                g_ahead.file_size == br->flac_size &&
                g_ahead.mtime == br->mtime && at >= g_ahead.offset &&
                at - g_ahead.offset < g_ahead.length) {
                u32 off = at - g_ahead.offset;
                u32 n = g_ahead.length - off;
                if (n > sizeof(br->win))
                    n = sizeof(br->win);
                memcpy(br->win, g_ahead.data + off, n);
                br->win_off = at;
                br->win_len = n;
                copied = true;
            }
            cover_unlock();
            if (!copied) {
                int r = read_at(&fr, at, br->win, sizeof(br->win));
                br->win_off = at;
                br->win_len = r > 0 ? (u32)r : 0;
                if (br->win_len == 0)
                    break;
            }
        }
        u32 off = at - br->win_off;
        u32 n = br->win_len - off;
        if (n > rem)
            n = rem;
        memcpy(out + done, br->win + off, n);
        done += n;
    }
    return (int)done;
}

typedef struct {
    VFile *file;
    SceUID fd;
    const char *path;
    u64 path_hash;
    u32 flac_size;
} OpenJob;

/* Fills the virtual WAV headers and clock floor from decoded metadata. */
static void finish_open_headers(VFile *v, const FlacStreamInfo *info, const FlacTags *tags)
{
    wav_write_header(&v->layout, tags,
                     xmb_utf8_active() ? WAV_TEXT_UTF8 : WAV_TEXT_LATIN1, v->header);
    wav_write_data_header(&v->layout, v->data_header);
    v->clock_floor_mhz = cpu_clock_floor_for(info->sample_rate, info->channels);
}

/* On the extended stack, k1 = 0, lock NOT held: reads only the STREAMINFO,
 * tags, and cover header (a few KiB) so fast cold scrolling does not waste
 * Memory Stick bandwidth reading covers for tracks scrolled past. */
static int open_job(void *arg)
{
    OpenJob *job = arg;
    VFile *v = job->file;
    FlacStreamInfo info;
    BufferedReader br = {
        .io = g_io,
        .fd = job->fd,
        .path_hash = job->path_hash,
        .flac_size = job->flac_size,
        .mtime = 0,
    };

    if (probe_stream(buffered_read, &br, job->path, &info, &v->layout) != 0) {
        if (job->flac_size > 0) {
            lock();
            meta_cache_put_probe(cache_get(), job->path_hash, job->flac_size, 0, false, NULL);
            unlock();
        }
        return -1;
    }

    u8 window[OPEN_META_WIN_SIZE];
    FlacTags tags;
    FlacPicture picture;
    FlacStatus ms = flac_read_metadata(buffered_read, &br, &info, window, sizeof(window), &tags,
                                       &picture);
    if (ms != FLAC_OK)
        LOG_W("cannot read metadata (%d): %s", ms, job->path);
    finish_open_headers(v, &info, &tags);
    if (!cover_prepare(buffered_read, &br, &picture, WAV_COVER_SLOT, &v->cover) && picture.length)
        LOG_D("cover not usable (%u bytes): %s", (unsigned)picture.length, job->path);

    if (job->flac_size > 0) {
        lock();
        u32 stored_mtime = meta_cache_put_full(cache_get(), job->path_hash, job->flac_size, 0,
                                               &info, &v->cover, &tags);
        v->mtime = stored_mtime;
        unlock();
        cover_lock();
        if (g_ahead.path_hash == job->path_hash && g_ahead.file_size == job->flac_size)
            g_ahead.mtime = stored_mtime;
        cover_unlock();
    }

    LOG_I("open fd %08X: in %u Hz/%u ch -> out %u Hz/%u ch (floor %d MHz), %u s, \"%s\", "
          "cover %ux%u: %s",
          (unsigned)job->fd, (unsigned)info.sample_rate, (unsigned)info.channels,
          (unsigned)v->layout.sample_rate, (unsigned)v->layout.channels, v->clock_floor_mhz,
          (unsigned)(v->layout.frames / v->layout.sample_rate), tags.value[FLAC_TAG_TITLE],
          (unsigned)v->cover.width, (unsigned)v->cover.height, job->path);
    return 0;
}

SceUID vfile_open(const char *flac_path)
{
    u32 k1 = k1_enter_kernel();

    size_t path_len = strnlen(flac_path, PATH_MAX_LEN);
    if (path_len >= PATH_MAX_LEN) {
        k1_restore(k1);
        return SCE_ERROR_ERRNO_ENOENT;
    }

    u64 path_hash = meta_cache_hash_path(flac_path);
    SceUID ret = SCE_ERROR_ERRNO_EMFILE;

    lock();
    int idx = -1;
    VFile *v = NULL;
    for (int i = 0; i < VFILE_MAX; i++) {
        if (g_files[i].fd == FD_FREE) {
            idx = i;
            v = &g_files[i];
            break;
        }
    }
    if (v) {
        v->fd = FD_RESERVED;
        v->real_fd = -1;
        FlacStreamInfo cached_info;
        u32 cached_size = 0;
        u32 cached_mtime = 0;
        MetaCache *c = cache_get();
        if (c && meta_cache_get_full_by_hash(c, path_hash, &cached_size,
                                             &cached_mtime, &cached_info,
                                             &v->cover, &c->scratch_tags) &&
            wav_layout_for(&cached_info, &v->layout) == WAV_OK) {
            finish_open_headers(v, &cached_info, &c->scratch_tags);
            memcpy(v->path, flac_path, path_len + 1);
            v->path_hash = path_hash;
            v->flac_size = cached_size;
            v->mtime = cached_mtime;
            v->pos = 0;
            v->decoder = NULL;
            v->decoder_failed = false;
            v->read_wav_header = false;
            v->next_offset = 0;
            v->reads = v->read_us = v->max_read_us = 0;
            SceUID vfd = next_vfd(idx);
            v->fd = vfd;                /* publishes the lazy virtual slot */
            unlock();
            LOG_I("open vfd %08X (cached): in %u Hz/%u ch -> out %u Hz/%u ch (floor %d MHz), "
                  "%u s, cover %ux%u: %s",
                  (unsigned)vfd, (unsigned)cached_info.sample_rate,
                  (unsigned)cached_info.channels, (unsigned)v->layout.sample_rate,
                  (unsigned)v->layout.channels, v->clock_floor_mhz,
                  (unsigned)(v->layout.frames / v->layout.sample_rate),
                  (unsigned)v->cover.width, (unsigned)v->cover.height, flac_path);
            k1_restore(k1);
            return vfd;
        }
    }
    unlock();
    if (!v) {
        LOG_W("too many open files, refusing %s", flac_path);
        k1_restore(k1);
        return ret;
    }

    SceUID real_fd = g_io->open(flac_path, PSP_O_RDONLY, 0);
    if (real_fd < 0) {
        lock();
        v->fd = FD_FREE;
        unlock();
        k1_restore(k1);
        return real_fd;
    }

    SceOff raw_size = g_io->lseek(real_fd, 0, PSP_SEEK_END);
    u32 flac_size = (raw_size > 0 && raw_size <= 0xFFFFFFFFLL) ? (u32)raw_size : 0;
    v->real_fd = real_fd;
    v->reader = (FdReader){ g_io, real_fd };
    v->path_hash = path_hash;
    v->flac_size = flac_size;
    v->mtime = 0;
    memcpy(v->path, flac_path, path_len + 1);

    OpenJob job = { v, real_fd, flac_path, path_hash, flac_size };
    if (kstack_run(open_job, &job) != 0) {
        lock();
        v->real_fd = -1;
        v->fd = FD_FREE;
        unlock();
        g_io->close(real_fd);
        k1_restore(k1);
        return SCE_ERROR_ERRNO_ENOENT;
    }

    v->pos = 0;
    v->decoder = NULL;
    v->decoder_failed = false;
    v->read_wav_header = false;
    v->next_offset = 0;
    v->reads = v->read_us = v->max_read_us = 0;
    lock();
    SceUID vfd = next_vfd(idx);
    v->fd = vfd;                        /* publishes the slot */
    unlock();

    k1_restore(k1);
    return vfd;
}

bool vfile_owns(SceUID fd)
{
    if (fd < 0 || ((u32)fd & 0xFFF00000u) != VFD_BASE)
        return false;
    for (int i = 0; i < VFILE_MAX; i++)
        if (g_files[i].fd == fd)
            return true;
    return false;
}

/* Lock held, k1 = 0. Opens the backing FLAC file lazily on first real read. */
static bool ensure_backing_fd(VFile *v)
{
    if (v->real_fd >= 0)
        return true;
    SceUID fd = g_io->open(v->path, PSP_O_RDONLY, 0);
    if (fd < 0)
        return false;
    v->real_fd = fd;
    v->reader = (FdReader){ g_io, fd };
    return true;
}

typedef struct {
    VFile *file;
    u8 *dst;
    u32 offset;                     /* into the PCM data */
    u32 len;
} PcmJob;

/*
 * Sets the clock floor to the highest among the files being decoded. The XMB
 * reads every file it lists once: until the second read, a file does not take
 * the clock above the XMB's own, as each change is slow. k1 = 0, lock held.
 */
static void update_clock_floor(void)
{
    int floor = 0;
    for (int i = 0; i < VFILE_MAX; i++) {
        const VFile *v = &g_files[i];
        if (!v->decoder)
            continue;
        int mhz = v->clock_floor_mhz;
        if (v->reads == 0 && mhz > CPU_CLOCK_XMB_MHZ)
            mhz = CPU_CLOCK_XMB_MHZ;
        if (mhz > floor)
            floor = mhz;
    }
    if (floor > 0)
        cpu_clock_hold(floor);
    else
        cpu_clock_release();            /* playback is over */
}

/* Releases the cover read-ahead and thumbnail buffers once playback begins.
 * Safe to call under g_lock (respects g_lock -> g_cover_lock order), k1 = 0. */
static void read_ahead_free(void)
{
    cover_lock();
    if (g_ahead.data) {
        mem_free(g_ahead.data);
        g_ahead.data = NULL;
        g_ahead.path_hash = 0;
        g_ahead.file_size = 0;
        g_ahead.mtime = 0;
        g_ahead.offset = 0;
        g_ahead.length = 0;
    }
    if (g_thumb) {
        mem_free(g_thumb);
        g_thumb = NULL;
    }
    cover_unlock();
}

/* On the extended stack, k1 = 0, lock held. */
static int pcm_job(void *arg)
{
    PcmJob *job = arg;
    VFile *v = job->file;

    if (!v->decoder && !v->decoder_failed) {
        read_ahead_free();
        if (ensure_backing_fd(v)) {
            SceOff size = g_io->lseek(v->real_fd, 0, PSP_SEEK_END);
            if (size > 0 && size <= 0xFFFFFFFFLL) {
                v->flac_size = (u32)size;
                v->decoder = flac_decoder_open(read_at, &v->reader, (u32)size);
            }
        }
        if (!v->decoder) {
            v->decoder_failed = true;
            LOG_E("cannot open decoder for vfd %08X, playing silence", (unsigned)v->fd);
        }
    }
    /* The floor only changes at the first two reads, and stays until the
     * decoder closes. */
    if (v->decoder && v->reads <= 1)
        update_clock_floor();
    if (v->decoder)
        flac_decoder_read_pcm(v->decoder, job->offset, job->dst, job->len);
    else
        memset(job->dst, 0, job->len);
    return 0;
}

static void read_pcm(VFile *v, u8 *dst, u32 offset, u32 len)
{
    u32 start = sceKernelGetSystemTimeLow();
    PcmJob job = { v, dst, offset, len };
    if (kstack_run(pcm_job, &job) < 0)
        memset(dst, 0, len);
    u32 us = sceKernelGetSystemTimeLow() - start;
    bool sequential = offset == v->next_offset;
    v->next_offset = offset + len;

    v->reads++;
    v->read_us += us;
    if (us > v->max_read_us)
        v->max_read_us = us;
    if (sequential && us > SLOW_READ_US)
        LOG_W("slow read: %u ms for %u bytes at %u s, CPU at %d MHz", (unsigned)(us / 1000),
              (unsigned)len,
              (unsigned)(offset / (v->layout.sample_rate * v->layout.channels * 2)),
              cpu_clock_mhz());
}

/* ------------------------------------------------------------ cover read */

/*
 * The XMB reads the cover slot 8 KiB at a time, each read a seek and an
 * unaligned read on the Memory Stick. One aligned 64 KiB read ahead serves
 * eight of them. A single buffer is enough: the XMB loads one cover at a
 * time, and the lock is held. It stays warm across the XMB's repeated opens
 * of the same track (validated by path hash, size, and mtime) and is freed
 * when PCM playback starts.
 */
/* The XMB reads the first 16 KiB of every file it lists: keep that read
 * off the JPEG, so listing reads nothing from the FLAC for it. */
_Static_assert(WAV_COVER_OFFSET + COVER_LEAD == 0x4000, "cover lead");

/* Snapshot of a VFile's cover metadata guarded by g_cover_lock so cover I/O
 * and thumbnail decoding run on kstack_run() without holding g_lock or placing
 * a 256-byte path buffer on the caller's small syscall kernel stack. */
typedef struct {
    u64 path_hash;
    u32 flac_size;
    u32 mtime;
    Cover cover;
    char path[PATH_MAX_LEN];
    SceUID tmp_fd;
} CoverReq;

static CoverReq g_cover_req;

typedef struct {
    CoverReq *req;
    u32 cpos;
    u8 *dst;
    u32 len;
} CoverJob;

/* FlacReadFn for the cover bytes, over the persistent g_ahead buffer.
 * g_cover_lock held (g_lock NOT held), k1 = 0. */
static int cover_read_ahead(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    CoverReq *req = ctx;
    u8 *out = buf;
    u32 done = 0;
    while (done < len) {
        u32 at = offset + done;
        bool hit = g_ahead.data &&
                   g_ahead.path_hash == req->path_hash &&
                   g_ahead.file_size == req->flac_size &&
                   g_ahead.mtime == req->mtime &&
                   at >= g_ahead.offset &&
                   at - g_ahead.offset < g_ahead.length;
        if (!hit) {
            if (req->tmp_fd < 0) {
                req->tmp_fd = g_io->open(req->path, PSP_O_RDONLY, 0);
                if (req->tmp_fd < 0)
                    break;
            }
            FdReader fr = { g_io, req->tmp_fd };
            if (!g_ahead.data && !(g_ahead.data = mem_alloc(READ_AHEAD_SIZE))) {
                int r = read_at(&fr, at, out + done, len - done);
                if (r > 0)
                    done += (u32)r;
                break;
            }
            u32 base = at & ~(READ_AHEAD_SIZE - 1);
            u32 want = READ_AHEAD_SIZE;
            if (base == 0 && req->cover.length > 0 &&
                req->cover.offset + req->cover.length <= READ_AHEAD_SIZE) {
                u32 end = req->cover.offset + req->cover.length;
                want = (end + 4095u) & ~4095u;
                if (want < 8192u)
                    want = 8192u;
                if (want > READ_AHEAD_SIZE)
                    want = READ_AHEAD_SIZE;
            }
            int r = read_at(&fr, base, g_ahead.data, want);
            g_ahead.path_hash = req->path_hash;
            g_ahead.file_size = req->flac_size;
            g_ahead.mtime = req->mtime;
            g_ahead.offset = base;
            g_ahead.length = r > 0 ? (u32)r : 0;
            if (at - base >= g_ahead.length)
                break;                  /* error or end of file */
        }
        u32 n = g_ahead.length - (at - g_ahead.offset);
        n = n < len - done ? n : len - done;
        memcpy(out + done, g_ahead.data + (at - g_ahead.offset), n);
        done += n;
    }
    return (int)done;
}

/* g_cover_lock held (g_lock NOT held), k1 = 0. Ensures g_thumb holds decoded
 * 64x64 BGR24 pixels for `req`. */
static const u8 *ensure_thumb_pixels(CoverReq *req, u32 *pixel_len_out)
{
    if (!g_thumb) {
        g_thumb = mem_alloc(sizeof(*g_thumb));
        if (!g_thumb) {
            *pixel_len_out = 0;
            return NULL;
        }
        g_thumb->path_hash = 0;
        g_thumb->file_size = 0;
        g_thumb->mtime = 0;
        g_thumb->pixel_len = 0;
    }
    if (g_thumb->path_hash != req->path_hash ||
        g_thumb->file_size != req->flac_size ||
        g_thumb->mtime != req->mtime) {
        u16 tw = 0, th = 0;
        u32 t0 = sceKernelGetSystemTimeLow();
        bool ok;
        /* Warm g_ahead first so <=64 KiB covers decode directly from RAM with
         * zero per-chunk copies or callbacks. */
        if (req->cover.offset + req->cover.length <= READ_AHEAD_SIZE) {
            u8 probe_b;
            cover_read_ahead(req, req->cover.offset, &probe_b, 1);
        }
        if (g_ahead.data &&
            g_ahead.path_hash == req->path_hash &&
            g_ahead.file_size == req->flac_size &&
            g_ahead.mtime == req->mtime &&
            req->cover.offset >= g_ahead.offset &&
            req->cover.offset - g_ahead.offset + req->cover.length <= g_ahead.length) {
            const u8 *src = g_ahead.data + (req->cover.offset - g_ahead.offset);
            ok = jpeg_thumb_decode_mem_bgr(src, req->cover.length,
                                           &g_thumb->work, g_thumb->pixels, &tw, &th);
        } else {
            ok = jpeg_thumb_decode_bgr(cover_read_ahead, req, req->cover.offset,
                                       req->cover.length, &g_thumb->work,
                                       g_thumb->pixels, &tw, &th);
        }
        u32 us = sceKernelGetSystemTimeLow() - t0;
        if (ok) {
            g_thumb->pixel_len = jpeg_thumb_pixel_bytes(tw, th);
            LOG_D("thumb %ux%u -> %ux%u (%u B) in %u us", (unsigned)req->cover.width,
                  (unsigned)req->cover.height, (unsigned)tw, (unsigned)th,
                  (unsigned)g_thumb->pixel_len, (unsigned)us);
        } else {
            jpeg_thumb_dims(req->cover.width, req->cover.height, &tw, &th);
            g_thumb->pixel_len = jpeg_thumb_pixel_bytes(tw, th);
            memset(g_thumb->pixels, 0, g_thumb->pixel_len);
            LOG_W("thumb decode failed for %s (%u us)", req->path, (unsigned)us);
        }
        g_thumb->path_hash = req->path_hash;
        g_thumb->file_size = req->flac_size;
        g_thumb->mtime = req->mtime;
    }
    *pixel_len_out = g_thumb->pixel_len;
    return g_thumb->pixels;
}

/* On the extended stack, g_cover_lock held (g_lock NOT required), k1 = 0. */
static int cover_slot_job(void *arg)
{
    CoverJob *job = arg;
    CoverReq *req = job->req;
    if (req->cover.fast_thumb) {
        u32 plen = 0;
        const u8 *pix = ensure_thumb_pixels(req, &plen);
        cover_read_bmp(&req->cover, job->cpos, job->dst, job->len, pix, plen);
    } else {
        cover_read(&req->cover, job->cpos, job->dst, job->len, cover_read_ahead, req);
    }
    if (req->tmp_fd >= 0) {
        g_io->close(req->tmp_fd);
        req->tmp_fd = -1;
    }
    return 0;
}

/* Copies `v`'s cover request into g_cover_req (caller holds both g_lock and
 * g_cover_lock). */
static void cover_req_fill(const VFile *v)
{
    g_cover_req.path_hash = v->path_hash;
    g_cover_req.flac_size = v->flac_size;
    g_cover_req.mtime = v->mtime;
    g_cover_req.cover = v->cover;
    g_cover_req.tmp_fd = -1;
    memcpy(g_cover_req.path, v->path, sizeof(g_cover_req.path));
}

/* Lock held, k1 = 0. One region of the file (see wav.h) at a time. */
static u32 read_region(VFile *v, u32 pos, u8 *dst, u32 len, bool allow_decode)
{
    u32 n;
    if (pos < WAV_COVER_OFFSET) {
        v->read_wav_header = true;
        n = WAV_COVER_OFFSET - pos;
        n = n < len ? n : len;
        memcpy(dst, v->header + pos, n);
    } else if (pos < WAV_DATA_HEADER_OFFSET) {
        n = WAV_DATA_HEADER_OFFSET - pos;
        n = n < len ? n : len;
        u32 cpos = pos - WAV_COVER_OFFSET;
        if (v->cover.fast_thumb && v->read_wav_header) {
            /* The WAV parser reads from pos 0 and skips past the JUNK chunk. */
            memset(dst, 0, n);
        } else if (v->cover.fast_thumb && cpos + n <= JPEG_THUMB_BMP_HDR) {
            cover_read_bmp(&v->cover, cpos, dst, n, NULL, 0);
        } else if (!v->cover.fast_thumb && cpos + n <= COVER_LEAD) {
            cover_read(&v->cover, cpos, dst, n, NULL, NULL);
        } else {
            /* Fallback for rare reads spanning into the cover payload. */
            cover_lock();
            cover_req_fill(v);
            CoverJob job = { &g_cover_req, cpos, dst, n };
            if (kstack_run(cover_slot_job, &job) < 0)
                memset(dst, 0, n);
            cover_unlock();
        }
    } else if (pos < WAV_DATA_OFFSET) {
        n = WAV_DATA_OFFSET - pos;
        n = n < len ? n : len;
        memcpy(dst, v->data_header + (pos - WAV_DATA_HEADER_OFFSET), n);
    } else {
        n = len;
        if (allow_decode)
            read_pcm(v, dst, pos - WAV_DATA_OFFSET, n);
        else
            memset(dst, 0, n);
    }
    return n;
}

int vfile_read(SceUID fd, void *buf, u32 len)
{
    lock();
    VFile *v = find(fd);
    if (!v) {
        unlock();
        return SCE_KERNEL_ERROR_BADF;
    }

    u32 size = v->layout.file_size;
    u32 pos = v->pos;
    u32 total = pos < size ? size - pos : 0;
    if (total > len)
        total = len;

    /* Fast decoupled path for cover-slot reads (Open #2..#5): header-only reads
     * need neither lock nor kstack; payload reads copy into g_cover_req under
     * g_cover_lock, release g_lock immediately so metadata/title reads never
     * stall on covers, and decode on the 16 KiB extended kernel stack. */
    if (total > 0 && !v->read_wav_header &&
        pos >= WAV_COVER_OFFSET && pos + total <= WAV_DATA_HEADER_OFFSET) {
        u32 cpos = pos - WAV_COVER_OFFSET;
        if (v->cover.fast_thumb && cpos + total <= JPEG_THUMB_BMP_HDR) {
            Cover cov = v->cover;
            v->pos = pos + total;
            unlock();
            cover_read_bmp(&cov, cpos, buf, total, NULL, 0);
            return (int)total;
        }
        if (!v->cover.fast_thumb && cpos + total <= COVER_LEAD) {
            Cover cov = v->cover;
            v->pos = pos + total;
            unlock();
            cover_read(&cov, cpos, buf, total, NULL, NULL);
            return (int)total;
        }
        cover_lock();
        cover_req_fill(v);
        v->pos = pos + total;
        unlock();

        CoverJob job = { &g_cover_req, cpos, buf, total };
        u32 k1 = k1_enter_kernel();
        if (kstack_run(cover_slot_job, &job) < 0)
            memset(buf, 0, total);
        k1_restore(k1);
        cover_unlock();
        return (int)total;
    }

    bool allow_decode = (v->decoder != NULL) || (pos >= WAV_DATA_OFFSET);
    u32 k1 = k1_enter_kernel();
    u8 *out = buf;
    for (u32 done = 0; done < total;)
        done += read_region(v, pos + done, out + done, total - done, allow_decode);
    k1_restore(k1);
    v->pos = pos + total;

    unlock();
    return (int)total;
}

SceOff vfile_lseek(SceUID fd, SceOff offset, int whence)
{
    lock();
    VFile *v = find(fd);
    if (!v) {
        unlock();
        return (s32)SCE_KERNEL_ERROR_BADF;
    }

    SceOff base;
    switch (whence) {
    case PSP_SEEK_SET: base = 0; break;
    case PSP_SEEK_CUR: base = v->pos; break;
    case PSP_SEEK_END: base = v->layout.file_size; break;
    default: base = -1; break;
    }
    SceOff target = base + offset;
    SceOff ret;
    if (base < 0 || target < 0 || target > 0xFFFFFFFFLL) {
        ret = (s32)SCE_ERROR_ERRNO_EINVAL;
    } else {
        v->pos = (u32)target;
        ret = target;
    }

    unlock();
    return ret;
}

int vfile_close(SceUID fd)
{
    lock();
    VFile *v = find(fd);
    FlacDecoder *decoder = NULL;
    SceUID real_fd = -1;
    u32 reads = 0, read_us = 0, max_read_us = 0;
    if (v) {
        decoder = v->decoder;
        real_fd = v->real_fd;
        reads = v->reads;
        read_us = v->read_us;
        max_read_us = v->max_read_us;
        v->decoder = NULL;
        v->real_fd = -1;
        if (decoder) {
            u32 k1 = k1_enter_kernel();
            update_clock_floor();
            k1_restore(k1);
        }
        v->fd = FD_FREE;                /* freed before the slot can be reused */
    }
    unlock();
    if (!v)
        return SCE_KERNEL_ERROR_BADF;

    if (decoder) {
        FlacDecoderStats st;
        flac_decoder_stats(decoder, &st);
        LOG_D("close vfd %08X: %u reads, %u/%u ms avg/max, %u seeks, %u file reads",
              (unsigned)fd, (unsigned)reads, (unsigned)(reads ? read_us / reads / 1000 : 0),
              (unsigned)(max_read_us / 1000), (unsigned)st.seeks, (unsigned)st.io_reads);
        flac_decoder_close(decoder);
    } else {
        LOG_D("close vfd %08X", (unsigned)fd);
    }

    if (real_fd < 0)
        return 0;

    u32 k1 = k1_enter_kernel();
    int ret = g_io->close(real_fd);
    k1_restore(k1);
    return ret;
}
