/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - virtual WAV files (see vfile.h).
 *
 * A fixed table of open files, guarded by one kernel semaphore. The XMB
 * keeps at most two fds open per track, plus short-lived ones while
 * listing, so VFILE_MAX leaves plenty of room.
 *
 * The decoder is created when playback first reads audio and freed on close.
 * What the XMB reads of each file it lists needs none. Decoding runs on
 * an extended kernel stack (kstack.h), with the lock held: the PSP has one
 * core, so serialising reads costs nothing, and the XMB's prefetch threads
 * share fds anyway.
 *
 * Opening also runs on the extended stack: it reads the tags and the
 * picture's headers, through a 4 KiB buffer, to build the header and the
 * cover slot. The XMB opens each track it lists about five times, so what
 * this finds out is kept in RAM (meta_cache.h), and a known file is not even
 * opened until the XMB reads its cover or its audio. The cover bytes are read
 * from the FLAC when the XMB reads the slot, 64 KiB at a time.
 */
#define LOG_TAG "vfile"

#include <pspkernel.h>
#include <pspiofilemgr.h>
#include <string.h>

#include "cover.h"
#include "cpu_clock.h"
#include "flac_decoder.h"
#include "flac_meta.h"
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

/* Opening reads the file through a buffer of this size. The window of the
 * metadata parser only copies from it. */
#define OPEN_BUFFER_SIZE 4096
#define META_WINDOW_SIZE 512
#define SECTOR_SIZE      512

/* The longest read the XMB does while listing. One of them is for the header of
 * the "data" chunk, just before the audio. Playback starts by reading 64 KiB
 * from the same place, so only the length tells them apart. */
#define LIST_READ_SIZE 0x4000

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
    bool failed;                    /* a read went wrong: not just the end of the file */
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
    u32 next_offset;                /* PCM offset where the last read ended */
    int clock_floor_mhz;            /* the CPU clock it needs */
    u32 reads, read_us, max_read_us;
} VFile;

static VFile g_files[VFILE_MAX];
static SceUID g_lock = -1;
static SceUID g_cover_lock = -1;
static u32 g_vfd_gen;
static const IoFuncs *g_io;
static MetaCache *g_cache;          /* see cache_get */

static struct {
    u64 path_hash;
    u32 file_size;
    u32 mtime;
    u32 offset, length;             /* the part of the FLAC it holds */
    u8 *data;
} g_ahead;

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

/* Separate semaphore for g_ahead so cover Memory Stick I/O never stalls
 * metadata/title lookups on g_lock.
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
    dst->valid = true;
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
    FdReader *r = ctx;
    if (r->io->lseek(r->fd, offset, PSP_SEEK_SET) != (SceOff)offset) {
        r->failed = true;
        return -1;
    }
    u32 done = 0;
    while (done < len) {
        int n = r->io->read(r->fd, (u8 *)buf + done, len - done);
        if (n < 0)
            r->failed = true;
        if (n <= 0)
            break;
        done += n;
    }
    return (int)done;
}

/* The layout of the virtual WAV; -1 if it is not a FLAC we can serve. */
static int layout_for(const char *path, const FlacStreamInfo *info, WavLayout *layout)
{
    WavStatus ws = wav_layout_for(info, layout);
    if (ws == WAV_OK)
        return 0;
    LOG_D("unsupported (%d): %u Hz, %u ch: %s", ws, (unsigned)info->sample_rate,
          (unsigned)info->channels, path);
    return -1;
}

/* Lock held, k1 = 0. The cache, made the first time; NULL if there is no memory. */
static MetaCache *cache_get(void)
{
    if (!g_cache) {
        g_cache = mem_alloc(sizeof(*g_cache));
        if (g_cache)
            memset(g_cache, 0, sizeof(*g_cache));
    }
    return g_cache;
}

/* k1 = 0. The STREAMINFO of a file, all zeros if it has none. False if it could
 * not be read, which says nothing of the file. */
static bool read_info(const char *path, FlacStreamInfo *info)
{
    memset(info, 0, sizeof(*info));
    SceUID fd = g_io->open(path, PSP_O_RDONLY, 0);
    if (fd < 0)
        return false;
    FdReader reader = { .io = g_io, .fd = fd };
    FlacStatus fs = flac_read_streaminfo(read_at, &reader, info);
    g_io->close(fd);
    if (fs != FLAC_OK) {
        LOG_D("not a FLAC (%d): %s", fs, path);
        memset(info, 0, sizeof(*info));
    }
    return !reader.failed;
}

/* As FAT does. */
static u32 pack_time(const ScePspDateTime *t)
{
    return (u32)(t->year - 1980) << 25 | (u32)t->month << 21 | (u32)t->day << 16 |
           (u32)t->hour << 11 | (u32)t->minute << 5 | (u32)t->second / 2;
}

int vfile_probe(const char *flac_path, const SceIoStat *stat, WavLayout *layout,
                FlacStreamInfo *info)
{
    u32 k1 = k1_enter_kernel();
    u64 hash = meta_cache_hash_path(flac_path);
    u32 file_size = (u32)stat->st_size, mtime = pack_time(&stat->sce_st_mtime);
    FlacStreamInfo own;
    if (!info)
        info = &own;

    lock();
    MetaCache *c = cache_get();
    MetaFile *known = c ? meta_cache_find(c, hash, file_size, mtime) : NULL;
    if (known) {
        *info = known->info;
        meta_stat_from_sce(&known->stat, stat);
    }
    unlock();

    if (!known && read_info(flac_path, info) && c) {
        lock();
        meta_stat_from_sce(&meta_cache_add(c, hash, file_size, mtime, info)->stat, stat);
        unlock();
        cover_lock();
        if (g_ahead.path_hash == hash)
            g_ahead.path_hash = 0;
        cover_unlock();
    }
    int ret = layout_for(flac_path, info, layout);
    k1_restore(k1);
    return ret;
}

bool vfile_cached_stat(const char *flac_path, SceIoStat *stat_out)
{
    u32 k1 = k1_enter_kernel();
    u64 hash = meta_cache_hash_path(flac_path);
    MetaFileStat file_stat = { .valid = false };
    FlacStreamInfo info;
    WavLayout layout;

    lock();
    MetaCache *c = cache_get();
    const MetaFile *known = c ? meta_cache_find_path(c, hash) : NULL;
    if (known) {
        info = known->info;
        file_stat = known->stat;
    }
    unlock();

    bool hit = file_stat.valid && wav_layout_for(&info, &layout) == WAV_OK;
    if (hit)
        meta_stat_to_sce(stat_out, &file_stat, layout.file_size);
    k1_restore(k1);
    return hit;
}

bool vfile_has_cached(const char *flac_path)
{
    u32 k1 = k1_enter_kernel();
    u64 hash = meta_cache_hash_path(flac_path);

    lock();
    MetaCache *c = cache_get();
    const MetaFile *known = c ? meta_cache_find_path(c, hash) : NULL;
    bool playable = known && known->info.sample_rate != 0;
    unlock();

    k1_restore(k1);
    return playable;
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
    FdReader file;
    u32 offset, len;                /* the part of the file in buf */
    u8 buf[OPEN_BUFFER_SIZE];
} BufferedReader;

/* FlacReadFn over a BufferedReader, for reads of up to its size less a sector:
 * opening does a dozen small ones, nearly all in the first few KiB. */
static int buffered_read(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    BufferedReader *r = ctx;
    if (offset < r->offset || offset + len > r->offset + r->len) {
        r->offset = offset & ~(SECTOR_SIZE - 1u);
        int n = read_at(&r->file, r->offset, r->buf, sizeof(r->buf));
        r->len = n > 0 ? (u32)n : 0;
    }
    u32 at = offset - r->offset;
    if (at >= r->len)
        return 0;
    u32 n = r->len - at < len ? r->len - at : len;
    memcpy(buf, r->buf + at, n);
    return (int)n;
}

/* What the headers and the cover slot are made of. */
typedef struct {
    FlacStreamInfo info;
    FlacTags tags;
    Cover cover;
} FlacMeta;

/* k1 = 0. Also fills in what `v` has to know of the file to read it later. */
static bool cached_meta(VFile *v, FlacMeta *meta)
{
    lock();
    MetaCache *c = cache_get();
    const MetaFile *known = c ? meta_cache_find_path(c, v->path_hash) : NULL;
    bool found = known && meta_cache_get_tags(c, known, &meta->tags);
    if (found) {
        meta->info = known->info;
        meta->cover = known->cover;
        v->flac_size = known->file_size;
        v->mtime = known->mtime;
    }
    unlock();
    return found;
}

/* On the extended stack, k1 = 0. Reads it from the file, which stays open, and
 * into the cache. */
static bool read_meta(VFile *v, FlacMeta *meta)
{
    v->real_fd = g_io->open(v->path, PSP_O_RDONLY, 0);
    if (v->real_fd < 0)
        return false;
    v->flac_size = (u32)g_io->lseek(v->real_fd, 0, PSP_SEEK_END);

    BufferedReader reader = { .file = { .io = g_io, .fd = v->real_fd } };
    FlacStatus fs = flac_read_streaminfo(buffered_read, &reader, &meta->info);
    if (fs != FLAC_OK) {
        LOG_D("not a FLAC (%d): %s", fs, v->path);
        return false;
    }
    u8 window[META_WINDOW_SIZE];
    FlacPicture picture;
    fs = flac_read_metadata(buffered_read, &reader, &meta->info, window, sizeof(window),
                            &meta->tags, &picture);
    if (fs != FLAC_OK)
        LOG_W("cannot read metadata (%d): %s", fs, v->path);
    if (!cover_prepare(buffered_read, &reader, &picture, WAV_COVER_SLOT, &meta->cover) &&
        picture.length)
        LOG_D("cover not usable (%u bytes): %s", (unsigned)picture.length, v->path);

    lock();
    MetaCache *c = cache_get();
    if (c && !reader.file.failed) {     /* else the next open tries again */
        const MetaFile *listed = meta_cache_find(c, v->path_hash, v->flac_size, 0);
        MetaFileStat file_stat = listed ? listed->stat : (MetaFileStat){ .valid = false };
        v->mtime = listed ? listed->mtime : 0;
        MetaFile *file = meta_cache_add(c, v->path_hash, v->flac_size, v->mtime, &meta->info);
        file->stat = file_stat;
        meta_cache_set_opened(c, file, &meta->cover, &meta->tags);
    }
    unlock();
    return true;
}

typedef struct {
    VFile *file;                    /* reserved, with its path set */
    SceUID fd;                      /* for the log */
} OpenJob;

/* On the extended stack, k1 = 0: layout, headers and cover of a reserved
 * slot. */
static int open_job(void *arg)
{
    const OpenJob *job = arg;
    VFile *v = job->file;
    FlacMeta meta;
    bool cached = cached_meta(v, &meta);
    if (!cached && !read_meta(v, &meta))
        return -1;
    if (layout_for(v->path, &meta.info, &v->layout) != 0)
        return -1;

    v->cover = meta.cover;
    wav_write_header(&v->layout, &meta.tags,
                     xmb_utf8_active() ? WAV_TEXT_UTF8 : WAV_TEXT_LATIN1, v->header);
    wav_write_data_header(&v->layout, v->data_header);
    v->clock_floor_mhz = cpu_clock_floor_for(meta.info.sample_rate, meta.info.channels);
    LOG_I("open vfd %08X%s: in %u Hz/%u ch -> out %u Hz/%u ch (floor %d MHz), %u s, \"%s\", "
          "cover %ux%u: %s",
          (unsigned)job->fd, cached ? " (cached)" : "", (unsigned)meta.info.sample_rate,
          (unsigned)meta.info.channels, (unsigned)v->layout.sample_rate,
          (unsigned)v->layout.channels, v->clock_floor_mhz,
          (unsigned)(v->layout.frames / v->layout.sample_rate), meta.tags.value[FLAC_TAG_TITLE],
          (unsigned)v->cover.width, (unsigned)v->cover.height, v->path);
    return 0;
}

SceUID vfile_open(const char *flac_path)
{
    size_t path_len = strnlen(flac_path, PATH_MAX_LEN);
    if (path_len >= PATH_MAX_LEN)
        return SCE_ERROR_ERRNO_ENOENT;

    lock();
    VFile *v = find(FD_FREE);
    SceUID fd = -1;
    if (v) {
        fd = next_vfd((int)(v - g_files));
        v->fd = FD_RESERVED;
    }
    unlock();
    if (!v) {
        LOG_W("too many open files, refusing %s", flac_path);
        return SCE_ERROR_ERRNO_EMFILE;
    }

    u32 k1 = k1_enter_kernel();
    memcpy(v->path, flac_path, path_len + 1);
    v->path_hash = meta_cache_hash_path(flac_path);
    v->real_fd = -1;
    OpenJob job = { v, fd };
    bool ok = kstack_run(open_job, &job) == 0;
    if (!ok && v->real_fd >= 0)
        g_io->close(v->real_fd);
    k1_restore(k1);

    v->reader = (FdReader){ .io = g_io, .fd = v->real_fd };
    v->pos = 0;
    v->decoder = NULL;
    v->decoder_failed = false;
    v->next_offset = 0;
    v->reads = v->read_us = v->max_read_us = 0;
    lock();
    v->fd = ok ? fd : FD_FREE;          /* publishes the slot */
    unlock();
    return ok ? fd : (SceUID)SCE_ERROR_ERRNO_ENOENT;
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
    v->reader = (FdReader){ .io = g_io, .fd = fd };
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

/* Releases the cover read-ahead buffer once playback begins.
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
 * runs on kstack_run() without holding g_lock or placing a 256-byte path
 * buffer on the caller's small syscall kernel stack. */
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
            FdReader fr = { .io = g_io, .fd = req->tmp_fd };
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

/* On the extended stack, g_cover_lock held (g_lock NOT required), k1 = 0. */
static int cover_slot_job(void *arg)
{
    CoverJob *job = arg;
    CoverReq *req = job->req;
    cover_read(&req->cover, job->cpos, job->dst, job->len, cover_read_ahead, req);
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
static u32 read_region(VFile *v, u32 pos, u8 *dst, u32 len)
{
    u32 n;
    if (pos < WAV_COVER_OFFSET) {
        n = WAV_COVER_OFFSET - pos;
        n = n < len ? n : len;
        memcpy(dst, v->header + pos, n);
    } else if (pos < WAV_DATA_HEADER_OFFSET) {
        n = WAV_DATA_HEADER_OFFSET - pos;
        n = n < len ? n : len;
        u32 cpos = pos - WAV_COVER_OFFSET;
        if (cpos + n <= COVER_LEAD) {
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
        read_pcm(v, dst, pos - WAV_DATA_OFFSET, n);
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

    /* Fast decoupled path for cover-slot reads: lead-only reads need neither
     * lock nor kstack; payload reads copy into g_cover_req under g_cover_lock,
     * release g_lock immediately so metadata/title reads never stall on cover
     * I/O, and run on the 16 KiB extended kernel stack. */
    if (total > 0 &&
        pos >= WAV_COVER_OFFSET && pos + total <= WAV_DATA_HEADER_OFFSET) {
        u32 cpos = pos - WAV_COVER_OFFSET;
        if (cpos + total <= COVER_LEAD) {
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

    u32 k1 = k1_enter_kernel();
    u8 *out = buf;
    u32 wanted = total;
    if (!v->decoder && len <= LIST_READ_SIZE && pos < WAV_DATA_OFFSET &&
        total > WAV_DATA_OFFSET - pos) {
        wanted = WAV_DATA_OFFSET - pos;     /* listing does not want the audio */
        memset(out + wanted, 0, total - wanted);
    }
    for (u32 done = 0; done < wanted;)
        done += read_region(v, pos + done, out + done, wanted - done);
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
