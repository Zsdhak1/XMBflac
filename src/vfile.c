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
 * this finds out is kept in RAM (meta_cache.h). The cover bytes themselves
 * are read from the FLAC when the XMB reads the slot, 64 KiB at a time.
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
#include "vfile.h"
#include "xmb_utf8.h"

#define VFILE_MAX   8
#define FD_FREE     (-1)
#define FD_RESERVED (-2)            /* being set up by vfile_open */

/* Opening reads the file through a buffer of this size. The window of the
 * metadata parser only copies from it. */
#define OPEN_BUFFER_SIZE 4096
#define META_WINDOW_SIZE 512
#define SECTOR_SIZE      512

/* The longest read the XMB does while listing. One of them is for the header of
 * the "data" chunk, just before the audio. Playback starts by reading 64 KiB
 * from the same place, so only the length tells them apart. */
#define LIST_READ_SIZE 0x4000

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
    volatile SceUID fd;             /* backing FLAC fd, or FD_FREE */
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
static const IoFuncs *g_io;
static MetaCache *g_cache;          /* see cache_get */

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

/* Caller holds the lock. */
static VFile *find(SceUID fd)
{
    for (int i = 0; i < VFILE_MAX; i++)
        if (g_files[i].fd == fd)
            return &g_files[i];
    return NULL;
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
    const MetaFile *known = c ? meta_cache_find(c, hash, file_size, mtime) : NULL;
    if (known)
        *info = known->info;
    unlock();

    if (!known && read_info(flac_path, info) && c) {
        lock();
        meta_cache_add(c, hash, file_size, mtime, info);
        unlock();
    }
    int ret = layout_for(flac_path, info, layout);
    k1_restore(k1);
    return ret;
}

/* ------------------------------------------------------------ open files */

int vfile_init(const IoFuncs *io)
{
    g_io = io;
    for (int i = 0; i < VFILE_MAX; i++)
        g_files[i].fd = FD_FREE;
    g_lock = sceKernelCreateSema("xmbflac_vfile", 0, 1, 1, NULL);
    return g_lock < 0 ? g_lock : 0;
}

typedef struct {
    VFile *file;
    SceUID fd;
    const char *path;
} OpenJob;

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

/* k1 = 0. */
static bool cached_meta(u64 hash, u32 file_size, FlacMeta *meta)
{
    lock();
    MetaCache *c = cache_get();
    const MetaFile *known = c ? meta_cache_find(c, hash, file_size, 0) : NULL;
    bool found = known && meta_cache_get_tags(c, known, &meta->tags);
    if (found) {
        meta->info = known->info;
        meta->cover = known->cover;
    }
    unlock();
    return found;
}

/* On the extended stack, k1 = 0. Reads it from the file, and into the cache. */
static bool read_meta(const OpenJob *job, u64 hash, u32 file_size, FlacMeta *meta)
{
    BufferedReader reader = { .file = { .io = g_io, .fd = job->fd } };
    FlacStatus fs = flac_read_streaminfo(buffered_read, &reader, &meta->info);
    if (fs != FLAC_OK) {
        LOG_D("not a FLAC (%d): %s", fs, job->path);
        return false;
    }
    u8 window[META_WINDOW_SIZE];
    FlacPicture picture;
    fs = flac_read_metadata(buffered_read, &reader, &meta->info, window, sizeof(window),
                            &meta->tags, &picture);
    if (fs != FLAC_OK)
        LOG_W("cannot read metadata (%d): %s", fs, job->path);
    if (!cover_prepare(buffered_read, &reader, &picture, WAV_COVER_SLOT, &meta->cover) &&
        picture.length)
        LOG_D("cover not usable (%u bytes): %s", (unsigned)picture.length, job->path);

    lock();
    MetaCache *c = cache_get();
    if (c && !reader.file.failed) {     /* else the next open tries again */
        const MetaFile *listed = meta_cache_find(c, hash, file_size, 0);
        MetaFile *file = meta_cache_add(c, hash, file_size, listed ? listed->mtime : 0,
                                        &meta->info);
        meta_cache_set_opened(c, file, &meta->cover, &meta->tags);
    }
    unlock();
    return true;
}

/* On the extended stack, k1 = 0: layout, headers and cover of a reserved
 * slot. */
static int open_job(void *arg)
{
    const OpenJob *job = arg;
    VFile *v = job->file;
    u64 hash = meta_cache_hash_path(job->path);
    u32 file_size = (u32)g_io->lseek(job->fd, 0, PSP_SEEK_END);
    FlacMeta meta;
    bool cached = cached_meta(hash, file_size, &meta);
    if (!cached && !read_meta(job, hash, file_size, &meta))
        return -1;
    if (layout_for(job->path, &meta.info, &v->layout) != 0)
        return -1;

    v->cover = meta.cover;
    wav_write_header(&v->layout, &meta.tags,
                     xmb_utf8_active() ? WAV_TEXT_UTF8 : WAV_TEXT_LATIN1, v->header);
    wav_write_data_header(&v->layout, v->data_header);
    v->clock_floor_mhz = cpu_clock_floor_for(meta.info.sample_rate, meta.info.channels);
    LOG_I("open fd %08X%s: in %u Hz/%u ch -> out %u Hz/%u ch (floor %d MHz), %u s, \"%s\", "
          "cover %ux%u: %s",
          (unsigned)job->fd, cached ? " (cached)" : "", (unsigned)meta.info.sample_rate,
          (unsigned)meta.info.channels, (unsigned)v->layout.sample_rate,
          (unsigned)v->layout.channels, v->clock_floor_mhz,
          (unsigned)(v->layout.frames / v->layout.sample_rate), meta.tags.value[FLAC_TAG_TITLE],
          (unsigned)v->cover.width, (unsigned)v->cover.height, job->path);
    return 0;
}

SceUID vfile_open(const char *flac_path)
{
    u32 k1 = k1_enter_kernel();

    SceUID fd = g_io->open(flac_path, PSP_O_RDONLY, 0);
    if (fd < 0)
        goto out;

    lock();
    VFile *v = find(FD_FREE);
    if (v)
        v->fd = FD_RESERVED;
    unlock();
    if (!v) {
        LOG_W("too many open files, refusing %s", flac_path);
        g_io->close(fd);
        fd = SCE_ERROR_ERRNO_EMFILE;
        goto out;
    }

    OpenJob job = { v, fd, flac_path };
    if (kstack_run(open_job, &job) != 0) {
        lock();
        v->fd = FD_FREE;
        unlock();
        g_io->close(fd);
        fd = SCE_ERROR_ERRNO_ENOENT;
        goto out;
    }

    v->pos = 0;
    v->reader = (FdReader){ .io = g_io, .fd = fd };
    v->decoder = NULL;
    v->decoder_failed = false;
    v->next_offset = 0;
    v->reads = v->read_us = v->max_read_us = 0;
    lock();
    v->fd = fd;                         /* publishes the slot */
    unlock();

out:
    k1_restore(k1);
    return fd;
}

bool vfile_owns(SceUID fd)
{
    if (fd < 0)
        return false;
    for (int i = 0; i < VFILE_MAX; i++)
        if (g_files[i].fd == fd)
            return true;
    return false;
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

/* On the extended stack, k1 = 0, lock held. */
static int pcm_job(void *arg)
{
    PcmJob *job = arg;
    VFile *v = job->file;

    if (!v->decoder && !v->decoder_failed) {
        SceOff size = g_io->lseek(v->fd, 0, PSP_SEEK_END);
        if (size > 0 && size <= 0xFFFFFFFFLL)
            v->decoder = flac_decoder_open(read_at, &v->reader, (u32)size);
        if (!v->decoder) {
            v->decoder_failed = true;
            LOG_E("cannot open decoder for fd %08X, playing silence", (unsigned)v->fd);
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
 * time, and the lock is held. It belongs to the file it holds data of and
 * is freed when that file is closed.
 */
#define READ_AHEAD_SIZE 0x10000

/* The XMB reads the first 16 KiB of every file it lists: keep that read
 * off the JPEG, so listing reads nothing from the FLAC for it. */
_Static_assert(WAV_COVER_OFFSET + COVER_LEAD == 0x4000, "cover lead");

static struct {
    const VFile *owner;
    u32 offset, length;             /* the part of the FLAC it holds */
    u8 *data;
} g_ahead;

/* FlacReadFn for the cover bytes, over g_ahead. Lock held, k1 = 0. */
static int read_ahead(void *ctx, uint32_t offset, void *buf, uint32_t len)
{
    VFile *v = ctx;
    if (!g_ahead.data && !(g_ahead.data = mem_alloc(READ_AHEAD_SIZE)))
        return read_at(&v->reader, offset, buf, len);

    u8 *out = buf;
    u32 done = 0;
    while (done < len) {
        u32 at = offset + done;
        if (g_ahead.owner != v || at < g_ahead.offset ||
            at - g_ahead.offset >= g_ahead.length) {
            u32 base = at & ~(u32)(READ_AHEAD_SIZE - 1);
            int r = read_at(&v->reader, base, g_ahead.data, READ_AHEAD_SIZE);
            g_ahead.owner = v;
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

/* Lock held. */
static void read_ahead_release(const VFile *v)
{
    if (g_ahead.owner != v)
        return;
    mem_free(g_ahead.data);
    g_ahead.data = NULL;
    g_ahead.owner = NULL;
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
        cover_read(&v->cover, pos - WAV_COVER_OFFSET, dst, n, read_ahead, v);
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
    u32 reads = 0, read_us = 0, max_read_us = 0;
    if (v) {
        decoder = v->decoder;
        reads = v->reads;
        read_us = v->read_us;
        max_read_us = v->max_read_us;
        v->decoder = NULL;
        if (decoder) {
            u32 k1 = k1_enter_kernel();
            update_clock_floor();
            k1_restore(k1);
        }
        read_ahead_release(v);
        v->fd = FD_FREE;                /* freed before the fd can be reused */
    }
    unlock();
    if (!v)
        return SCE_KERNEL_ERROR_BADF;

    if (decoder) {
        FlacDecoderStats st;
        flac_decoder_stats(decoder, &st);
        LOG_D("close fd %08X: %u reads, %u/%u ms avg/max, %u seeks, %u file reads",
              (unsigned)fd, (unsigned)reads, (unsigned)(reads ? read_us / reads / 1000 : 0),
              (unsigned)(max_read_us / 1000), (unsigned)st.seeks, (unsigned)st.io_reads);
        flac_decoder_close(decoder);
    } else {
        LOG_D("close fd %08X", (unsigned)fd);
    }

    u32 k1 = k1_enter_kernel();
    int ret = g_io->close(fd);
    k1_restore(k1);
    return ret;
}
