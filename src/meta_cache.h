/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - in-RAM cache for FLAC STREAMINFO, tags, and cover geometry.
 * Pure code, no system calls and no Memory Stick writes.
 *
 * Keyed by a case-insensitive 64-bit FNV-1a hash of the path together with
 * the file's size and packed modification time (0 means mtime unknown).
 * Tag strings are packed into a fixed arena protected by an epoch counter:
 * when the arena wraps, older entries fall back to re-reading tags while
 * keeping their cached STREAMINFO valid.
 */
#ifndef XMBFLAC_META_CACHE_H
#define XMBFLAC_META_CACHE_H

#include <stdbool.h>
#include <stdint.h>

#include "cover.h"
#include "flac_meta.h"

#define META_CACHE_SETS       128
#define META_CACHE_WAYS       4
#define META_CACHE_ARENA_SIZE 32768
#define META_CACHE_TAG_NONE   0xFFFFu

typedef struct {
    uint16_t year;
    uint8_t month, day, hour, minute, second;
} MetaDateTime;

typedef struct {
    uint32_t mode;
    uint32_t attr;
    MetaDateTime ctime, atime, mtime;
    uint8_t valid;
} MetaFileStat;

typedef enum {
    META_EMPTY = 0,
    META_PROBE_OK = 1,
    META_FULL_OK = 2,
    META_UNSUPPORTED = 3,
} MetaState;

typedef struct {
    uint64_t path_hash;
    uint32_t file_size;
    uint32_t mtime;
    uint64_t total_samples;
    uint32_t sample_rate;
    uint32_t stream_offset;
    uint8_t channels;
    uint8_t bits_per_sample;
    uint8_t state;
    uint8_t lru;                    /* 0 = most recently used, 3 = oldest */
    Cover cover;
    MetaFileStat stat;
    uint16_t tag_off;
    uint16_t tag_len;
    uint32_t tag_epoch;
} MetaCacheSlot;

typedef struct {
    MetaCacheSlot slots[META_CACHE_SETS][META_CACHE_WAYS];
    uint8_t arena[META_CACHE_ARENA_SIZE];
    uint32_t arena_used;
    uint32_t arena_epoch;
    FlacTags scratch_tags;          /* avoids FlacTags on kernel syscall stacks */
} MetaCache;

void meta_cache_init(MetaCache *c);

/* Case-insensitive 64-bit FNV-1a hash of `path`; never returns 0. */
uint64_t meta_cache_hash_path(const char *path);

/* Packs a FAT modification time into a 32-bit key; 0 is reserved for unknown. */
uint32_t meta_cache_pack_time(uint16_t year, uint8_t month, uint8_t day,
                              uint8_t hour, uint8_t minute, uint8_t second);

/* Looks up STREAMINFO (or unsupported verdict). Returns META_EMPTY on miss. */
MetaState meta_cache_get_probe(MetaCache *c, uint64_t hash, uint32_t file_size,
                               uint32_t mtime, FlacStreamInfo *info_out);

/* Looks up an entry by path hash alone (for zero-syscall getstat/open).
 * Returns META_EMPTY on miss or META_UNSUPPORTED when known invalid. */
MetaState meta_cache_lookup_by_hash(MetaCache *c, uint64_t hash,
                                    uint32_t *file_size_out,
                                    FlacStreamInfo *info_out,
                                    MetaFileStat *stat_out);

/* Looks up full metadata by path hash alone (without calling lseek).
 * Returns false on miss or after the tag arena has wrapped past its epoch. */
bool meta_cache_get_full_by_hash(MetaCache *c, uint64_t hash,
                                 uint32_t *file_size_out,
                                 uint32_t *mtime_out,
                                 FlacStreamInfo *info_out,
                                 Cover *cover_out, FlacTags *tags_out);

/* Stores a probe result. Preserves an existing META_FULL_OK entry for the same
 * file size and compatible mtime, filling in mtime when it was 0. */
void meta_cache_put_probe(MetaCache *c, uint64_t hash, uint32_t file_size,
                          uint32_t mtime, bool supported,
                          const FlacStreamInfo *info);

/* Like meta_cache_put_probe(), also storing/preserving directory stat info. */
void meta_cache_put_probe_stat(MetaCache *c, uint64_t hash, uint32_t file_size,
                               uint32_t mtime, bool supported,
                               const FlacStreamInfo *info,
                               const MetaFileStat *stat);

/* Stores full metadata. Preserves an existing slot's mtime when called with
 * mtime == 0 for the same file size, and returns the stored mtime (0 on
 * invalid arguments or unknown mtime). */
uint32_t meta_cache_put_full(MetaCache *c, uint64_t hash, uint32_t file_size,
                             uint32_t mtime, const FlacStreamInfo *info,
                             const Cover *cover, const FlacTags *tags);

#endif /* XMBFLAC_META_CACHE_H */
