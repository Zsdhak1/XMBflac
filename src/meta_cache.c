/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - in-RAM metadata cache (see meta_cache.h).
 */
#include <string.h>

#include "meta_cache.h"

#define FNV64_BASIS 0xCBF29CE484222325ULL
#define FNV64_PRIME 0x00000100000001B3ULL

void meta_cache_init(MetaCache *c)
{
    memset(c, 0, sizeof(*c));
    c->arena_epoch = 1;
}

uint64_t meta_cache_hash_path(const char *path)
{
    uint64_t h = FNV64_BASIS;
    for (const unsigned char *p = (const unsigned char *)path; *p; p++) {
        uint64_t b = *p;
        if (b >= 'A' && b <= 'Z')
            b += 'a' - 'A';
        h = (h ^ b) * FNV64_PRIME;
    }
    return h ? h : 1;
}

uint32_t meta_cache_pack_time(uint16_t year, uint8_t month, uint8_t day,
                              uint8_t hour, uint8_t minute, uint8_t second)
{
    uint32_t y = year >= 1980 ? (uint32_t)(year - 1980) : 0;
    uint32_t t = ((y & 0x7Fu) << 25) |
                 (((uint32_t)month & 0x0Fu) << 21) |
                 (((uint32_t)day & 0x1Fu) << 16) |
                 (((uint32_t)hour & 0x1Fu) << 11) |
                 (((uint32_t)minute & 0x3Fu) << 5) |
                 (((uint32_t)second >> 1) & 0x1Fu);
    return t ? t : 1;
}

static MetaCacheSlot *set_of(MetaCache *c, uint64_t hash)
{
    return c->slots[hash & (META_CACHE_SETS - 1)];
}

static void touch_lru(MetaCacheSlot *set, int idx)
{
    uint8_t prev = set[idx].lru;
    for (int i = 0; i < META_CACHE_WAYS; i++) {
        if (i != idx && set[i].lru < prev)
            set[i].lru++;
    }
    set[idx].lru = 0;
}

static int find_matching(MetaCacheSlot *set, uint64_t hash, uint32_t file_size,
                         uint32_t mtime)
{
    for (int i = 0; i < META_CACHE_WAYS; i++) {
        const MetaCacheSlot *s = &set[i];
        if (s->state != META_EMPTY && s->path_hash == hash &&
            s->file_size == file_size &&
            (mtime == 0 || s->mtime == mtime))
            return i;
    }
    return -1;
}

static int pick_slot(MetaCacheSlot *set, uint64_t hash)
{
    int victim = 0;
    for (int i = 0; i < META_CACHE_WAYS; i++) {
        if (set[i].state != META_EMPTY && set[i].path_hash == hash)
            return i;
    }
    for (int i = 0; i < META_CACHE_WAYS; i++) {
        if (set[i].state == META_EMPTY)
            return i;
        if (set[i].lru > set[victim].lru)
            victim = i;
    }
    return victim;
}

static void copy_info_out(const MetaCacheSlot *s, FlacStreamInfo *out)
{
    out->sample_rate = s->sample_rate;
    out->channels = s->channels;
    out->bits_per_sample = s->bits_per_sample;
    out->total_samples = s->total_samples;
    out->stream_offset = s->stream_offset;
}

static void copy_info_in(MetaCacheSlot *s, const FlacStreamInfo *in)
{
    s->sample_rate = in->sample_rate;
    s->channels = in->channels;
    s->bits_per_sample = in->bits_per_sample;
    s->total_samples = in->total_samples;
    s->stream_offset = in->stream_offset;
}

_Static_assert(FLAC_TAG_COUNT * (1 + FLAC_TAG_MAX) <= META_CACHE_ARENA_SIZE,
               "tag arena must fit at least one full FlacTags entry");

static void pack_tags(MetaCache *c, MetaCacheSlot *s, const FlacTags *tags)
{
    uint32_t lens[FLAC_TAG_COUNT];
    uint32_t need = 0;
    bool any = false;

    for (int t = 0; t < FLAC_TAG_COUNT; t++) {
        uint32_t n = tags ? (uint32_t)strnlen(tags->value[t], FLAC_TAG_MAX) : 0;
        lens[t] = n;
        need += 1 + n;
        if (n > 0)
            any = true;
    }

    if (!any) {
        s->tag_off = 0;
        s->tag_len = 0;
        s->tag_epoch = c->arena_epoch;
        return;
    }
    if (c->arena_used + need > META_CACHE_ARENA_SIZE) {
        c->arena_used = 0;
        c->arena_epoch++;
        if (c->arena_epoch == 0)
            c->arena_epoch = 1;
    }

    uint32_t off = c->arena_used;
    uint8_t *dst = c->arena + off;
    for (int t = 0; t < FLAC_TAG_COUNT; t++) {
        uint32_t n = lens[t];
        *dst++ = (uint8_t)n;
        if (n > 0) {
            memcpy(dst, tags->value[t], n);
            dst += n;
        }
    }
    c->arena_used = off + need;
    s->tag_off = (uint16_t)off;
    s->tag_len = (uint16_t)need;
    s->tag_epoch = c->arena_epoch;
}

static bool unpack_tags(const MetaCache *c, const MetaCacheSlot *s, FlacTags *out)
{
    memset(out, 0, sizeof(*out));
    if (s->tag_off == META_CACHE_TAG_NONE)
        return false;
    if (s->tag_len == 0)
        return true;
    if (s->tag_epoch != c->arena_epoch)
        return false;
    if (s->tag_len > META_CACHE_ARENA_SIZE ||
        (uint32_t)s->tag_off + s->tag_len > META_CACHE_ARENA_SIZE)
        return false;

    const uint8_t *src = c->arena + s->tag_off;
    uint32_t pos = 0;
    for (int t = 0; t < FLAC_TAG_COUNT; t++) {
        if (pos >= s->tag_len)
            return false;
        uint32_t n = src[pos++];
        if (n > FLAC_TAG_MAX || pos + n > s->tag_len)
            return false;
        if (n > 0)
            memcpy(out->value[t], src + pos, n);
        out->value[t][n] = '\0';
        pos += n;
    }
    return pos == s->tag_len;
}

MetaState meta_cache_get_probe(MetaCache *c, uint64_t hash, uint32_t file_size,
                               uint32_t mtime, FlacStreamInfo *info_out)
{
    if (!c || hash == 0 || file_size == 0)
        return META_EMPTY;
    MetaCacheSlot *set = set_of(c, hash);
    int idx = find_matching(set, hash, file_size, mtime);
    if (idx < 0)
        return META_EMPTY;
    touch_lru(set, idx);
    MetaCacheSlot *s = &set[idx];
    if (info_out && s->state != META_UNSUPPORTED)
        copy_info_out(s, info_out);
    return (MetaState)s->state;
}

MetaState meta_cache_lookup_by_hash(MetaCache *c, uint64_t hash,
                                    uint32_t *file_size_out,
                                    FlacStreamInfo *info_out,
                                    MetaFileStat *stat_out)
{
    if (!c || hash == 0)
        return META_EMPTY;
    MetaCacheSlot *set = set_of(c, hash);
    for (int i = 0; i < META_CACHE_WAYS; i++) {
        MetaCacheSlot *s = &set[i];
        if (s->state != META_EMPTY && s->path_hash == hash) {
            touch_lru(set, i);
            if (s->state == META_UNSUPPORTED)
                return META_UNSUPPORTED;
            if (file_size_out)
                *file_size_out = s->file_size;
            if (info_out)
                copy_info_out(s, info_out);
            if (stat_out)
                *stat_out = s->stat;
            return (MetaState)s->state;
        }
    }
    return META_EMPTY;
}

bool meta_cache_get_full_by_hash(MetaCache *c, uint64_t hash,
                                 uint32_t *file_size_out,
                                 uint32_t *mtime_out,
                                 FlacStreamInfo *info_out,
                                 Cover *cover_out, FlacTags *tags_out)
{
    if (!c || hash == 0)
        return false;
    MetaCacheSlot *set = set_of(c, hash);
    for (int i = 0; i < META_CACHE_WAYS; i++) {
        MetaCacheSlot *s = &set[i];
        if (s->state == META_FULL_OK && s->path_hash == hash) {
            if (!unpack_tags(c, s, tags_out))
                return false;
            touch_lru(set, i);
            if (file_size_out)
                *file_size_out = s->file_size;
            if (mtime_out)
                *mtime_out = s->mtime;
            if (info_out)
                copy_info_out(s, info_out);
            if (cover_out)
                *cover_out = s->cover;
            return true;
        }
    }
    return false;
}

void meta_cache_put_probe_stat(MetaCache *c, uint64_t hash, uint32_t file_size,
                               uint32_t mtime, bool supported,
                               const FlacStreamInfo *info,
                               const MetaFileStat *stat)
{
    if (!c || hash == 0 || file_size == 0)
        return;
    MetaCacheSlot *set = set_of(c, hash);
    int idx = pick_slot(set, hash);
    MetaCacheSlot *s = &set[idx];

    bool same = (s->state != META_EMPTY && s->path_hash == hash &&
                 s->file_size == file_size &&
                 (mtime == 0 || s->mtime == 0 || s->mtime == mtime));

    if (same && s->state == META_FULL_OK) {
        if (s->mtime == 0 && mtime != 0)
            s->mtime = mtime;
        if (stat && stat->valid)
            s->stat = *stat;
        touch_lru(set, idx);
        return;
    }

    MetaFileStat keep_stat = { 0 };
    if (same)
        keep_stat = s->stat;
    uint8_t prev_lru = s->state == META_EMPTY ? META_CACHE_WAYS - 1 : s->lru;
    memset(s, 0, sizeof(*s));
    s->path_hash = hash;
    s->file_size = file_size;
    s->mtime = mtime;
    s->lru = prev_lru;
    s->tag_off = META_CACHE_TAG_NONE;
    s->stat = (stat && stat->valid) ? *stat : keep_stat;
    if (supported && info) {
        s->state = META_PROBE_OK;
        copy_info_in(s, info);
    } else {
        s->state = META_UNSUPPORTED;
    }
    touch_lru(set, idx);
}

void meta_cache_put_probe(MetaCache *c, uint64_t hash, uint32_t file_size,
                          uint32_t mtime, bool supported,
                          const FlacStreamInfo *info)
{
    meta_cache_put_probe_stat(c, hash, file_size, mtime, supported, info, NULL);
}

uint32_t meta_cache_put_full(MetaCache *c, uint64_t hash, uint32_t file_size,
                             uint32_t mtime, const FlacStreamInfo *info,
                             const Cover *cover, const FlacTags *tags)
{
    if (!c || hash == 0 || file_size == 0 || !info)
        return 0;
    MetaCacheSlot *set = set_of(c, hash);
    int idx = pick_slot(set, hash);
    MetaCacheSlot *s = &set[idx];

    uint32_t keep_mtime = mtime;
    MetaFileStat keep_stat = { 0 };
    if (s->state != META_EMPTY && s->path_hash == hash && s->file_size == file_size) {
        if (keep_mtime == 0)
            keep_mtime = s->mtime;
        keep_stat = s->stat;
    }
    uint8_t prev_lru = s->state == META_EMPTY ? META_CACHE_WAYS - 1 : s->lru;

    memset(s, 0, sizeof(*s));
    s->path_hash = hash;
    s->file_size = file_size;
    s->mtime = keep_mtime;
    s->state = META_FULL_OK;
    s->lru = prev_lru;
    s->stat = keep_stat;
    copy_info_in(s, info);
    if (cover)
        s->cover = *cover;
    pack_tags(c, s, tags);
    touch_lru(set, idx);
    return keep_mtime;
}
