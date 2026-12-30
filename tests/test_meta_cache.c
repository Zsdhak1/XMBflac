/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * XMBflac - tests for meta_cache.c.
 */
#include <stdlib.h>

#include "meta_cache.h"
#include "test.h"

static FlacStreamInfo make_info(uint32_t rate, uint8_t ch, uint8_t bits, uint64_t samples)
{
    FlacStreamInfo info = { rate, ch, bits, samples, 0 };
    return info;
}

static void hashing_and_time(void)
{
    uint64_t h1 = meta_cache_hash_path("ms0:/MUSIC/Album/Track.FLAC");
    uint64_t h2 = meta_cache_hash_path("MS0:/music/album/track.flac");
    CHECK(h1 != 0);
    CHECK_EQ(h1, h2);
    CHECK(h1 != meta_cache_hash_path("ms0:/MUSIC/Album/Other.flac"));

    uint32_t t0 = meta_cache_pack_time(1980, 0, 0, 0, 0, 0);
    uint32_t t1 = meta_cache_pack_time(2026, 12, 30, 10, 20, 30);
    uint32_t t2 = meta_cache_pack_time(2026, 12, 30, 10, 20, 32);
    CHECK(t0 != 0);
    CHECK(t1 != 0);
    CHECK(t1 != t2);
}

static void probe_and_invalidation(void)
{
    MetaCache *c = malloc(sizeof(*c));
    CHECK(c != NULL);
    meta_cache_init(c);

    uint64_t h = meta_cache_hash_path("ms0:/MUSIC/a.flac");
    uint32_t mt1 = meta_cache_pack_time(2025, 1, 2, 3, 4, 5);
    uint32_t mt2 = meta_cache_pack_time(2025, 1, 2, 3, 4, 8);
    FlacStreamInfo in = make_info(96000, 2, 24, 1234567);
    FlacStreamInfo out = { 0 };

    CHECK_EQ(meta_cache_get_probe(c, h, 5000, mt1, &out), META_EMPTY);
    meta_cache_put_probe(c, h, 5000, mt1, true, &in);
    CHECK_EQ(meta_cache_get_probe(c, h, 5000, mt1, &out), META_PROBE_OK);
    CHECK_EQ(out.sample_rate, 96000);
    CHECK_EQ(out.bits_per_sample, 24);
    CHECK_EQ(out.total_samples, 1234567);
    CHECK_EQ(meta_cache_get_probe(c, h, 5000, 0, &out), META_PROBE_OK);

    /* Size or mtime change invalidates the entry. */
    CHECK_EQ(meta_cache_get_probe(c, h, 5001, mt1, &out), META_EMPTY);
    CHECK_EQ(meta_cache_get_probe(c, h, 5000, mt2, &out), META_EMPTY);

    /* Unsupported verdict is also cached. */
    uint64_t bad = meta_cache_hash_path("ms0:/MUSIC/bad.flac");
    meta_cache_put_probe(c, bad, 4096, mt1, false, NULL);
    CHECK_EQ(meta_cache_get_probe(c, bad, 4096, mt1, &out), META_UNSUPPORTED);
    CHECK_EQ(meta_cache_get_probe(c, bad, 4096, mt2, &out), META_EMPTY);

    free(c);
}

static void full_roundtrip_and_mtime_preserve(void)
{
    MetaCache *c = malloc(sizeof(*c));
    CHECK(c != NULL);
    meta_cache_init(c);

    uint64_t h = meta_cache_hash_path("ms0:/MUSIC/cjk.flac");
    uint32_t mt = meta_cache_pack_time(2026, 6, 15, 12, 30, 0);
    FlacStreamInfo in = make_info(44100, 2, 16, 441000);
    Cover cov = { 1234, 56789, 500, 500, 1 };
    FlacTags tags = { 0 };
    strcpy(tags.value[FLAC_TAG_TITLE], "\xE6\x99\xB4\xE5\xA4\xA9");
    strcpy(tags.value[FLAC_TAG_ARTIST], "\xE5\x91\xA8\xE6\x9D\xB0\xE4\xBC\xA6");
    memset(tags.value[FLAC_TAG_ALBUM], 'A', FLAC_TAG_MAX);
    tags.value[FLAC_TAG_ALBUM][FLAC_TAG_MAX] = '\0';
    strcpy(tags.value[FLAC_TAG_DATE], "2024");
    strcpy(tags.value[FLAC_TAG_GENRE], "Pop");

    /* Probe supplies real mtime; open supplies mtime == 0 and must preserve it. */
    meta_cache_put_probe(c, h, 99999, mt, true, &in);
    meta_cache_put_full(c, h, 99999, 0, &in, &cov, &tags);

    /* Re-probing the same file must not downgrade META_FULL_OK. */
    meta_cache_put_probe(c, h, 99999, mt, true, &in);

    FlacStreamInfo out_info;
    Cover out_cov;
    FlacTags out_tags;
    uint32_t out_size = 0, out_mtime = 0;
    CHECK_EQ(meta_cache_get_probe(c, h, 99999, mt, &out_info), META_FULL_OK);
    CHECK(meta_cache_get_full_by_hash(c, h, &out_size, &out_mtime, &out_info,
                                      &out_cov, &out_tags));
    CHECK_EQ(out_size, 99999);
    CHECK_EQ(out_mtime, mt);
    CHECK_EQ(out_cov.offset, 1234);
    CHECK_EQ(out_cov.length, 56789);
    CHECK_EQ(out_cov.width, 500);
    CHECK_STR(out_tags.value[FLAC_TAG_TITLE], "\xE6\x99\xB4\xE5\xA4\xA9");
    CHECK_STR(out_tags.value[FLAC_TAG_ARTIST], "\xE5\x91\xA8\xE6\x9D\xB0\xE4\xBC\xA6");
    CHECK_EQ(strlen(out_tags.value[FLAC_TAG_ALBUM]), FLAC_TAG_MAX);
    CHECK_STR(out_tags.value[FLAC_TAG_DATE], "2024");
    CHECK_STR(out_tags.value[FLAC_TAG_GENRE], "Pop");

    /* Empty tags require no arena bytes. */
    uint64_t h_empty = meta_cache_hash_path("ms0:/MUSIC/empty.flac");
    FlacTags empty = { 0 };
    uint32_t before = c->arena_used;
    meta_cache_put_full(c, h_empty, 1234, mt, &in, NULL, &empty);
    CHECK_EQ(c->arena_used, before);
    CHECK(meta_cache_get_full_by_hash(c, h_empty, &out_size, &out_mtime, &out_info,
                                      &out_cov, &out_tags));
    CHECK_EQ(out_cov.length, 0);
    CHECK_STR(out_tags.value[FLAC_TAG_TITLE], "");

    /* Reverse order: open with mtime == 0, then probe fills in mtime. */
    uint64_t h_rev = meta_cache_hash_path("ms0:/MUSIC/rev.flac");
    meta_cache_put_full(c, h_rev, 7777, 0, &in, &cov, &tags);
    meta_cache_put_probe(c, h_rev, 7777, mt, true, &in);
    CHECK(meta_cache_get_full_by_hash(c, h_rev, &out_size, &out_mtime, &out_info,
                                      &out_cov, &out_tags));
    CHECK_EQ(out_mtime, mt);
    CHECK_STR(out_tags.value[FLAC_TAG_TITLE], "\xE6\x99\xB4\xE5\xA4\xA9");

    free(c);
}

static void arena_wrap_epoch(void)
{
    MetaCache *c = malloc(sizeof(*c));
    CHECK(c != NULL);
    meta_cache_init(c);

    FlacStreamInfo in = make_info(48000, 2, 16, 480000);
    FlacTags big = { 0 };
    for (int t = 0; t < FLAC_TAG_COUNT; t++) {
        memset(big.value[t], 'a' + t, FLAC_TAG_MAX);
        big.value[t][FLAC_TAG_MAX] = '\0';
    }

    uint64_t h0 = 0x100;
    meta_cache_put_full(c, h0, 1000, 10, &in, NULL, &big);

    /* Fill past META_CACHE_ARENA_SIZE on distinct sets so h0 stays in its slot. */
    uint32_t entries = META_CACHE_ARENA_SIZE / (FLAC_TAG_COUNT * (FLAC_TAG_MAX + 1)) + 2;
    for (uint32_t i = 1; i <= entries; i++)
        meta_cache_put_full(c, 0x100 + i, 1000 + i, 10, &in, NULL, &big);

    FlacStreamInfo out_info;
    FlacTags out_tags;
    CHECK_EQ(meta_cache_get_probe(c, h0, 1000, 10, &out_info), META_FULL_OK);
    CHECK(!meta_cache_get_full_by_hash(c, h0, NULL, NULL, &out_info, NULL, &out_tags));
    CHECK(meta_cache_get_full_by_hash(c, 0x100 + entries, NULL, NULL,
                                      &out_info, NULL, &out_tags));
    CHECK_EQ(strlen(out_tags.value[FLAC_TAG_TITLE]), FLAC_TAG_MAX);

    free(c);
}

static void lru_eviction_in_set(void)
{
    MetaCache *c = malloc(sizeof(*c));
    CHECK(c != NULL);
    meta_cache_init(c);

    FlacStreamInfo in = make_info(44100, 2, 16, 1000);
    FlacStreamInfo out;
    /* All keys below land in set 0 (low 6 bits are 0). */
    uint64_t k[5];
    for (int i = 0; i < 5; i++)
        k[i] = (uint64_t)(i + 1) * META_CACHE_SETS;

    for (int i = 0; i < 4; i++)
        meta_cache_put_probe(c, k[i], 100 + (uint32_t)i, 1, true, &in);
    /* Touch k[0] so k[1] becomes the least recently used slot. */
    CHECK_EQ(meta_cache_get_probe(c, k[0], 100, 1, &out), META_PROBE_OK);

    meta_cache_put_probe(c, k[4], 104, 1, true, &in);
    CHECK_EQ(meta_cache_get_probe(c, k[0], 100, 1, &out), META_PROBE_OK);
    CHECK_EQ(meta_cache_get_probe(c, k[1], 101, 1, &out), META_EMPTY);
    CHECK_EQ(meta_cache_get_probe(c, k[2], 102, 1, &out), META_PROBE_OK);
    CHECK_EQ(meta_cache_get_probe(c, k[3], 103, 1, &out), META_PROBE_OK);
    CHECK_EQ(meta_cache_get_probe(c, k[4], 104, 1, &out), META_PROBE_OK);

    free(c);
}

static void stat_and_hash_lookup(void)
{
    MetaCache *c = malloc(sizeof(*c));
    CHECK(c != NULL);
    meta_cache_init(c);

    uint64_t h = meta_cache_hash_path("ms0:/MUSIC/stat_test.flac");
    uint32_t mt = meta_cache_pack_time(2026, 12, 30, 11, 45, 0);
    FlacStreamInfo in = make_info(44100, 2, 16, 441000);
    MetaFileStat ms = {
        .mode = 0x21FF,
        .attr = 0x20,
        .ctime = { 2026, 12, 1, 8, 0, 0 },
        .atime = { 2026, 12, 2, 9, 0, 0 },
        .mtime = { 2026, 12, 30, 11, 45, 0 },
        .valid = 1,
    };
    Cover cov = { 99, 21000, 300, 300, 1 };
    FlacTags tags = { 0 };
    strcpy(tags.value[FLAC_TAG_TITLE], "FastTitle");

    /* Store probe with stat, then upgrade to full; stat must be preserved. */
    meta_cache_put_probe_stat(c, h, 1234567, mt, true, &in, &ms);
    meta_cache_put_full(c, h, 1234567, 0, &in, &cov, &tags);

    uint32_t out_size = 0;
    FlacStreamInfo out_info = { 0 };
    MetaFileStat out_stat = { 0 };
    CHECK_EQ(meta_cache_lookup_by_hash(c, h, &out_size, &out_info, &out_stat), META_FULL_OK);
    CHECK_EQ(out_size, 1234567);
    CHECK_EQ(out_info.sample_rate, 44100);
    CHECK_EQ(out_stat.valid, 1);
    CHECK_EQ(out_stat.mode, 0x21FF);
    CHECK_EQ(out_stat.mtime.day, 30);

    /* Hash-only full lookup works without knowing file size first. */
    uint32_t out_mtime = 0;
    Cover out_cov = { 0 };
    FlacTags out_tags = { 0 };
    CHECK(meta_cache_get_full_by_hash(c, h, &out_size, &out_mtime, &out_info,
                                      &out_cov, &out_tags));
    CHECK_EQ(out_size, 1234567);
    CHECK_EQ(out_mtime, mt);
    CHECK_EQ(out_cov.offset, 99);
    CHECK_EQ(out_cov.length, 21000);
    CHECK_STR(out_tags.value[FLAC_TAG_TITLE], "FastTitle");

    /* Unsupported entry is returned as META_UNSUPPORTED and misses full lookup. */
    uint64_t bad = meta_cache_hash_path("ms0:/MUSIC/bad_hash.flac");
    meta_cache_put_probe_stat(c, bad, 4096, mt, false, NULL, &ms);
    CHECK_EQ(meta_cache_lookup_by_hash(c, bad, &out_size, &out_info, &out_stat), META_UNSUPPORTED);
    CHECK(!meta_cache_get_full_by_hash(c, bad, &out_size, NULL, &out_info,
                                       &out_cov, &out_tags));

    /* 200 distinct paths fit cleanly in the 128x4 cache without thrashing. */
    for (uint32_t i = 0; i < 200; i++) {
        uint64_t kh = 0x900000ULL + i * 2654435761ULL;
        meta_cache_put_probe_stat(c, kh, 10000 + i, mt, true, &in, &ms);
    }
    int hits = 0;
    for (uint32_t i = 0; i < 200; i++) {
        uint64_t kh = 0x900000ULL + i * 2654435761ULL;
        if (meta_cache_lookup_by_hash(c, kh, NULL, NULL, NULL) == META_PROBE_OK)
            hits++;
    }
    CHECK_EQ(hits, 200);

    free(c);
}

void test_meta_cache(void)
{
    hashing_and_time();
    probe_and_invalidation();
    full_roundtrip_and_mtime_preserve();
    arena_wrap_epoch();
    lru_eviction_in_set();
    stat_and_hash_lookup();
}
