/*
 * Shared pool layout (src/dsp/shared_mem.h) — RAM diet, 2026-11-11.
 *
 * The pool is now sized to exactly the FFT owner's footprint and the waterfall
 * sub-tenant starts where the FFT layout ends. Built twice by `make
 * test-shmem-layout`: once as the host (radix-2) layout and once with
 * -DUSE_CMSIS_DSP, which is what every firmware image compiles, so the
 * numbers the target actually links are pinned here, not only the host ones.
 *
 * Stage-295 (S-4): a claim while another owner holds the pool is refused, and
 * a release frees only the caller's own claim.
 */
#include <stdio.h>
#include <string.h>
#include "shared_mem.h"

static int fails;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg); fails++; } } while (0)

int main(void)
{
#ifdef USE_CMSIS_DSP
    const char *name = "cmsis";
    CHECK(SHMEM_NEED_FFT == 81920, "CMSIS FFT layout is 80 KB");
    CHECK(shared_mem_size() == 102400, "CMSIS pool is 100 KB (was 116 KB)");
#else
    const char *name = "radix2";
    CHECK(SHMEM_NEED_FFT == 98304, "radix-2 FFT layout is 96 KB");
    CHECK(shared_mem_size() == 118784, "radix-2 pool unchanged at 116 KB");
#endif
    /* The waterfall sits directly above the FFT layout, and ends at the top
     * of the pool: no slack, no overlap. */
    CHECK(SHMEM_FFT_WATERFALL_OFFSET == SHMEM_NEED_FFT, "waterfall starts at FFT layout end");
    CHECK(SHMEM_FFT_WATERFALL_OFFSET + SHMEM_FFT_WATERFALL_SIZE == shared_mem_size(),
          "waterfall ends at the top of the pool");
    CHECK(SHMEM_NEED_PERSISTENCE <= shared_mem_size(), "persistence fits");
    CHECK(SHMEM_NEED_SCREENSHOT > shared_mem_size(), "legacy screenshot still fails closed");

    /* Whole pool is addressable and zeroed on an owner change. */
    uint8_t *p = shared_mem_acquire(SHMEM_OWNER_FFT);
    CHECK(p != NULL, "a free pool is granted");
    memset(p, 0xA5, shared_mem_size());
    CHECK(shared_mem_get(SHMEM_OWNER_FFT) == p, "FFT owns the pool");

    /* Stage-295 (S-4): a second owner is refused while FFT holds the pool,
     * and the pool is not touched (it used to be zeroed under the FFT). */
    const uint32_t tr0 = shared_mem_transition_count();
    CHECK(shared_mem_acquire(SHMEM_OWNER_PERSISTENCE) == NULL,
          "a second owner gets NULL while FFT holds the pool");
    CHECK(shared_mem_refused_count() == 1u, "the refusal is counted");
    CHECK(shared_mem_owner() == SHMEM_OWNER_FFT, "FFT still owns the pool after the refusal");
    CHECK(p[0] == 0xA5 && p[shared_mem_size() - 1u] == 0xA5,
          "a refused claim leaves the owner's data in place");
    CHECK(shared_mem_transition_count() == tr0, "a refused claim is not a transition");
    CHECK(shared_mem_acquire(SHMEM_OWNER_FFT) == p && p[0] == 0xA5,
          "the owner's own re-claim keeps its data");

    /* A release by a non-owner leaves the owner in place. */
    shared_mem_release(SHMEM_OWNER_PERSISTENCE);
    CHECK(shared_mem_owner() == SHMEM_OWNER_FFT, "a release by a non-owner leaves FFT in place");
    CHECK(shared_mem_get(SHMEM_OWNER_FFT) == p, "FFT keeps the pool after a stray release");
    CHECK(shared_mem_bad_release_count() == 1u, "the stray release is counted");
    shared_mem_release(SHMEM_OWNER_NONE);
    CHECK(shared_mem_owner() == SHMEM_OWNER_FFT, "release(NONE) frees nothing");

    /* The owner's release frees it; the next owner gets a zeroed pool. */
    shared_mem_release(SHMEM_OWNER_FFT);
    CHECK(shared_mem_is_free(), "the owner's release frees the pool");
    p = shared_mem_acquire(SHMEM_OWNER_PERSISTENCE);
    CHECK(p != NULL && shared_mem_owner() == SHMEM_OWNER_PERSISTENCE,
          "persistence gets the pool once FFT released it");
    CHECK(p != NULL && p[0] == 0 && p[shared_mem_size() - 1u] == 0,
          "owner change zeroes the whole pool");
    CHECK(shared_mem_transition_count() == tr0 + 1u, "the new claim is one transition");
    CHECK(shared_mem_get(SHMEM_OWNER_FFT) == NULL, "FFT no longer reaches the pool");
    CHECK(shared_mem_acquire(SHMEM_OWNER_FFT) == NULL, "FFT is refused while persistence holds");

    /* Not owners. */
    CHECK(shared_mem_acquire(SHMEM_OWNER_NONE) == NULL, "NONE cannot claim");
    CHECK(shared_mem_acquire(SHMEM_OWNER_COUNT) == NULL, "an out-of-range owner cannot claim");
    shared_mem_release(SHMEM_OWNER_PERSISTENCE);
    CHECK(shared_mem_is_free(), "pool free at the end");

    if (fails) { printf("test_shmem_layout(%s): %d check(s) FAILED\n", name, fails); return 1; }
    printf("test_shmem_layout(%s): all checks passed (pool %lu B)\n", name,
           (unsigned long)shared_mem_size());
    return 0;
}
