/*
 * OpenScope 2C53T — per-channel, per-range vertical calibration
 *
 * See scope_cal.h for provenance, tiers, and the source-scale contract.
 * This file is deliberately free of hardware and RTOS dependencies so it can
 * be exercised on the host — see tests/test_scope_cal.c.
 */

#include "scope_cal.h"
#include "../util/calpage.h"

#include <stdbool.h>
#include <stdio.h>

/*
 * mV per ADC count, bench unit #1, 2026-08-17.
 * Source: docs/experiments/2026-08-17-08-per-range-gain-ladders.md
 *
 * 0.0f means "this range produced no usable span at any drive amplitude" —
 * it is not a missing measurement, it is a measured refusal.
 *
 * WITHDRAWN 2026-08-18: the two values this table replaces, which lived as
 * bare constants in scope_ui.c's scope_cal_volts_per_count():
 *     range 2 -> 2.882 mV/count ("20mV/div", 347 codes per volt)
 *     range 8 -> 6.494 mV/count ("2V/div",   154 codes per volt)
 * Both are contradicted by the five-amplitude sweep: range 2 rails on both
 * channels and yields no span, and range 8 measures 279.05 (CH1) / 223.71
 * (CH2), a factor of 43 away. Kept here in writing rather than deleted,
 * because the failure mode — a plausible stable number nobody could tell was
 * wrong — is one this project has now hit four separate times.
 */
static const float mv_per_count[2][SCOPE_CAL_RANGE_COUNT] = {
    /*        r0     r1     r2     r3      r4      r5      r6      r7       r8       r9 */
    /* CH1 */ { 0.0f, 0.0f, 0.0f, 0.0f,  14.08f, 21.83f, 42.95f, 88.42f, 279.05f, 352.17f },
    /* CH2 */ { 0.0f, 0.0f, 0.0f, 0.0f,   9.49f, 20.96f, 41.71f, 83.79f, 223.71f, 425.00f },
};

/*
 * Confidence per range. Identical for both channels by construction: the
 * tier is a statement about how well the two channels AGREE, so it cannot
 * differ between them.
 *
 *   r0-r3  NONE         railed on both channels at every amplitude.
 *                       EXP-11 (2026-08-18) says more: 0/1/2 sit at 255 with
 *                       the input QUIET and after a centring pass, so they are
 *                       not sensitive rows being overdriven. Range 3 IS a
 *                       sensitive row (~5.6 mV/count, order of magnitude only)
 *                       and its defect is OFFSET, not gain — the injector hits
 *                       the bottom of its travel (DAC1 code 7, TMR13 code 3)
 *                       and still cannot pull the mean off 235-250, so the
 *                       waveform clips. Potentially fixable in firmware.
 *   r4     PROVISIONAL  channels differ by 48% (14.08 vs 9.49)
 *   r5     MEASURED     channels differ by 4.1%
 *   r6     MEASURED     channels differ by 2.9%
 *   r7     MEASURED     channels differ by 5.5%
 *   r8     PROVISIONAL  channels differ by 25%
 *   r9     PROVISIONAL  channels differ by 21%, and in the opposite direction
 *                       to r8 — CH2 reads HIGHER here and lower there, which
 *                       is not a fixed per-channel gain error and is the
 *                       clearest sign the sweep amplitudes were wrong for
 *                       these rows rather than the hardware being odd.
 */
static const scope_cal_tier_t tier_by_range[SCOPE_CAL_RANGE_COUNT] = {
    SCOPE_CAL_NONE,         /* 0 */
    SCOPE_CAL_NONE,         /* 1 */
    SCOPE_CAL_NONE,         /* 2 */
    SCOPE_CAL_NONE,         /* 3 */
    SCOPE_CAL_PROVISIONAL,  /* 4 */
    SCOPE_CAL_MEASURED,     /* 5 */
    SCOPE_CAL_MEASURED,     /* 6 */
    SCOPE_CAL_MEASURED,     /* 7 */
    SCOPE_CAL_PROVISIONAL,  /* 8 */
    SCOPE_CAL_PROVISIONAL,  /* 9 */
};

/* Channel 1/2 -> row 0/1, or -1 for anything else. Out-of-domain arguments
 * return "no calibration" rather than clamping into a neighbouring channel:
 * silently addressing the wrong channel is exactly how `fpga scope range
 * <n> 0` came to address both of them. */
static int channel_row(uint8_t ch)
{
    if (ch == 1u) return 0;
    if (ch == 2u) return 1;
    return -1;
}

/*
 * Per-unit gain from stock's calibration page (stage-341).
 *
 * The page at 0x08006000 is read ONCE, at the first gain or tier lookup, by a
 * plain memory read of the memory-mapped flash: no flash API, no copy, no
 * write (I-40). calpage_parse() validates it (signature, sentinel, at least
 * 30 of 60 clean offset pairs) and calpage_gain() gives g = (m - 28)/150 per
 * channel, or 0 when m is outside 148-216. Stock draws 25 g counts per
 * nominal 1-2-5 division (10 mV ... 10 V), so one count is
 * page_nominal_mv[r] / g millivolts. SCOPE_CAL_SOURCE_SCALE is NOT applied:
 * it corrects the ESP32 siggen that the compiled table was taken through,
 * not the factory calibration.
 *
 * Bench (stage-330, unit page m 183/183 against the Hantek bench of
 * decisions.md §170): ranges 4-7 within 0.6 % (CH1) and 2.7 % (CH2) of the
 * measured gain, ranges 0-9 within 2.5 % / 4.3 %.
 *
 * A channel whose g is 0 (page not valid, or its m outside the window) keeps
 * the compiled table and its tiers: a unit without a page behaves as before.
 *
 * On the host (tests) there is no flash at that address: the default page is
 * NULL and tests choose one with scope_cal_set_page().
 */
#if defined(__arm__)
#define SCOPE_CAL_PAGE_DEFAULT  ((const uint8_t *)0x08006000u)
#else
#define SCOPE_CAL_PAGE_DEFAULT  ((const uint8_t *)0)
#endif

/* Nominal mV per count at 25 counts per division: 1-2-5 V/div / 25. */
static const float page_nominal_mv[SCOPE_CAL_RANGE_COUNT] = {
    0.4f, 0.8f, 2.0f, 4.0f, 8.0f, 20.0f, 40.0f, 80.0f, 200.0f, 400.0f,
};

/*
 * Tiers on the page gain. MEASURED where the bench confirmed the page gain
 * within 3 % on BOTH channels (stage-330 step 5; stage-341 step 7 re-checks
 * on this firmware), PROVISIONAL elsewhere: ranges 0-3 saw only levels on
 * the screen, ranges 8-9 only +-5 to +-10 counts (decisions.md §170 limits).
 */
static const scope_cal_tier_t page_tier_by_range[SCOPE_CAL_RANGE_COUNT] = {
    SCOPE_CAL_PROVISIONAL,  /* 0 */
    SCOPE_CAL_PROVISIONAL,  /* 1 */
    SCOPE_CAL_PROVISIONAL,  /* 2 */
    SCOPE_CAL_PROVISIONAL,  /* 3 */
    SCOPE_CAL_MEASURED,     /* 4 */
    SCOPE_CAL_MEASURED,     /* 5 */
    SCOPE_CAL_MEASURED,     /* 6 */
    SCOPE_CAL_MEASURED,     /* 7 */
    SCOPE_CAL_PROVISIONAL,  /* 8 */
    SCOPE_CAL_PROVISIONAL,  /* 9 */
};

static const uint8_t *page_src = SCOPE_CAL_PAGE_DEFAULT;
static float page_g[2];                 /* 0.0f = this channel uses the table */
static uint8_t page_state;              /* 0 not read, 1 reading, 2 read */
static calpage_t page_parsed;           /* used only by the one reader (claim below) */

/*
 * Read the page once. Callers may be in different tasks; the first one to
 * claim the state parses it, and a caller that arrives during that parse
 * (microseconds, once per boot) gets the table for that one lookup rather
 * than waiting. page_g is written before the release store of state 2, so a
 * caller that sees 2 sees both gains.
 */
static void page_load(void)
{
    if (__atomic_load_n(&page_state, __ATOMIC_ACQUIRE) == 2u)
        return;
    uint8_t expect = 0u;
    if (!__atomic_compare_exchange_n(&page_state, &expect, 1u, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return;
    calpage_parse(page_src, (page_src != NULL) ? CALPAGE_LEN : 0u, &page_parsed);
    page_g[0] = calpage_gain(&page_parsed, 0u);
    page_g[1] = calpage_gain(&page_parsed, 1u);
    __atomic_store_n(&page_state, 2u, __ATOMIC_RELEASE);
}

/* g of a channel row once the page is read, else 0.0f (= the table). */
static float row_page_gain(int row)
{
    page_load();
    if (__atomic_load_n(&page_state, __ATOMIC_ACQUIRE) != 2u)
        return 0.0f;
    return page_g[row];
}

void scope_cal_set_page(const uint8_t *page)
{
    page_src = page;
    page_g[0] = 0.0f;
    page_g[1] = 0.0f;
    __atomic_store_n(&page_state, 0u, __ATOMIC_RELEASE);
}

scope_cal_gain_source_t scope_cal_gain_source(uint8_t ch)
{
    const int row = channel_row(ch);
    if (row < 0)
        return SCOPE_CAL_SRC_TABLE;
    return (row_page_gain(row) > 0.0f) ? SCOPE_CAL_SRC_PAGE : SCOPE_CAL_SRC_TABLE;
}

float scope_cal_mv_per_count(uint8_t ch, uint8_t range_idx)
{
    const int row = channel_row(ch);

    if (row < 0 || range_idx >= SCOPE_CAL_RANGE_COUNT)
        return 0.0f;

    const float g = row_page_gain(row);
    if (g > 0.0f)
        return page_nominal_mv[range_idx] / g;

    return mv_per_count[row][range_idx] * SCOPE_CAL_SOURCE_SCALE;
}

static scope_cal_probe_fn probe_src;

void scope_cal_set_probe_source(scope_cal_probe_fn fn)
{
    probe_src = fn;
}

float scope_cal_probe_factor(uint8_t ch)
{
    if (probe_src == NULL || channel_row(ch) < 0)
        return 1.0f;
    const float f = probe_src(ch);
    return (f > 0.0f) ? f : 1.0f;
}

float scope_cal_volts_per_count(uint8_t ch, uint8_t range_idx)
{
    return scope_cal_mv_per_count(ch, range_idx) / 1000.0f * scope_cal_probe_factor(ch);
}

scope_cal_tier_t scope_cal_get_tier(uint8_t ch, uint8_t range_idx)
{
    if (channel_row(ch) < 0 || range_idx >= SCOPE_CAL_RANGE_COUNT)
        return SCOPE_CAL_NONE;

    /* Page gain in force on this channel: its own tier table. */
    if (row_page_gain(channel_row(ch)) > 0.0f)
        return page_tier_by_range[range_idx];

    /* An entry with no gain cannot be anything but NONE, whatever the tier
     * table says. Keeping the two in sync is a maintenance hazard, so derive
     * the guard rather than trusting agreement. */
    if (mv_per_count[channel_row(ch)][range_idx] <= 0.0f)
        return SCOPE_CAL_NONE;

    return tier_by_range[range_idx];
}

float scope_cal_volts_per_div(uint8_t ch, uint8_t range_idx)
{
    return scope_cal_volts_per_count(ch, range_idx) * SCOPE_CAL_COUNTS_PER_DIV;
}

int scope_cal_true_scale_ok(uint8_t ch, uint8_t range_idx)
{
    /* Same gate the labels and badges use: a range has a volts meaning exactly
     * when its gain is > 0. Deriving it from the gain (not the tier table)
     * keeps the two from drifting apart, for the same reason
     * scope_cal_get_tier() does. */
    return scope_cal_volts_per_count(ch, range_idx) > 0.0f;
}

static void format_range_label(uint8_t ch, uint8_t range_idx, float v,
                               char *out, uint32_t n)
{
    if (out == NULL || n == 0u)
        return;

    if (v <= 0.0f) {
        /* No cal. The grid has no volts meaning on this range, and saying so
         * is the point — a nominal label here would be the defect this
         * module exists to remove. */
        snprintf(out, n, "--");
        return;
    }

    /* Provisional entries carry a leading '~' so the face of the instrument
     * distinguishes "measured" from "roughly". It costs one character and it
     * is the only place a user can see the difference. */
    const char *mark =
        (scope_cal_get_tier(ch, range_idx) == SCOPE_CAL_PROVISIONAL) ? "~" : "";

    if (v < 1.0f) {
        snprintf(out, n, "%s%umV", mark, (unsigned)(v * 1000.0f + 0.5f));
    } else {
        const unsigned centivolts = (unsigned)(v * 100.0f + 0.5f);
        snprintf(out, n, "%s%u.%02uV", mark, centivolts / 100u, centivolts % 100u);
    }
}

void scope_cal_range_label(uint8_t ch, uint8_t range_idx, char *out, uint32_t n)
{
    format_range_label(ch, range_idx, scope_cal_volts_per_div(ch, range_idx), out, n);
}

void scope_cal_range_label_bnc(uint8_t ch, uint8_t range_idx, char *out, uint32_t n)
{
    format_range_label(ch, range_idx,
                       scope_cal_mv_per_count(ch, range_idx) / 1000.0f * SCOPE_CAL_COUNTS_PER_DIV,
                       out, n);
}
