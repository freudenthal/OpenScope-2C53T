/*
 * Host tests for the stock calibration page decoder (src/util/calpage.c,
 * ported in stage-341 from deOliveira-R e425794b) and its hand-off to the
 * vertical scale (src/ui/scope_cal.c).
 *
 * The page is unit #1's archive page, read at run time from the path in
 * CALPAGE_UNIT1_PATH (set by the Makefile target; no fixture file is
 * compiled in). A missing or short file FAILS, it does not skip. The values
 * expected here are the ones tools/openscope_host/tests/test_calbackup.py
 * pins for decode_cal_page() (stage-330), so the host and firmware decoders
 * agree on the same bytes. Synthetic edits of the page prove the rules fire.
 */
#include "../src/util/calpage.h"
#include "../src/ui/scope_cal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef CALPAGE_UNIT1_PATH
#error "CALPAGE_UNIT1_PATH must name unit #1's archive page (see the Makefile target)"
#endif

static int failures = 0;
static uint8_t unit1[4096];

#define CHECK(cond, ...)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                       \
            printf(__VA_ARGS__);                                              \
            printf("\n");                                                     \
            failures++;                                                       \
        }                                                                     \
    } while (0)

static int load_unit1(void)
{
    FILE *f = fopen(CALPAGE_UNIT1_PATH, "rb");
    if (f == NULL) {
        printf("FAIL: cannot open %s\n", CALPAGE_UNIT1_PATH);
        return 0;
    }
    const size_t n = fread(unit1, 1, sizeof(unit1), f);
    fclose(f);
    if (n != sizeof(unit1)) {
        printf("FAIL: %s: %zu bytes, want 4096\n", CALPAGE_UNIT1_PATH, n);
        return 0;
    }
    return 1;
}

/* CRC32 (IEEE, zlib.crc32): the archive page must be the one the host test pins. */
static uint32_t crc32_of(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static uint16_t code_of(const calpage_t *p, uint8_t ch, uint8_t bank, uint8_t r, int pos)
{
    uint16_t c = 0xFFFFu;
    CHECK(calpage_dac_code(p, ch, bank, r, pos, &c),
          "ch%u b%u r%u pos %d: expected a code", ch + 1u, bank, r, pos);
    return c;
}

/* Write one endpoint into a page copy (ch 0/1, ep 0 base/1 upper). */
static void poke(uint8_t *page, uint8_t ch, uint8_t ep, uint8_t bank, uint8_t r, uint16_t v)
{
    const unsigned k = ep * 30u + bank * 10u + r;
    uint8_t *w = page + 0x38u + 4u * k + (ch ? 2u : 0u);
    w[0] = (uint8_t)v;
    w[1] = (uint8_t)(v >> 8);
}

/* ── unit #1: the values test_calbackup.py pins ─────────────────────── */

static void test_unit1_archive_page(void)
{
    CHECK(crc32_of(unit1, sizeof(unit1)) == 0x59E91404u, "archive CRC32 %08X",
          (unsigned)crc32_of(unit1, sizeof(unit1)));
    calpage_t p;
    calpage_parse(unit1, sizeof(unit1), &p);
    CHECK(p.status == CALPAGE_ST_OK, "unit1 status %d", (int)p.status);
    CHECK(p.signature == 0x55u && p.sentinel == 0x0CD9u, "sig %02X sentinel %04X",
          p.signature, p.sentinel);
    CHECK(p.m[0] == 184u && p.m[1] == 182u, "m %u/%u", p.m[0], p.m[1]);
    CHECK(p.trim[0] == -5 && p.trim[1] == 4, "trims %d/%d", p.trim[0], p.trim[1]);
    CHECK(p.n_clean_pairs == 60u && p.n_substituted == 0u && p.n_unusable == 0u,
          "clean %u subst %u unusable %u", p.n_clean_pairs, p.n_substituted, p.n_unusable);
    CHECK(p.raw[0][0][0][9] == 1628u && p.raw[0][1][0][9] == 3218u, "CH1 b0 r9 %u/%u",
          p.raw[0][0][0][9], p.raw[0][1][0][9]);

    static const uint16_t ch1[10] = { 2403, 2412, 2420, 2422, 2423, 2400, 2412, 2418, 2421, 2423 };
    static const uint16_t ch2[10] = { 2505, 2506, 2503, 2502, 2502, 2501, 2494, 2491, 2490, 2490 };
    for (uint8_t r = 0; r < 10u; r++) {
        CHECK(code_of(&p, 0, 0, r, 0) == ch1[r], "CH1 b0 r%u pos 0", r);
        CHECK(code_of(&p, 1, 0, r, 0) == ch2[r], "CH2 b0 r%u pos 0", r);
    }
    CHECK(code_of(&p, 0, 0, 9, -100) == 1628u && code_of(&p, 0, 0, 9, 100) == 3218u &&
          code_of(&p, 0, 0, 9, 250) == 3218u, "endpoints and clamp");
    CHECK(fabsf(calpage_gain(&p, 0) - 156.0f / 150.0f) < 1e-6f, "g1 = (184-28)/150");
    CHECK(fabsf(calpage_gain(&p, 1) - 154.0f / 150.0f) < 1e-6f, "g2 = (182-28)/150");
    CHECK(calpage_gain(&p, 2) == 0.0f, "bad channel");
}

static void test_bank_rule_and_pos(void)
{
    /* Stock 0x080089C2: tb >= 5 -> 0; tb == 4 or mask 3 -> 1; else 2. Same
     * cases as test_calbackup.py test_bank_rule. */
    CHECK(calpage_bank_select(0x10u, 3u) == 0u && calpage_bank_select(5u, 3u) == 0u &&
          calpage_bank_select(4u, 3u) == 1u && calpage_bank_select(3u, 3u) == 1u, "mask 3");
    CHECK(calpage_bank_select(0x10u, 1u) == 0u && calpage_bank_select(4u, 1u) == 1u &&
          calpage_bank_select(3u, 1u) == 2u && calpage_bank_select(0u, 1u) == 2u, "mask 1");
    CHECK(calpage_clamp_pos(150) == 100 && calpage_clamp_pos(-101) == -100 &&
          calpage_clamp_pos(-48) == -48, "clamp +-100");
    /* Truncation, not rounding (stock 0x08008A3C): 1980.8 -> 1980. */
    CHECK(calpage_stock_formula(1570u, 3150u, -48) == 1980u, "stock truncates");
}

/* ── synthetic corruptions of unit #1 ───────────────────────────────── */

static void test_outliers(void)
{
    uint8_t pg[CALPAGE_LEN];
    calpage_t p;

    /* CH2 upper bank 2 r0 +100 (test_calbackup.py): span and cross-bank. */
    memcpy(pg, unit1, sizeof(pg));
    poke(pg, 1, 1, 2, 0, (uint16_t)(calpage_entry(pg, 1, 1, 2, 0) + 100u));
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_OK, "still valid");
    CHECK(p.flags[1][1][2][0] == (CALPAGE_F_SPAN | CALPAGE_F_XBANK), "upper flags %02X",
          p.flags[1][1][2][0]);
    CHECK(p.flags[1][0][2][0] == CALPAGE_F_SPAN, "base flags %02X", p.flags[1][0][2][0]);
    CHECK(p.src_bank[1][2][0] == 1 && p.n_substituted == 1u && p.n_clean_pairs == 59u,
          "b2 -> b1, 1 substituted, 59 clean");
    CHECK(code_of(&p, 1, 2, 0, 0) == code_of(&p, 1, 1, 0, 0), "uses bank 1's code");

    /* > 4095: substituted, never cut to 12 bits as stock does. */
    memcpy(pg, unit1, sizeof(pg));
    poke(pg, 0, 1, 0, 0, 0xDC5Bu);
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_OK && (p.flags[0][1][0][0] & CALPAGE_F_RANGE) &&
          p.src_bank[0][0][0] == 1, "bad b0 -> b1");

    /* No clean bank for CH1 range 4: no code, output left alone. */
    memcpy(pg, unit1, sizeof(pg));
    for (uint8_t b = 0; b < 3u; b++) poke(pg, 0, 0, b, 4, 0xFFFFu);
    calpage_parse(pg, sizeof(pg), &p);
    uint16_t c = 1234u;
    CHECK(p.n_unusable == 3u && p.flags[0][0][1][4] == CALPAGE_F_RANGE, "3 unusable");
    CHECK(!calpage_dac_code(&p, 0, 0, 4, 0, &c) && c == 1234u, "no code, output untouched");
    CHECK(calpage_dac_code(&p, 1, 0, 4, 0, &c), "CH2 r4 unaffected");
}

static void test_pages_that_are_not_valid(void)
{
    uint8_t pg[4096];
    calpage_t p;
    uint16_t c;

    memset(pg, 0xFF, sizeof(pg));                      /* blank (erased) */
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_SIGNATURE, "blank");
    CHECK(!calpage_dac_code(&p, 0, 0, 5, 0, &c) && calpage_gain(&p, 0) == 0.0f, "blank: nothing");

    memcpy(pg, unit1, sizeof(pg));
    pg[0] = 0x12u;
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_SIGNATURE && calpage_gain(&p, 0) == 0.0f, "signature");
    pg[0] = 0xAAu;                                     /* meter restore: still valid */
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_OK, "0xAA valid");

    memcpy(pg, unit1, sizeof(pg));
    pg[0x126] = 0xFFu; pg[0x127] = 0xFFu;
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_SENTINEL && calpage_gain(&p, 1) == 0.0f, "sentinel FFFF");
    pg[0x126] = 0u; pg[0x127] = 0u;
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_SENTINEL, "sentinel 0");

    calpage_parse(unit1, 0x100u, &p);
    CHECK(p.status == CALPAGE_ST_SHORT, "short");
    calpage_parse(NULL, 4096u, &p);
    CHECK(p.status == CALPAGE_ST_NONE, "null");

    /* Every pair flat 0x0800 (span 0) with a sentinel kept: implausible. */
    memcpy(pg, unit1, sizeof(pg));
    for (uint8_t ch = 0; ch < 2u; ch++)
        for (uint8_t e = 0; e < 2u; e++)
            for (uint8_t b = 0; b < 3u; b++)
                for (uint8_t r = 0; r < 10u; r++)
                    poke(pg, ch, e, b, r, 0x0800u);
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(p.status == CALPAGE_ST_IMPLAUSIBLE, "implausible (%d)", (int)p.status);
    CHECK(calpage_gain(&p, 0) == 0.0f && !calpage_dac_code(&p, 0, 0, 5, 0, &c),
          "implausible: no gain, no codes");
}

static void test_gain_window(void)
{
    uint8_t pg[4096];
    calpage_t p;
    memcpy(pg, unit1, sizeof(pg));
    const uint8_t bad[] = { 0x00u, 0xFFu, 28u, 30u, 147u, 217u };
    for (unsigned i = 0; i < sizeof(bad); i++) {
        pg[0x12C] = bad[i];
        calpage_parse(pg, sizeof(pg), &p);
        CHECK(p.status == CALPAGE_ST_OK, "m=%u: page still valid", bad[i]);
        CHECK(calpage_gain(&p, 0) == 0.0f, "m=%u must give no gain", bad[i]);
        CHECK(calpage_gain(&p, 1) > 0.0f, "CH2 unaffected by CH1's m");
    }
    pg[0x12C] = 148u;
    calpage_parse(pg, sizeof(pg), &p);
    CHECK(calpage_gain(&p, 0) > 0.0f, "m=148 is inside the window");
}

/* ── hand-off to the vertical scale ─────────────────────────────────── */

static const float nominal_mv[10] = { 0.4f, 0.8f, 2, 4, 8, 20, 40, 80, 200, 400 };

static void test_scope_cal_handoff(void)
{
    /* No page (the host default): the compiled table, today's tiers. */
    scope_cal_set_page(NULL);
    const float table_r6 = scope_cal_mv_per_count(1u, 6u);
    CHECK(fabsf(table_r6 - 42.95f * SCOPE_CAL_SOURCE_SCALE) < 1e-4f, "no page: r6 table");
    CHECK(scope_cal_mv_per_count(1u, 0u) == 0.0f && scope_cal_get_tier(1u, 0u) == SCOPE_CAL_NONE,
          "no page: r0 NONE");
    CHECK(scope_cal_get_tier(1u, 4u) == SCOPE_CAL_PROVISIONAL &&
          scope_cal_get_tier(2u, 6u) == SCOPE_CAL_MEASURED, "no page: table tiers");
    CHECK(scope_cal_gain_source(1u) == SCOPE_CAL_SRC_TABLE, "no page: source table");

    /* Unit #1's page: mV/count = nominal / g per channel, no source scale. */
    scope_cal_set_page(unit1);
    const float g[2] = { 156.0f / 150.0f, 154.0f / 150.0f };
    for (uint8_t ch = 1; ch <= 2u; ch++) {
        CHECK(scope_cal_gain_source(ch) == SCOPE_CAL_SRC_PAGE, "ch%u source page", ch);
        for (uint8_t r = 0; r < 10u; r++) {
            const float want = nominal_mv[r] / g[ch - 1u];
            const float got = scope_cal_mv_per_count(ch, r);
            CHECK(fabsf(got - want) < want * 1e-5f, "ch%u r%u: %f mV/count, want %f",
                  ch, r, (double)got, (double)want);
            const scope_cal_tier_t want_tier =
                (r >= 4u && r <= 7u) ? SCOPE_CAL_MEASURED : SCOPE_CAL_PROVISIONAL;
            CHECK(scope_cal_get_tier(ch, r) == want_tier, "ch%u r%u tier %d", ch, r,
                  (int)scope_cal_get_tier(ch, r));
            CHECK(scope_cal_true_scale_ok(ch, r), "ch%u r%u has a volts/div", ch, r);
        }
    }
    /* 25 counts per nominal division x g: r6 = 40 mV/count / g x 25 = 1 V / g. */
    CHECK(fabsf(scope_cal_mv_per_count(1u, 6u) * 25.0f * g[0] - 1000.0f) < 0.01f,
          "r6: 25 g counts per 1 V division");
    CHECK(scope_cal_mv_per_count(0u, 6u) == 0.0f && scope_cal_mv_per_count(1u, 10u) == 0.0f,
          "out of domain still 0");

    /* CH1's m outside the window: CH1 on the table, CH2 still on the page. */
    static uint8_t pg[4096];
    memcpy(pg, unit1, sizeof(pg));
    pg[0x12C] = 30u;
    scope_cal_set_page(pg);
    CHECK(scope_cal_gain_source(1u) == SCOPE_CAL_SRC_TABLE &&
          scope_cal_mv_per_count(1u, 6u) == table_r6, "CH1 m bad -> table");
    CHECK(scope_cal_get_tier(1u, 0u) == SCOPE_CAL_NONE, "CH1 table r0 NONE");
    CHECK(scope_cal_gain_source(2u) == SCOPE_CAL_SRC_PAGE, "CH2 still page");

    /* Blank page (another unit, or erased): the table on both channels. */
    memset(pg, 0xFF, sizeof(pg));
    scope_cal_set_page(pg);
    CHECK(scope_cal_gain_source(1u) == SCOPE_CAL_SRC_TABLE &&
          scope_cal_gain_source(2u) == SCOPE_CAL_SRC_TABLE, "blank -> table");
    CHECK(scope_cal_mv_per_count(1u, 6u) == table_r6, "blank: table bit for bit");

    /* Bad sentinel: the table. */
    memcpy(pg, unit1, sizeof(pg));
    pg[0x126] = 0u; pg[0x127] = 0u;
    scope_cal_set_page(pg);
    CHECK(scope_cal_gain_source(2u) == SCOPE_CAL_SRC_TABLE, "bad sentinel -> table");

    scope_cal_set_page(NULL);
    CHECK(scope_cal_mv_per_count(1u, 6u) == table_r6, "reset to no page");
}

int main(void)
{
    if (!load_unit1()) {
        printf("test_calpage: unit #1 page missing: FAILED\n");
        return 1;
    }
    test_unit1_archive_page();
    test_bank_rule_and_pos();
    test_outliers();
    test_pages_that_are_not_valid();
    test_gain_window();
    test_scope_cal_handoff();

    if (failures == 0) {
        printf("test_calpage: all checks passed\n");
        return 0;
    }
    printf("test_calpage: %d check(s) FAILED\n", failures);
    return 1;
}
