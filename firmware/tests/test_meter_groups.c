/*
 * Meter function groups (src/ui/meter_groups.c).
 *
 * Until 2026-11-27 LEFT/RIGHT walked all 11 submodes in one flat list (DC V to
 * Resistance took 6 presses). The groups put them on 6 dial positions with
 * UP/DOWN for the variant. These checks pin: every submode is on exactly one
 * position, the inverse table agrees with the forward one, stepping wraps both
 * ways, positions remember their variant, and the Ohm/AC variants are where
 * the UI promises.
 */
#include <stdio.h>
#include <string.h>
#include "meter_groups.h"

static int failures, checks;

#define CHECK(cond, ...) do {                         \
        checks++;                                     \
        if (!(cond)) {                                \
            failures++;                               \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                      \
            printf("\n");                             \
        }                                             \
    } while (0)

enum { DCV = 0, ACV, DCMA, DCA, ACMA, ACA, OHM, CONT, DIODE, CAP, TEMP };

static void test_partition(void)
{
    int seen[METER_GROUP_SUBMODE_COUNT];
    int total = 0;
    memset(seen, 0, sizeof seen);
    for (uint8_t g = 0; g < METER_GROUP_COUNT; g++) {
        uint8_t n = meter_group_variant_count(g);
        CHECK(n >= 1 && n <= METER_GROUP_MAX_VARIANTS, "group %u has %u variants", g, n);
        for (uint8_t v = 0; v < n; v++) {
            uint8_t m = meter_group_submode(g, v);
            CHECK(m < METER_GROUP_SUBMODE_COUNT, "group %u variant %u -> %u", g, v, m);
            if (m >= METER_GROUP_SUBMODE_COUNT) continue;
            seen[m]++;
            total++;
            CHECK(meter_group_of(m) == g, "submode %u: group %u, expected %u",
                  m, meter_group_of(m), g);
            CHECK(meter_group_variant_index(m) == v, "submode %u: variant %u, expected %u",
                  m, meter_group_variant_index(m), v);
        }
    }
    CHECK(total == METER_GROUP_SUBMODE_COUNT, "%d submodes placed", total);
    for (int m = 0; m < METER_GROUP_SUBMODE_COUNT; m++)
        CHECK(seen[m] == 1, "submode %d placed %d times", m, seen[m]);
}

static void test_layout(void)
{
    /* What the button manual promises. */
    CHECK(meter_group_of(DCV) == meter_group_of(ACV), "V holds DC and AC");
    CHECK(meter_group_of(OHM) == meter_group_of(CONT) &&
          meter_group_of(OHM) == meter_group_of(DIODE), "Ohm holds Ohm/Cont/Diode");
    CHECK(meter_group_of(DCMA) == meter_group_of(ACMA), "mA holds DC and AC");
    CHECK(meter_group_of(DCA) == meter_group_of(ACA), "A holds DC and AC");
    CHECK(meter_group_of(DCMA) != meter_group_of(DCA), "mA and A are separate jacks");
    CHECK(meter_group_variant_index(DCV) == 0 && meter_group_variant_index(OHM) == 0 &&
          meter_group_variant_index(DCMA) == 0 && meter_group_variant_index(DCA) == 0,
          "first variant is DC / Resistance");
    CHECK(meter_group_of(200) == 0 && meter_group_variant_index(200) == 0, "out of range -> V");
}

static void test_group_step(void)
{
    uint8_t last[METER_GROUP_COUNT] = { 0 };
    uint8_t m = DCV;

    /* DC V to Resistance: one press (it was six). */
    m = meter_group_step(m, +1, last);
    CHECK(m == OHM, "V +1 -> %u, expected Resistance", m);

    /* A full lap in each direction comes back. */
    m = DCV;
    for (int i = 0; i < METER_GROUP_COUNT; i++) m = meter_group_step(m, +1, last);
    CHECK(m == DCV, "+lap -> %u", m);
    for (int i = 0; i < METER_GROUP_COUNT; i++) m = meter_group_step(m, -1, last);
    CHECK(m == DCV, "-lap -> %u", m);
    CHECK(meter_group_step(DCV, -1, last) == TEMP, "V -1 wraps to Temp");

    /* Remembered variant: leave V on AC, come back to AC. */
    memset(last, 0, sizeof last);
    m = meter_group_step(ACV, +1, last);
    CHECK(m == OHM, "AC V +1 -> %u", m);
    m = meter_group_step(m, -1, last);
    CHECK(m == ACV, "back to V -> %u, expected AC V", m);

    /* Leaving Ohm on Diode is remembered too, whichever way we come back. */
    m = meter_group_step(DIODE, +1, last);
    for (int i = 0; i < METER_GROUP_COUNT - 1; i++) m = meter_group_step(m, +1, last);
    CHECK(m == DIODE, "lap from Diode -> %u", m);

    /* Garbage in the memory clamps to the first variant. */
    memset(last, 0xEE, sizeof last);
    m = meter_group_step(TEMP, +1, last);
    CHECK(m == DCV, "corrupt memory -> %u", m);
}

static void test_variant_step(void)
{
    CHECK(meter_variant_step(DCV, +1) == ACV, "DC V up -> AC V");
    CHECK(meter_variant_step(ACV, +1) == DCV, "AC V up wraps");
    CHECK(meter_variant_step(DCV, -1) == ACV, "DC V down wraps");
    CHECK(meter_variant_step(OHM, +1) == CONT, "Ohm up -> Cont");
    CHECK(meter_variant_step(CONT, +1) == DIODE, "Cont up -> Diode");
    CHECK(meter_variant_step(DIODE, +1) == OHM, "Diode up wraps");
    CHECK(meter_variant_step(OHM, -1) == DIODE, "Ohm down wraps");
    CHECK(meter_variant_step(DCMA, +1) == ACMA, "DC mA up -> AC mA");
    CHECK(meter_variant_step(DCA, -1) == ACA, "DC A down -> AC A");
    CHECK(meter_variant_step(CAP, +1) == CAP, "Cap has one variant");
    CHECK(meter_variant_step(TEMP, -1) == TEMP, "Temp has one variant");
    CHECK(meter_variant_step(99, +1) == DCV, "out of range -> DC V");
}

int main(void)
{
    test_partition();
    test_layout();
    test_group_step();
    test_variant_step();
    printf("test_meter_groups: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
