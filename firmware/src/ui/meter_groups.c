/*
 * OpenScope 2C53T - meter function groups ("dial positions"). See meter_groups.h.
 */

#include "meter_groups.h"

#define NONE 0xFFu

static const uint8_t group_submodes[METER_GROUP_COUNT][METER_GROUP_MAX_VARIANTS] = {
    { 0, 1, NONE },     /* V:    DC V, AC V                    */
    { 6, 7, 8 },        /* Ohm:  Resistance, Continuity, Diode */
    { 9, NONE, NONE },  /* Cap                                 */
    { 2, 4, NONE },     /* mA:   DC mA, AC mA                  */
    { 3, 5, NONE },     /* A:    DC A, AC A                    */
    { 10, NONE, NONE }, /* Temp                                */
};

/* Inverse of group_submodes: high nibble = position, low nibble = variant. */
static const uint8_t submode_slot[METER_GROUP_SUBMODE_COUNT] = {
    0x00, /*  0 DC V        */
    0x01, /*  1 AC V        */
    0x30, /*  2 DC mA       */
    0x40, /*  3 DC A        */
    0x31, /*  4 AC mA       */
    0x41, /*  5 AC A        */
    0x10, /*  6 Resistance  */
    0x11, /*  7 Continuity  */
    0x12, /*  8 Diode       */
    0x20, /*  9 Capacitance */
    0x50, /* 10 Temperature */
};

uint8_t meter_group_of(uint8_t submode)
{
    if (submode >= METER_GROUP_SUBMODE_COUNT) return 0;
    return (uint8_t)(submode_slot[submode] >> 4);
}

uint8_t meter_group_variant_index(uint8_t submode)
{
    if (submode >= METER_GROUP_SUBMODE_COUNT) return 0;
    return (uint8_t)(submode_slot[submode] & 0x0Fu);
}

uint8_t meter_group_variant_count(uint8_t group)
{
    uint8_t n = 0;
    if (group >= METER_GROUP_COUNT) return 0;
    while (n < METER_GROUP_MAX_VARIANTS && group_submodes[group][n] != NONE) n++;
    return n;
}

uint8_t meter_group_submode(uint8_t group, uint8_t variant)
{
    if (group >= METER_GROUP_COUNT) group = 0;
    if (variant >= meter_group_variant_count(group)) variant = 0;
    return group_submodes[group][variant];
}

uint8_t meter_group_step(uint8_t submode, int8_t dir,
                         uint8_t last_variant[METER_GROUP_COUNT])
{
    uint8_t g = meter_group_of(submode);
    if (submode < METER_GROUP_SUBMODE_COUNT)
        last_variant[g] = meter_group_variant_index(submode);
    if (dir > 0) g = (uint8_t)((g + 1) % METER_GROUP_COUNT);
    else         g = (g == 0) ? (uint8_t)(METER_GROUP_COUNT - 1) : (uint8_t)(g - 1);
    return meter_group_submode(g, last_variant[g]);
}

uint8_t meter_variant_step(uint8_t submode, int8_t dir)
{
    uint8_t g = meter_group_of(submode);
    uint8_t n = meter_group_variant_count(g);
    uint8_t v = meter_group_variant_index(submode);
    if (submode >= METER_GROUP_SUBMODE_COUNT) return meter_group_submode(0, 0);
    if (n <= 1) return submode;
    if (dir > 0) v = (uint8_t)((v + 1) % n);
    else         v = (v == 0) ? (uint8_t)(n - 1) : (uint8_t)(v - 1);
    return meter_group_submode(g, v);
}
