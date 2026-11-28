/*
 * OpenScope 2C53T - meter function groups ("dial positions")
 *
 * The 11 meter submodes are grouped the way a handheld DMM dial groups them:
 * LEFT/RIGHT (and the Function softkey) step between positions, UP/DOWN step
 * between the variants inside one position. Range is not part of this: each
 * submode's selector word already puts the meter SoC in its own autorange.
 *
 *   position   variants (UP/DOWN)
 *   V          DC V (0), AC V (1)
 *   Ohm        Resistance (6), Continuity (7), Diode (8)
 *   Cap        Capacitance (9)
 *   mA         DC mA (2), AC mA (4)
 *   A          DC A (3), AC A (5)
 *   Temp       Temperature (10)
 *
 * mA and A stay separate positions: they are separate input jacks and nothing
 * proves the firmware can tell which jack is in use (see meter_auto.c).
 *
 * Pure table logic, no hardware: host-tested by `make test-meter-groups`.
 */

#ifndef METER_GROUPS_H
#define METER_GROUPS_H

#include <stdint.h>

#define METER_GROUP_COUNT          6
#define METER_GROUP_MAX_VARIANTS   3
#define METER_GROUP_SUBMODE_COUNT  11   /* must equal METER_SUBMODE_COUNT */

/* Position of a submode (0..METER_GROUP_COUNT-1). Out-of-range submodes map
 * to position 0 (V), like the rest of the meter UI treats them as DC V. */
uint8_t meter_group_of(uint8_t submode);

/* Index of a submode inside its position (0 for out-of-range submodes). */
uint8_t meter_group_variant_index(uint8_t submode);

/* Number of variants in a position (0 for an out-of-range position). */
uint8_t meter_group_variant_count(uint8_t group);

/* Submode for (position, variant). A variant past the end clamps to 0. */
uint8_t meter_group_submode(uint8_t group, uint8_t variant);

/* Next/previous position (dir > 0 / dir < 0), wrapping. `last_variant` holds
 * the variant each position was last left on; the current submode's variant
 * is written into it before moving, and the result is the new position's
 * remembered variant. */
uint8_t meter_group_step(uint8_t submode, int8_t dir,
                         uint8_t last_variant[METER_GROUP_COUNT]);

/* Next/previous variant inside the current position, wrapping. Returns the
 * submode unchanged for single-variant positions. */
uint8_t meter_variant_step(uint8_t submode, int8_t dir);

#endif /* METER_GROUPS_H */
