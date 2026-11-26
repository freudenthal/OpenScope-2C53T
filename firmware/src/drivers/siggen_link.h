/*
 * siggen_link.h — pure decisions of the generator over the link (stage-282).
 * No FreeRTOS, no vendor headers: the host tests
 * (firmware/tests/test_remote_proto.c) compile it as is.
 *
 * Owner. Who turned the output on: the unit (keys or the bench shell) or a
 * host (SET_SIGGEN). Only an off -> on change sets the owner; a change of
 * the other fields while the output stays on keeps it, so a host that edits
 * the frequency of a signal turned on at the keys does not take it over.
 *
 * Host lease. Output that a host turned on goes off when the link goes
 * quiet (esp_comm_host_active() false: no valid frame for
 * ESP_HOST_ACTIVE_MS). Output turned on at the unit has no lease.
 *
 * Wire units. SET_SIGGEN carries mHz and mVpp; the stock model holds whole
 * Hz and 0.1 V steps. Round to nearest, then clamp to the model's range:
 * the reply shows the value in force, so a host sees every rounding.
 */
#ifndef SIGGEN_LINK_H
#define SIGGEN_LINK_H

#include <stdbool.h>
#include <stdint.h>

#define SIGGEN_OWNER_NONE   0u      /* output off */
#define SIGGEN_OWNER_UNIT   1u      /* keys or shell: no lease */
#define SIGGEN_OWNER_HOST   2u      /* SET_SIGGEN: lease while the link is active */

#define SIGGEN_LINK_FREQ_MIN_HZ  1u /* 0 Hz is "no output" in stock: the link uses output_on */

/* The owner after an enable change made by `who`. */
static inline uint8_t siggen_owner_after(bool was_on, bool now_on, uint8_t owner, uint8_t who)
{
    if (!now_on)
        return SIGGEN_OWNER_NONE;
    if (!was_on)
        return who;
    return owner;
}

/* The lease decision: true = turn the output off now. */
static inline bool siggen_lease_expired(bool output_on, uint8_t owner, bool host_active)
{
    return output_on && owner == SIGGEN_OWNER_HOST && !host_active;
}

/* mHz -> whole Hz, round half up, clamped to [SIGGEN_LINK_FREQ_MIN_HZ, max_hz]. */
static inline uint32_t siggen_link_hz(uint32_t mhz, uint32_t max_hz)
{
    uint32_t hz = mhz / 1000u + ((mhz % 1000u) >= 500u ? 1u : 0u);
    if (hz < SIGGEN_LINK_FREQ_MIN_HZ)
        hz = SIGGEN_LINK_FREQ_MIN_HZ;
    if (hz > max_hz)
        hz = max_hz;
    return hz;
}

/* mVpp -> 0.1 V steps, round half up, clamped to max_dv. */
static inline uint8_t siggen_link_dv(uint16_t mv, uint8_t max_dv)
{
    uint32_t dv = mv / 100u + ((mv % 100u) >= 50u ? 1u : 0u);
    return (uint8_t)(dv > max_dv ? max_dv : dv);
}

/* Duty in %, clamped to max_pct. */
static inline uint8_t siggen_link_duty(uint8_t pct, uint8_t max_pct)
{
    return pct > max_pct ? max_pct : pct;
}

#endif /* SIGGEN_LINK_H */
