/*
 * OpenScope 2C53T - signal generator state.
 *
 * Holds stock's five parameters (ms+0xE58..0xE61 in V1.2.0) and pushes
 * every change to the hardware the way stock does: rebuild the 100-sample
 * cycle (0x08029E14), then re-apply the timer (0x08029D40). The math is in
 * siggen_wave.c, the registers in drivers/dac_output.c.
 *
 * Mode rule (stage-280, kept by stage-282): the output goes off when the
 * unit leaves generator mode (siggen_mode_left(), called by every mode
 * change). Stock may keep it on (fork 4bf87c07: its apply has no
 * mode-switch caller); not checked on stock (G-480).
 *
 * Owner (stage-282, drivers/siggen_link.h): who turned the output on, the
 * unit (keys, shell) or a host (SET_SIGGEN). Host output has a lease: the
 * USB task turns it off when the link goes quiet.
 *
 * SIGGEN_HW: 1 when this build drives the hardware. A warm-handoff build
 * without FPGA_SIGGEN_DAC2 keeps the generator inert: no DAC2, TMR7 or DMA2
 * access, PA5 left as reset leaves it, and siggen_enable() changes nothing
 * (the UI never claims ON). guest-coldtrace has FPGA_SIGGEN_DAC2 from
 * stage-282. The emulator build has no hardware.
 */

#ifndef SIGNAL_GEN_H
#define SIGNAL_GEN_H

#include <stdint.h>
#include <stdbool.h>

#include "siggen_wave.h"

#if !defined(EMULATOR_BUILD) && (!FPGA_WARM_HANDOFF_TEST || FPGA_SIGGEN_DAC2)
#define SIGGEN_HW 1
#else
#define SIGGEN_HW 0
#endif

typedef struct {
    uint8_t  waveform;          /* siggen_waveform_t, 0..12 (E59) */
    uint32_t frequency_hz;      /* 0..50000, 0 = output off (E5C) */
    uint8_t  amplitude_dv;      /* 0..30, 0.1 V units (E61) */
    uint8_t  duty_pct;          /* 0..100, Square/Sawtooth only (E60) */
    bool     output_enabled;    /* (E58) */
} siggen_config_t;

/* Stock factory values (0x080294A0..0x0802954C) except the enable, which
 * stock sets ON; the caller decides. */
#define SIGGEN_DEFAULT_WAVE    SIGGEN_SINE
#define SIGGEN_DEFAULT_FREQ    1000u
#define SIGGEN_DEFAULT_AMP_DV  30u
#define SIGGEN_DEFAULT_DUTY    50u

/* Load a config (clamped) and apply it. NULL = stock defaults, off. */
void siggen_init(const siggen_config_t *cfg);

void siggen_set_frequency(uint32_t freq_hz);   /* clamped to 50 kHz */
void siggen_set_waveform(uint8_t wave);        /* ignored if >= 13 */
void siggen_set_amplitude_dv(uint8_t amp_dv);  /* clamped to 30 */
void siggen_set_duty(uint8_t pct);             /* clamped to 100 */
void siggen_enable(bool enable);                 /* owner: the unit */
void siggen_enable_by(bool enable, uint8_t who); /* who: SIGGEN_OWNER_* */

/* Load every field at once (clamped as the setters clamp; an unknown
 * waveform keeps the current one), rebuild the cycle once, then apply the
 * enable as `who`. One rebuild instead of four for a link SET. */
void siggen_configure(const siggen_config_t *want, uint8_t who);

/* SIGGEN_OWNER_*: NONE while the output is off. */
uint8_t siggen_owner(void);

/* The unit left generator mode: output off (stage-280). No-op when off. */
void siggen_mode_left(void);

siggen_waveform_t siggen_cycle_waveform(void);
uint8_t siggen_amplitude_up(void);     /* +0.1 V, returns new dV */
uint8_t siggen_amplitude_down(void);   /* -0.1 V */
uint8_t siggen_duty_cycle_up(void);    /* +5 %, returns new % */
uint8_t siggen_duty_cycle_down(void);  /* -5 % */

const siggen_config_t *siggen_get_config(void);

/* The cycle currently built (also what the DMA outputs). */
const uint16_t *siggen_get_cycle(void);

/* The timer setting of the last apply; false when output is off. */
bool siggen_get_timing(siggen_timing_t *t);

#endif
