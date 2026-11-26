/*
 * OpenScope 2C53T - signal generator state and apply (see signal_gen.h).
 *
 * Replaces the earlier 8-waveform DDS (256 samples, DAC1/PA4, bipolar
 * around 1.65 V) with stock V1.2.0's model: 13 waveforms, exactly 100
 * samples per cycle at every frequency, unipolar codes 20 + ..., DAC2/PA5.
 */

#include "signal_gen.h"
#include "siggen_link.h"
#if SIGGEN_HW
#include "dac_output.h"
#endif

#include <string.h>

static siggen_config_t g_config = {
    SIGGEN_DEFAULT_WAVE, SIGGEN_DEFAULT_FREQ, SIGGEN_DEFAULT_AMP_DV,
    SIGGEN_DEFAULT_DUTY, false
};
static uint16_t g_cycle[SIGGEN_CYCLE_SAMPLES];
static bool g_cycle_built = false;
static siggen_timing_t g_timing;
static bool g_timing_valid = false;
static uint8_t g_owner = SIGGEN_OWNER_NONE;

static uint32_t timer_clock(void)
{
#if SIGGEN_HW
    return dac_output_timer_clock_hz();
#else
    return 240000000u;
#endif
}

/* Stock 0x08029E14: rebuild the cycle into the live DMA buffer. Stock
 * builds in place while the DMA runs; building aside and copying keeps
 * the mixed-cycle window to one memcpy. */
static void rebuild(void)
{
    siggen_wave_build(g_cycle, g_config.waveform, g_config.amplitude_dv,
                      g_config.duty_pct);
    g_cycle_built = true;
#if SIGGEN_HW
    memcpy(dac_output_get_buffer(), g_cycle, sizeof g_cycle);
#endif
}

/* Stock 0x08029D40: off when the enable is clear or the frequency is 0,
 * otherwise program TMR7 and run. */
static void apply(void)
{
    g_timing_valid = g_config.output_enabled &&
                     siggen_timing_compute(g_config.frequency_hz,
                                           timer_clock(), &g_timing);
#if SIGGEN_HW
    if (g_timing_valid)
        dac_output_apply(&g_timing);
    else
        dac_output_stop();
#endif
}

void siggen_init(const siggen_config_t *cfg)
{
    if (cfg != NULL) {
        g_config = *cfg;
        if (g_config.waveform >= SIGGEN_WAVEFORM_COUNT) g_config.waveform = SIGGEN_SINE;
        if (g_config.frequency_hz > SIGGEN_FREQ_MAX_HZ) g_config.frequency_hz = SIGGEN_FREQ_MAX_HZ;
        if (g_config.amplitude_dv > SIGGEN_AMP_MAX_DV) g_config.amplitude_dv = SIGGEN_AMP_MAX_DV;
        if (g_config.duty_pct > SIGGEN_DUTY_MAX) g_config.duty_pct = SIGGEN_DUTY_MAX;
    } else {
        g_config.waveform = SIGGEN_DEFAULT_WAVE;
        g_config.frequency_hz = SIGGEN_DEFAULT_FREQ;
        g_config.amplitude_dv = SIGGEN_DEFAULT_AMP_DV;
        g_config.duty_pct = SIGGEN_DEFAULT_DUTY;
        g_config.output_enabled = false;
    }
#if !defined(EMULATOR_BUILD) && !SIGGEN_HW
    g_config.output_enabled = false;    /* inert: the UI never claims ON */
#endif
    g_owner = g_config.output_enabled ? SIGGEN_OWNER_UNIT : SIGGEN_OWNER_NONE;
    rebuild();
    apply();
}

void siggen_set_frequency(uint32_t freq_hz)
{
    if (freq_hz > SIGGEN_FREQ_MAX_HZ) freq_hz = SIGGEN_FREQ_MAX_HZ;
    g_config.frequency_hz = freq_hz;
    apply();            /* the cycle does not depend on frequency */
}

void siggen_set_waveform(uint8_t wave)
{
    if (wave >= SIGGEN_WAVEFORM_COUNT) return;
    g_config.waveform = wave;
    rebuild();
}

void siggen_set_amplitude_dv(uint8_t amp_dv)
{
    if (amp_dv > SIGGEN_AMP_MAX_DV) amp_dv = SIGGEN_AMP_MAX_DV;
    g_config.amplitude_dv = amp_dv;
    rebuild();
}

void siggen_set_duty(uint8_t pct)
{
    if (pct > SIGGEN_DUTY_MAX) pct = SIGGEN_DUTY_MAX;
    g_config.duty_pct = pct;
    rebuild();
}

void siggen_enable_by(bool enable, uint8_t who)
{
#if !defined(EMULATOR_BUILD) && !SIGGEN_HW
    /* inert generator (see signal_gen.h). */
    (void)enable; (void)who;
#else
    g_owner = siggen_owner_after(g_config.output_enabled, enable, g_owner, who);
    g_config.output_enabled = enable;
    apply();
#endif
}

void siggen_enable(bool enable)
{
    siggen_enable_by(enable, SIGGEN_OWNER_UNIT);
}

void siggen_configure(const siggen_config_t *want, uint8_t who)
{
    if (want->waveform < SIGGEN_WAVEFORM_COUNT)
        g_config.waveform = want->waveform;
    g_config.frequency_hz = want->frequency_hz > SIGGEN_FREQ_MAX_HZ ? SIGGEN_FREQ_MAX_HZ
                                                                   : want->frequency_hz;
    g_config.amplitude_dv = want->amplitude_dv > SIGGEN_AMP_MAX_DV ? SIGGEN_AMP_MAX_DV
                                                                   : want->amplitude_dv;
    g_config.duty_pct = want->duty_pct > SIGGEN_DUTY_MAX ? SIGGEN_DUTY_MAX : want->duty_pct;
    rebuild();
    siggen_enable_by(want->output_enabled, who);    /* applies the timer (inert: nothing) */
#if !defined(EMULATOR_BUILD) && !SIGGEN_HW
    apply();                                        /* keeps g_timing_valid false */
#endif
}

uint8_t siggen_owner(void)
{
    return g_config.output_enabled ? g_owner : SIGGEN_OWNER_NONE;
}

void siggen_mode_left(void)
{
    if (g_config.output_enabled)
        siggen_enable(false);
}

siggen_waveform_t siggen_cycle_waveform(void)
{
    siggen_set_waveform((uint8_t)((g_config.waveform + 1u) % SIGGEN_WAVEFORM_COUNT));
    return (siggen_waveform_t)g_config.waveform;
}

uint8_t siggen_amplitude_up(void)
{
    if (g_config.amplitude_dv < SIGGEN_AMP_MAX_DV)
        siggen_set_amplitude_dv((uint8_t)(g_config.amplitude_dv + 1u));
    return g_config.amplitude_dv;
}

uint8_t siggen_amplitude_down(void)
{
    if (g_config.amplitude_dv > 0)
        siggen_set_amplitude_dv((uint8_t)(g_config.amplitude_dv - 1u));
    return g_config.amplitude_dv;
}

uint8_t siggen_duty_cycle_up(void)
{
    uint32_t d = g_config.duty_pct + 5u;
    siggen_set_duty((uint8_t)(d > SIGGEN_DUTY_MAX ? SIGGEN_DUTY_MAX : d));
    return g_config.duty_pct;
}

uint8_t siggen_duty_cycle_down(void)
{
    siggen_set_duty((uint8_t)(g_config.duty_pct > 5u ? g_config.duty_pct - 5u : 0u));
    return g_config.duty_pct;
}

const siggen_config_t *siggen_get_config(void)
{
    return &g_config;
}

const uint16_t *siggen_get_cycle(void)
{
    /* The emulator build never calls siggen_init(); build on first look
     * so the preview is not a flat line. */
    if (!g_cycle_built) rebuild();
    return g_cycle;
}

bool siggen_get_timing(siggen_timing_t *t)
{
    if (g_timing_valid && t != NULL) *t = g_timing;
    return g_timing_valid;
}
