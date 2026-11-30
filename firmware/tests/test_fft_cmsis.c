/*
 * test_fft_cmsis.c — the CMSIS-DSP FFT path every firmware image ships.
 *
 * fft.c is built here with -DUSE_CMSIS_DSP, the vendored CMSIS-DSP sources
 * and the same table defines as the image (Makefile CMSIS_TABLE_DEFS,
 * stage-335), so the host runs the code the unit runs. What it pins:
 *
 *   1. arm_rfft_fast_init_f32(..., 4096) returns ARM_MATH_SUCCESS with
 *      fftLenRFFT = 4096 and the 4096 RFFT twiddle table. With the trimmed
 *      tables (ARM_DSP_CONFIG_TABLES) a 2048-point init must be refused
 *      (ARM_MATH_ARGUMENT_ERROR): proof that the trim is in force in this
 *      build, so a pass is a pass on the trimmed tables.
 *   2. Three tones through fft_init() + fft_process() (rectangular window,
 *      fs = 4096 S/s so bin k = k Hz, full 4096-sample record): bins 100 and
 *      517 (on a bin) and 1234.25 (between bins, so leakage into every bin).
 *      The strongest bin of level_db[1..2047] equals 100, 517 and 1234.
 *   3. Magnitudes against a reference DFT in double precision of the same
 *      int16 input with fft.c's scale (2/N, 20*log10): every bin whose
 *      reference or fft.c value is within 60 dB of the tone's peak agrees within
 *      TOL_DB = 0.05 dB (float32 rounding is ~1e-5 dB at the peak; 0.05 dB is
 *      the tolerance, far below the 0.5 dB a wrong twiddle or bit-reversal
 *      would cost).
 *
 * arm_bitreversal_32 is ARM assembly in the image (arm_bitreversal2.S); the
 * host gets the CMSIS C version below.
 *
 * Build: make test-fft-cmsis
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "fft.h"
#include "arm_math.h"
#include "arm_common_tables.h"

#define FS      4096.0f       /* S/s: bin k is k Hz */
#define AMP     8000.0        /* counts, well inside int16 */
#define TOL_DB  0.05
#define SPAN_DB 60.0

static int tests_passed = 0;
static int tests_failed = 0;

#define CHECK(cond, ...) do {                                   \
    if (cond) { tests_passed++; printf("  PASS: " __VA_ARGS__); } \
    else      { tests_failed++; printf("  FAIL: " __VA_ARGS__); } \
    printf("\n");                                                \
} while (0)

/* CMSIS-DSP's C arm_bitreversal_32 (the image links the .S version): swap
 * the complex pairs named by the table, entries are byte offsets / 4. */
void arm_bitreversal_32(uint32_t *pSrc, const uint16_t bitRevLen,
                        const uint16_t *pBitRevTable);
void arm_bitreversal_32(uint32_t *pSrc, const uint16_t bitRevLen,
                        const uint16_t *pBitRevTable)
{
    for (uint32_t i = 0; i + 1u < bitRevLen; i += 2u) {
        const uint32_t a = pBitRevTable[i] >> 2;
        const uint32_t b = pBitRevTable[i + 1u] >> 2;
        uint32_t t = pSrc[a];
        pSrc[a] = pSrc[b];
        pSrc[b] = t;
        t = pSrc[a + 1u];
        pSrc[a + 1u] = pSrc[b + 1u];
        pSrc[b + 1u] = t;
    }
}

static int16_t samples[FFT_SIZE];
static double  cos_tab[FFT_SIZE], sin_tab[FFT_SIZE];
static double  ref_db[FFT_BINS];
static fft_result_t res;

/* ── 1. init ──────────────────────────────────────────────────────── */
static void test_init(void)
{
    printf("[1] arm_rfft_fast_init_f32\n");
    arm_rfft_fast_instance_f32 s;
    memset(&s, 0, sizeof(s));
    arm_status st = arm_rfft_fast_init_f32(&s, 4096);
    CHECK(st == ARM_MATH_SUCCESS, "init(4096) = %d (ARM_MATH_SUCCESS = 0)", (int)st);
    CHECK(s.fftLenRFFT == 4096 && s.Sint.fftLen == 2048,
          "fftLenRFFT %u, inner CFFT %u (want 4096, 2048)",
          (unsigned)s.fftLenRFFT, (unsigned)s.Sint.fftLen);
    CHECK(s.pTwiddleRFFT == twiddleCoef_rfft_4096 && s.Sint.pTwiddle == twiddleCoef_2048,
          "twiddle tables are twiddleCoef_rfft_4096 and twiddleCoef_2048");
#ifdef ARM_DSP_CONFIG_TABLES
    arm_rfft_fast_instance_f32 s2;
    memset(&s2, 0, sizeof(s2));
    st = arm_rfft_fast_init_f32(&s2, 2048);
    CHECK(st == ARM_MATH_ARGUMENT_ERROR,
          "trimmed tables: init(2048) refused = %d (ARM_MATH_ARGUMENT_ERROR = -1)", (int)st);
#else
    printf("  (untrimmed tables: no ARM_DSP_CONFIG_TABLES, 2048 refusal not checked)\n");
#endif
}

/* ── 2/3. tones against a reference DFT ───────────────────────────── */
static void make_tone(double bin)
{
    for (int i = 0; i < FFT_SIZE; i++)
        samples[i] = (int16_t)lrint(AMP * sin(2.0 * M_PI * bin * i / FFT_SIZE + 0.3));
}

static void reference_dft(void)
{
    for (int k = 0; k < FFT_BINS; k++) {
        double re = 0.0, im = 0.0;
        unsigned idx = 0;
        for (int n = 0; n < FFT_SIZE; n++) {
            re += samples[n] * cos_tab[idx];
            im -= samples[n] * sin_tab[idx];
            idx = (idx + (unsigned)k) & (FFT_SIZE - 1);
        }
        double mag = sqrt(re * re + im * im) * (k ? 2.0 : 1.0) / FFT_SIZE;
        if (mag < 1e-10) mag = 1e-10;
        ref_db[k] = 20.0 * log10(mag);
    }
}

static void test_tone(double bin, int want_peak)
{
    printf("[2/3] tone at bin %.2f\n", bin);
    make_tone(bin);
    memset(&res, 0, sizeof(res));
    fft_process(samples, FFT_SIZE, &res);
    CHECK(res.level_db != NULL && res.num_bins == FFT_BINS,
          "fft_process gave %u bins", (unsigned)res.num_bins);
    if (!res.level_db)
        return;

    int peak = 1;
    for (int k = 2; k < FFT_BINS; k++)
        if (res.level_db[k] > res.level_db[peak])
            peak = k;
    CHECK(peak == want_peak, "peak bin %d (want %d), %.3f dB", peak, want_peak,
          (double)res.level_db[peak]);

    reference_dft();
    double ref_peak = ref_db[1];
    for (int k = 2; k < FFT_BINS; k++)
        if (ref_db[k] > ref_peak)
            ref_peak = ref_db[k];
    int compared = 0, bad = 0, worst_k = 0;
    double worst = 0.0;
    for (int k = 1; k < FFT_BINS; k++) {
        if (ref_db[k] < ref_peak - SPAN_DB && (double)res.level_db[k] < ref_peak - SPAN_DB)
            continue;                 /* both far down: not compared */
        compared++;
        double d = fabs((double)res.level_db[k] - ref_db[k]);
        if (d > worst) { worst = d; worst_k = k; }
        if (d > TOL_DB) bad++;
    }
    CHECK(compared > 0 && bad == 0,
          "%d bins within %.0f dB of the peak, %d off by more than %.2f dB "
          "(worst %.5f dB at bin %d)", compared, SPAN_DB, bad, TOL_DB, worst, worst_k);
}

int main(void)
{
    printf("test_fft_cmsis (CMSIS-DSP %s tables)\n",
#ifdef ARM_DSP_CONFIG_TABLES
           "trimmed"
#else
           "all"
#endif
           );
    for (int i = 0; i < FFT_SIZE; i++) {
        cos_tab[i] = cos(2.0 * M_PI * i / FFT_SIZE);
        sin_tab[i] = sin(2.0 * M_PI * i / FFT_SIZE);
    }
    test_init();

    fft_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.window         = FFT_WINDOW_RECTANGULAR;
    cfg.sample_rate_hz = FS;
    cfg.ref_level_db   = 0.0f;
    cfg.db_range       = 80.0f;
    cfg.peak_count     = 4;
    cfg.zoom_start_bin = 1;
    cfg.zoom_end_bin   = FFT_BINS - 1;
    CHECK(fft_init(&cfg), "fft_init (claims the shared pool)");

    test_tone(100.0, 100);
    test_tone(517.0, 517);
    test_tone(1234.25, 1234);

    fft_deinit();
    printf("\n%d passed, %d failed\n", tests_passed, tests_failed);
    return tests_failed ? 1 : 0;
}
