/* Rehab progress score on the chip.
 * Implements ml_score.h. Follows record_features_slow() + Model.predict_proba1() in rehab_score.py exactly,
 * in float32. Numbers come from ml_score_params.h (rehab_score.py export).
 *
 * Per sample: low-pass 15 Hz (gyro, acc) -> high-pass 0.5 Hz (acc, removes gravity) -> tremor band-pass 3.5-7.5 Hz
 * (gyro, acc) and slow low-pass 2 Hz (gyro); 7 squared norms are added into 100-sample block sums. At the end of
 * every block after the first, window = previous block + current block -> 8 features -> standardise -> weighted sum
 * -> sigmoid = P(healthy). Every filter starts settled at the first sample after a reset.
 * State: 69 floats + 3 small integers, all file-scope static. No malloc, no stored samples.
 *
 * PC test:  gcc -O2 -Wall -Wextra -o test_ml_score test_ml_score.c ml_score.c -lm
 *           ./test_ml_score ../glove/FILE.csv          (or --pads for a PADS record)
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "ml_score.h"
#include "ml_score_params.h"

#define N_Q 8                                   /* g2, dg2, gb2, gl2, a2, da2, ab2 + dgb2 (session stats only) */

typedef struct { float z1[3]; float z2[3]; } sec_state_t;

static sec_state_t s_lp_g[ML_N_LP], s_lp_a[ML_N_LP], s_hp[ML_N_HP], s_bp_g[ML_N_BP], s_bp_a[ML_N_BP],
                   s_slow[ML_N_SLOW];
static float s_g_prev[3], s_ah_prev[3], s_gb_prev[3];
static ml_window_stats_t s_last;
static float s_cur[N_Q], s_prev[N_Q];
static float s_sum_p;
static uint16_t s_n_windows;
static uint8_t s_in_block;
static bool s_started, s_have_prev;

/* Steady state of a chain of sections for a constant input x0 (per axis). */
static void chain_settle (sec_state_t * st, float const (*sos)[5], int n, float const x0_in[3])
{
    float x0[3] = { x0_in[0], x0_in[1], x0_in[2] };
    for (int k = 0; k < n; k++)
    {
        float const * c = sos[k];
        float dc = (c[0] + c[1] + c[2]) / (1.0f + c[3] + c[4]);
        for (int i = 0; i < 3; i++)
        {
            float y0 = x0[i] * dc;
            st[k].z2[i] = c[2] * x0[i] - c[4] * y0;
            st[k].z1[i] = c[1] * x0[i] - c[3] * y0 + st[k].z2[i];
            x0[i] = y0;
        }
    }
}

static void chain_step (sec_state_t * st, float const (*sos)[5], int n, float const in[3], float out[3])
{
    float x[3] = { in[0], in[1], in[2] };
    for (int k = 0; k < n; k++)
    {
        float const * c = sos[k];
        for (int i = 0; i < 3; i++)
        {
            float y = c[0] * x[i] + st[k].z1[i];
            st[k].z1[i] = c[1] * x[i] - c[3] * y + st[k].z2[i];
            st[k].z2[i] = c[2] * x[i] - c[4] * y;
            x[i] = y;
        }
    }
    out[0] = x[0]; out[1] = x[1]; out[2] = x[2];
}

static float norm2 (float const v[3])
{
    return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

static float mean_freq_hz (float d2, float x2)
{
    float r = 0.5f * sqrtf(d2 / (x2 + ML_EPS));
    return ML_FS_HZ / 3.14159265f * asinf(r < 1.0f ? r : 1.0f);
}

static float window_p (float const S[N_Q])
{
    float const g2 = S[0], dg2 = S[1], gb2 = S[2], gl2 = S[3], a2 = S[4], da2 = S[5], ab2 = S[6];
    float f[ML_N_FEATURES];
    f[0] = log10f(sqrtf(g2 / (float) ML_WIN) + ML_LOG_FLOOR_GYRO);
    f[1] = log10f(sqrtf(a2 / (float) ML_WIN) + ML_LOG_FLOOR_ACC);
    f[2] = mean_freq_hz(dg2, g2);
    f[3] = mean_freq_hz(da2, a2);
    f[4] = gl2 / (g2 + ML_EPS);
    f[5] = gb2 / (g2 + ML_EPS);
    f[6] = ab2 / (a2 + ML_EPS);
    f[7] = log10f(sqrtf(gb2 / (float) ML_WIN) + ML_LOG_FLOOR_GYRO);
    float z = ML_INTERCEPT;
    for (int j = 0; j < ML_N_FEATURES; j++)
    {
        z += ML_COEF[j] * (f[j] - ML_MEAN[j]) / ML_SCALE[j];
    }
    return 1.0f / (1.0f + expf(-z));
}

void ml_score_reset (void)
{
    for (int i = 0; i < N_Q; i++)
    {
        s_cur[i] = 0.0f;
        s_prev[i] = 0.0f;
    }
    s_sum_p = 0.0f;
    s_n_windows = 0;
    s_in_block = 0;
    s_started = false;
    s_have_prev = false;
}

bool ml_score_step (float const acc_g[3], float const gyro_dps[3], float * p_healthy)
{
    static float const zero3[3] = { 0.0f, 0.0f, 0.0f };
    float g[3], a[3], ah[3], gb[3], gl[3], ab[3], dg[3], da[3], dgb[3];

    if (!s_started)                             /* settle every filter at the first sample */
    {
        chain_settle(s_lp_g, ML_SOS_LP, ML_N_LP, gyro_dps);
        chain_settle(s_lp_a, ML_SOS_LP, ML_N_LP, acc_g);
        chain_settle(s_hp, ML_SOS_HP, ML_N_HP, acc_g);
        chain_settle(s_bp_g, ML_SOS_BP, ML_N_BP, zero3);
        chain_settle(s_bp_a, ML_SOS_BP, ML_N_BP, zero3);
        chain_settle(s_slow, ML_SOS_SLOW, ML_N_SLOW, gyro_dps);
    }
    chain_step(s_lp_g, ML_SOS_LP, ML_N_LP, gyro_dps, g);
    chain_step(s_lp_a, ML_SOS_LP, ML_N_LP, acc_g, a);
    chain_step(s_hp, ML_SOS_HP, ML_N_HP, a, ah);
    chain_step(s_bp_g, ML_SOS_BP, ML_N_BP, g, gb);
    chain_step(s_slow, ML_SOS_SLOW, ML_N_SLOW, g, gl);
    chain_step(s_bp_a, ML_SOS_BP, ML_N_BP, ah, ab);
    for (int i = 0; i < 3; i++)
    {
        dg[i] = s_started ? g[i] - s_g_prev[i] : 0.0f;
        da[i] = s_started ? ah[i] - s_ah_prev[i] : 0.0f;
        dgb[i] = s_started ? gb[i] - s_gb_prev[i] : 0.0f;
        s_g_prev[i] = g[i];
        s_ah_prev[i] = ah[i];
        s_gb_prev[i] = gb[i];
    }
    s_started = true;

    s_cur[0] += norm2(g);
    s_cur[1] += norm2(dg);
    s_cur[2] += norm2(gb);
    s_cur[3] += norm2(gl);
    s_cur[4] += norm2(ah);
    s_cur[5] += norm2(da);
    s_cur[6] += norm2(ab);
    s_cur[7] += norm2(dgb);

    bool done = false;
    if (++s_in_block == ML_HOP)
    {
        if (s_have_prev)
        {
            float S[N_Q];
            for (int i = 0; i < N_Q; i++)
            {
                S[i] = s_prev[i] + s_cur[i];
            }
            float p = window_p(S);
            s_sum_p += p;
            s_last.p_healthy      = p;
            s_last.gyro_rms_dps   = sqrtf(S[0] / (float) ML_WIN);
            s_last.tremor_rms_dps = sqrtf(S[2] / (float) ML_WIN);
            s_last.tremor_freq_hz = mean_freq_hz(S[7], S[2]);
            s_last.ang_acc_dps2   = sqrtf(S[1] / (float) ML_WIN) * ML_FS_HZ;
            if (s_n_windows < UINT16_MAX)
            {
                s_n_windows++;
            }
            if (p_healthy != 0)
            {
                *p_healthy = p;
            }
            done = true;
        }
        for (int i = 0; i < N_Q; i++)
        {
            s_prev[i] = s_cur[i];
            s_cur[i] = 0.0f;
        }
        s_have_prev = true;
        s_in_block = 0;
    }
    return done;
}

void ml_score_last_window (ml_window_stats_t * p_out)
{
    *p_out = s_last;
}

uint16_t ml_score_windows (void)
{
    return s_n_windows;
}

uint8_t ml_score_index (void)
{
    if (s_n_windows == 0)
    {
        return 0;
    }
    float v = 100.0f * s_sum_p / (float) s_n_windows + 0.5f;
    return (uint8_t) (v > 100.0f ? 100.0f : v);
}
