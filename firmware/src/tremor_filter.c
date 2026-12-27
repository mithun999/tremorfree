/* Tremor filters: see tremor_filter.h. Same maths as tools/tremor_filters.py. */
#include <math.h>
#include "tremor_filter.h"

#define TR_PI (3.14159265f)

/* ---------------------------------------------------------------- moving average */
void tr_ma_init (tr_ma_t * p_f, uint32_t n)
{
    if (n < 1U)
    {
        n = 1U;
    }

    if (n > TREMOR_MA_MAX_N)
    {
        n = TREMOR_MA_MAX_N;
    }

    p_f->n       = n;
    p_f->pos     = 0U;
    p_f->started = false;
}

float tr_ma_step (tr_ma_t * p_f, float x)
{
    if (!p_f->started)
    {
        for (uint32_t i = 0U; i < p_f->n; i++)
        {
            p_f->buf[i] = x;           /* start as if x had been there forever */
        }

        p_f->started = true;
    }

    p_f->buf[p_f->pos] = x;
    p_f->pos = (p_f->pos + 1U) % p_f->n;

    /* Plain sum every time (N adds): no running-sum rounding drift over a long run. */
    float s = 0.0f;
    for (uint32_t i = 0U; i < p_f->n; i++)
    {
        s += p_f->buf[i];
    }

    return s / (float) p_f->n;
}

/* ---------------------------------------------------------------- Butterworth biquad */
void tr_bw_init (tr_bw_t * p_f, float fc_hz, float fs_hz)
{
    float k    = tanf(TR_PI * fc_hz / fs_hz);
    float sq2k = 1.41421356f * k;
    float norm = 1.0f + sq2k + (k * k);

    p_f->b0      = (k * k) / norm;
    p_f->b1      = 2.0f * p_f->b0;
    p_f->b2      = p_f->b0;
    p_f->a1      = (2.0f * ((k * k) - 1.0f)) / norm;
    p_f->a2      = ((1.0f - sq2k) + (k * k)) / norm;
    p_f->z1      = 0.0f;
    p_f->z2      = 0.0f;
    p_f->started = false;
}

float tr_bw_step (tr_bw_t * p_f, float x)
{
    if (!p_f->started)
    {
        /* State of a filter that has seen x forever (output = x). */
        p_f->z1      = x * (1.0f - p_f->b0);
        p_f->z2      = x * (p_f->b2 - p_f->a2);
        p_f->started = true;
    }

    /* Transposed direct form II. */
    float y = (p_f->b0 * x) + p_f->z1;
    p_f->z1 = ((p_f->b1 * x) - (p_f->a1 * y)) + p_f->z2;
    p_f->z2 = (p_f->b2 * x) - (p_f->a2 * y);

    return y;
}

/* ---------------------------------------------------------------- constant-velocity Kalman */
/* State x = [pos, vel], F = [[1, dt], [0, 1]], Q = q [[dt^3/3, dt^2/2], [dt^2/2, dt]], H = [1, 0], R = r.
 * P is symmetric, so only p00, p01, p11 are kept. */
void tr_kf_init (tr_kf_t * p_f, float q, float r, float dt)
{
    p_f->dt  = dt;
    p_f->r   = r;
    p_f->q00 = (q * dt * dt * dt) / 3.0f;
    p_f->q01 = (q * dt * dt) / 2.0f;
    p_f->q11 = q * dt;

    /* Steady-state covariance by iterating the Riccati equation once here (300 steps; converged after ~150 for these settings),
     * so the filter has its final bandwidth from the first sample. Done in double, like the Python code. */
    double p00 = r;
    double p01 = 0.0;
    double p11 = (double) r / ((double) dt * dt);
    double dd  = dt;
    double q00 = ((double) q * dd * dd * dd) / 3.0;
    double q01 = ((double) q * dd * dd) / 2.0;
    double q11 = (double) q * dd;
    for (uint32_t i = 0U; i < 300U; i++)
    {
        double a00 = p00 + (2.0 * dd * p01) + (dd * dd * p11) + q00;
        double a01 = p01 + (dd * p11) + q01;
        double a11 = p11 + q11;
        double s   = a00 + r;
        double k0  = a00 / s;
        double k1  = a01 / s;
        p00 = (1.0 - k0) * a00;
        p01 = (1.0 - k0) * a01;
        p11 = a11 - (k1 * a01);
    }

    p_f->p0_00   = (float) p00;
    p_f->p0_01   = (float) p01;
    p_f->p0_11   = (float) p11;
    p_f->started = false;
}

float tr_kf_step (tr_kf_t * p_f, float z)
{
    if (!p_f->started)
    {
        p_f->pos     = z;
        p_f->vel     = 0.0f;
        p_f->p00     = p_f->p0_00;
        p_f->p01     = p_f->p0_01;
        p_f->p11     = p_f->p0_11;
        p_f->started = true;

        return z;
    }

    float dt = p_f->dt;

    /* Predict: x = F x, P = F P F' + Q. */
    float pp  = p_f->pos + (dt * p_f->vel);
    float a00 = p_f->p00 + (2.0f * dt * p_f->p01) + (dt * dt * p_f->p11) + p_f->q00;
    float a01 = p_f->p01 + (dt * p_f->p11) + p_f->q01;
    float a11 = p_f->p11 + p_f->q11;

    /* Correct. */
    float innov = z - pp;
    float s     = a00 + p_f->r;
    float k0    = a00 / s;
    float k1    = a01 / s;
    p_f->pos = pp + (k0 * innov);
    p_f->vel = p_f->vel + (k1 * innov);
    p_f->p00 = (1.0f - k0) * a00;
    p_f->p01 = (1.0f - k0) * a01;
    p_f->p11 = a11 - (k1 * a01);

    return p_f->pos;
}

/* ---------------------------------------------------------------- generic biquad */
static void tr_bq_set (tr_bq_t * p_f, float b0, float b1, float b2, float a1, float a2)
{
    p_f->b0      = b0;
    p_f->b1      = b1;
    p_f->b2      = b2;
    p_f->a1      = a1;
    p_f->a2      = a2;
    p_f->dc      = (b0 + b1 + b2) / (1.0f + a1 + a2);
    p_f->z1      = 0.0f;
    p_f->z2      = 0.0f;
    p_f->started = false;
}

static float tr_bq_step (tr_bq_t * p_f, float x)
{
    if (!p_f->started)
    {
        float y0 = p_f->dc * x;        /* state of a filter that has seen x forever */
        p_f->z2      = (p_f->b2 * x) - (p_f->a2 * y0);
        p_f->z1      = (p_f->b1 * x) - (p_f->a1 * y0) + p_f->z2;
        p_f->started = true;
    }

    float y = (p_f->b0 * x) + p_f->z1;
    p_f->z1 = (p_f->b1 * x) - (p_f->a1 * y) + p_f->z2;
    p_f->z2 = (p_f->b2 * x) - (p_f->a2 * y);

    return y;
}

/* RBJ notch, -3 dB width f0 / Q (same as tools/wflc.py notch_coeffs). Keeps z1/z2, so it can be retuned while running. */
static void tr_bq_notch_coeffs (tr_bq_t * p_f, float f0_hz, float q)
{
    float w0 = 2.0f * TR_PI * f0_hz / TREMOR_FS_HZ;
    float al = sinf(w0) / (2.0f * q);
    float a0 = 1.0f + al;
    float c  = -2.0f * cosf(w0);
    p_f->b0 = 1.0f / a0;
    p_f->b1 = c / a0;
    p_f->b2 = 1.0f / a0;
    p_f->a1 = c / a0;
    p_f->a2 = (1.0f - al) / a0;
    p_f->dc = 1.0f;
}

/* 2nd-order Butterworth, bilinear with pre-warping (coefficients in double, like the Python) */
static void tr_bq_butter (tr_bq_t * p_f, float fc_hz, bool highpass)
{
    double k    = tan(3.14159265358979 * (double) fc_hz / (double) TREMOR_FS_HZ);
    double norm = 1.0 + (1.41421356237310 * k) + (k * k);
    double a1   = 2.0 * ((k * k) - 1.0) / norm;
    double a2   = (1.0 - (1.41421356237310 * k) + (k * k)) / norm;
    if (highpass)
    {
        double b0 = 1.0 / norm;
        tr_bq_set(p_f, (float) b0, (float) (-2.0 * b0), (float) b0, (float) a1, (float) a2);
    }
    else
    {
        double b0 = (k * k) / norm;
        tr_bq_set(p_f, (float) b0, (float) (2.0 * b0), (float) b0, (float) a1, (float) a2);
    }
}

/* ---------------------------------------------------------------- WFLC canceller */
#define TR_TWO_PI_OVER_FS (2.0f * TR_PI / TREMOR_FS_HZ)

void tr_wflc_init (tr_wflc_t * p_f)
{
    tr_bq_butter(&p_f->lp, TREMOR_WFLC_BAND_HI_HZ, false);
    tr_bq_butter(&p_f->hp[0], TREMOR_WFLC_BAND_LO_HZ, true);
    tr_bq_butter(&p_f->hp[1], TREMOR_WFLC_BAND_LO_HZ, true);
    p_f->w0      = TR_TWO_PI_OVER_FS * TREMOR_WFLC_F_INIT_HZ;
    p_f->wmin    = TR_TWO_PI_OVER_FS * TREMOR_WFLC_F_MIN_HZ;
    p_f->wmax    = TR_TWO_PI_OVER_FS * TREMOR_WFLC_F_MAX_HZ;
    p_f->phi     = 0.0f;
    p_f->a       = 0.0f;
    p_f->b       = 0.0f;
    p_f->c       = 0.0f;
    p_f->d       = 0.0f;
    p_f->pow     = 0.0f;
    p_f->err_pow = 0.0f;
    p_f->active  = false;
}

float tr_wflc_step (tr_wflc_t * p_f, float x)
{
    float s = tr_bq_step(&p_f->lp, x);
    s = tr_bq_step(&p_f->hp[0], s);
    s = tr_bq_step(&p_f->hp[1], s);
    p_f->pow += TREMOR_WFLC_POW_ALPHA * ((s * s) - p_f->pow);

    p_f->phi += p_f->w0;
    if (p_f->phi > TR_PI)
    {
        p_f->phi -= 2.0f * TR_PI;
    }

    float sn = sinf(p_f->phi);
    float cs = cosf(p_f->phi);

    /* 1. WFLC: frequency + amplitude of the band-passed tremor */
    float e = s - ((p_f->a * sn) + (p_f->b * cs));
    p_f->err_pow += TREMOR_WFLC_POW_ALPHA * ((e * e) - p_f->err_pow);
    float gate2 = TREMOR_WFLC_GATE_DEG * TREMOR_WFLC_GATE_DEG;
    p_f->active = (p_f->pow > gate2) && (p_f->err_pow < ((1.0f - TREMOR_WFLC_FIT_RATIO) * p_f->pow)) &&
                  (p_f->w0 > (p_f->wmin * 1.15f));    /* slow tilts drag w0 to the bottom clamp: not tremor */
    if (p_f->pow > gate2)
    {
        p_f->w0 += 2.0f * TREMOR_WFLC_MU_F * e * ((p_f->a * cs) - (p_f->b * sn)) / (p_f->pow + 1e-6f);
        p_f->w0  = fminf(p_f->wmax, fmaxf(p_f->wmin, p_f->w0));
    }

    p_f->a += 2.0f * TREMOR_WFLC_MU_W * e * sn;
    p_f->b += 2.0f * TREMOR_WFLC_MU_W * e * cs;

    /* 2. canceller on the raw angle; correction limited to 1.5 x the tremor the WFLC sees (clamp the
     *    correction, not c/d: with a slow tilt in x the weights legitimately ripple at w0) */
    float corr = (p_f->c * sn) + (p_f->d * cs);
    float lim  = (1.5f * sqrtf((p_f->a * p_f->a) + (p_f->b * p_f->b))) + 0.1f;
    corr = fminf(lim, fmaxf(-lim, corr));
    float out = x - corr;
    if (p_f->active)
    {
        p_f->c += 2.0f * TREMOR_WFLC_MU_C * out * sn;
        p_f->d += 2.0f * TREMOR_WFLC_MU_C * out * cs;
    }
    else
    {
        p_f->c *= TREMOR_WFLC_FADE;
        p_f->d *= TREMOR_WFLC_FADE;
    }

    return out;
}

float tr_wflc_freq_hz (tr_wflc_t const * p_f)
{
    return p_f->w0 / TR_TWO_PI_OVER_FS;
}

/* ---------------------------------------------------------------- pitch + roll */
void tremor_init (tremor_t * p_t, tremor_method_t method)
{
    for (uint32_t c = 0U; c < 2U; c++)
    {
        tr_ma_init(&p_t->ma[c], TREMOR_MA_N);
        tr_bw_init(&p_t->bw[c], TREMOR_BW_FC_HZ, TREMOR_FS_HZ);
        tr_kf_init(&p_t->kf[c], TREMOR_KF_Q, TREMOR_KF_R, TREMOR_DT_S);
        tr_wflc_init(&p_t->wflc[c]);
        tr_kf_init(&p_t->kf8[c], TREMOR_KF8_Q, TREMOR_KF_R, TREMOR_DT_S);
        tr_bq_notch_coeffs(&p_t->notch[c], TREMOR_NOTCH_F_INIT_HZ, TREMOR_NOTCH_Q);
        p_t->notch[c].z1      = 0.0f;
        p_t->notch[c].z2      = 0.0f;
        p_t->notch[c].started = false;
    }

    p_t->notch_f     = TREMOR_NOTCH_F_INIT_HZ;
    p_t->notch_w     = 0.0f;
    p_t->notch_mode  = (uint8_t) TREMOR_NOTCH_DEFAULT_MODE;
    p_t->det_on      = false;
    p_t->det_off_cnt = 0U;
    p_t->method = TREMOR_NONE;
    tremor_set_method(p_t, method);
}

void tremor_reset (tremor_t * p_t)
{
    for (uint32_t c = 0U; c < 2U; c++)
    {
        p_t->ma[c].started = false;
        p_t->bw[c].started = false;
        p_t->kf[c].started = false;
        tr_wflc_init(&p_t->wflc[c]);
        p_t->kf8[c].started = false;
        p_t->notch[c].started = false;
    }
}

void tremor_set_method (tremor_t * p_t, tremor_method_t method)
{
    if ((uint32_t) method >= (uint32_t) TREMOR_METHOD_COUNT)
    {
        return;
    }

    p_t->method = method;
    tremor_reset(p_t);
}

void tremor_set_notch_mode (tremor_t * p_t, tremor_notch_mode_t mode)
{
    if ((uint32_t) mode < (uint32_t) TREMOR_NOTCH_MODE_COUNT)
    {
        p_t->notch_mode = (uint8_t) mode;
    }
}

bool tremor_notch_active (tremor_t const * p_t)
{
    return (TREMOR_NOTCH_ON == p_t->notch_mode) || ((TREMOR_NOTCH_AUTO == p_t->notch_mode) && p_t->det_on);
}

float tremor_notch_weight (tremor_t const * p_t)
{
    return p_t->notch_w;
}

void tremor_notch_window (tremor_t * p_t, float tremor_rms_dps, float gyro_rms_dps, float tremor_freq_hz)
{
    float share = (tremor_rms_dps * tremor_rms_dps) / ((gyro_rms_dps * gyro_rms_dps) + 1e-12f);
    if (!p_t->det_on)
    {
        if ((tremor_rms_dps >= TREMOR_DET_ON_DPS) && (share >= TREMOR_DET_ON_SHARE))
        {
            p_t->det_on      = true;
            p_t->det_off_cnt = 0U;
        }
    }
    else if ((tremor_rms_dps < TREMOR_DET_OFF_DPS) || (share < TREMOR_DET_OFF_SHARE))
    {
        p_t->det_off_cnt++;
        if (p_t->det_off_cnt >= TREMOR_DET_OFF_WINDOWS)
        {
            p_t->det_on = false;
        }
    }
    else
    {
        p_t->det_off_cnt = 0U;
    }

    /* follow the measured tremor frequency while tremor is detected; otherwise keep the last one */
    if (p_t->det_on)
    {
        float f = fminf(TREMOR_NOTCH_F_MAX_HZ, fmaxf(TREMOR_NOTCH_F_MIN_HZ, tremor_freq_hz));
        if (fabsf(f - p_t->notch_f) > TREMOR_NOTCH_RETUNE_HZ)
        {
            p_t->notch_f = f;
            for (uint32_t c = 0U; c < 2U; c++)
            {
                tr_bq_notch_coeffs(&p_t->notch[c], f, TREMOR_NOTCH_Q);
            }
        }
    }
}

const char * tremor_notch_mode_name (tremor_notch_mode_t mode)
{
    static const char * const names[TREMOR_NOTCH_MODE_COUNT] = {"off", "auto", "on"};

    return ((uint32_t) mode < (uint32_t) TREMOR_NOTCH_MODE_COUNT) ? names[mode] : "?";
}

void tremor_step (tremor_t * p_t, float const in[2], float out[2])
{
    float tgt = tremor_notch_active(p_t) ? 1.0f : 0.0f;
    if (tgt > p_t->notch_w)
    {
        p_t->notch_w = fminf(tgt, p_t->notch_w + TREMOR_NOTCH_RAMP);
    }
    else
    {
        p_t->notch_w = fmaxf(tgt, p_t->notch_w - TREMOR_NOTCH_RAMP);
    }

    for (uint32_t c = 0U; c < 2U; c++)
    {
        float x = in[c];
        float y;
        switch (p_t->method)
        {
            case TREMOR_MA:
            {
                y = tr_ma_step(&p_t->ma[c], x);
                break;
            }

            case TREMOR_BW:
            {
                y = tr_bw_step(&p_t->bw[c], x);
                break;
            }

            case TREMOR_KF:
            {
                /* auto notch: the notch always runs (so it is settled when it fades in); its share fades 0..1 */
                float nx = tr_bq_step(&p_t->notch[c], x);
                y = tr_kf_step(&p_t->kf[c], x + (p_t->notch_w * (nx - x)));
                break;
            }

            case TREMOR_WFLC:
            {
                y = tr_kf_step(&p_t->kf8[c], tr_wflc_step(&p_t->wflc[c], x));
                break;
            }

            case TREMOR_NONE:
            default:
            {
                y = x;
                break;
            }
        }

        out[c] = y;
    }
}

const char * tremor_method_name (tremor_method_t method)
{
    static const char * const names[TREMOR_METHOD_COUNT] = {"none", "ma", "bw", "kf", "wflc"};

    return ((uint32_t) method < (uint32_t) TREMOR_METHOD_COUNT) ? names[method] : "?";
}
