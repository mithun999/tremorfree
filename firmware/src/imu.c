/* IMU maths: see imu.h. */
#include <math.h>
#include "imu.h"

#define RAD_TO_DEG (57.29577951f)

void imu_convert (int16_t const accel[3], int16_t const gyro[3], int16_t const bias[3], imu_sample_t * p_out)
{
    p_out->ax_g   = (float) accel[0] / IMU_ACCEL_LSB_PER_G;
    p_out->ay_g   = (float) accel[1] / IMU_ACCEL_LSB_PER_G;
    p_out->az_g   = (float) accel[2] / IMU_ACCEL_LSB_PER_G;
    p_out->gx_dps = (float) ((int32_t) gyro[0] - bias[0]) / IMU_GYRO_LSB_PER_DPS;
    p_out->gy_dps = (float) ((int32_t) gyro[1] - bias[1]) / IMU_GYRO_LSB_PER_DPS;
    p_out->gz_dps = (float) ((int32_t) gyro[2] - bias[2]) / IMU_GYRO_LSB_PER_DPS;
}

static void cal_restart (imu_cal_t * p_cal)
{
    for (uint32_t i = 0U; i < 3U; i++)
    {
        p_cal->sum[i] = 0;
        p_cal->min[i] = INT16_MAX;
        p_cal->max[i] = INT16_MIN;
    }

    p_cal->count  = 0U;
    p_cal->done   = false;
    p_cal->moved  = false;
    p_cal->settle = IMU_CAL_SETTLE;
}

void imu_cal_reset (imu_cal_t * p_cal)
{
    cal_restart(p_cal);
    p_cal->retries = 0U;
}

int imu_cal_add (imu_cal_t * p_cal, int16_t const gyro[3])
{
    if (p_cal->settle > 0U)
    {
        p_cal->settle--;

        return 0;
    }

    for (uint32_t i = 0U; i < 3U; i++)
    {
        p_cal->sum[i] += gyro[i];
        if (gyro[i] < p_cal->min[i])
        {
            p_cal->min[i] = gyro[i];
        }

        if (gyro[i] > p_cal->max[i])
        {
            p_cal->max[i] = gyro[i];
        }

        if (((int32_t) p_cal->max[i] - p_cal->min[i]) > IMU_CAL_MAX_SPREAD)
        {
            if (p_cal->retries < IMU_CAL_MAX_RETRIES)
            {
                p_cal->retries++;
                cal_restart(p_cal);

                return -1;
            }

            p_cal->moved = true;             /* last attempt: keep going, the average is still usable */
        }
    }

    p_cal->count++;
    if (p_cal->count == (IMU_CAL_SAMPLES / 2U))
    {
        for (uint32_t i = 0U; i < 3U; i++)
        {
            p_cal->sum_half[i] = p_cal->sum[i];
        }
    }

    if (p_cal->count < IMU_CAL_SAMPLES)
    {
        return 0;
    }

    /* Slow steady turn: the two halves' averages differ. Tremor averages out in each half. */
    for (uint32_t i = 0U; i < 3U; i++)
    {
        int32_t const h  = (int32_t) (IMU_CAL_SAMPLES / 2U);
        int32_t const m1 = p_cal->sum_half[i] / h;
        int32_t const m2 = (p_cal->sum[i] - p_cal->sum_half[i]) / h;
        int32_t const d  = (m1 > m2) ? (m1 - m2) : (m2 - m1);
        if (d > IMU_CAL_MAX_DRIFT)
        {
            if (p_cal->retries < IMU_CAL_MAX_RETRIES)
            {
                p_cal->retries++;
                cal_restart(p_cal);

                return -1;
            }

            p_cal->moved = true;
        }
    }

    for (uint32_t i = 0U; i < 3U; i++)
    {
        /* Rounded average. */
        int32_t s = p_cal->sum[i];
        int32_t n = (int32_t) p_cal->count;
        p_cal->bias[i] = (int16_t) ((s >= 0) ? ((s + n / 2) / n) : ((s - n / 2) / n));
    }

    p_cal->done = true;

    return 1;
}

void imu_accel_angles (imu_sample_t const * p_s, float * p_pitch_deg, float * p_roll_deg)
{
    *p_roll_deg  = atan2f(p_s->ay_g, p_s->az_g) * RAD_TO_DEG;
    *p_pitch_deg = atan2f(-p_s->ax_g, sqrtf((p_s->ay_g * p_s->ay_g) + (p_s->az_g * p_s->az_g))) * RAD_TO_DEG;
}

void imu_filter_reset (imu_filter_t * p_f)
{
    p_f->pitch_deg = 0.0f;
    p_f->roll_deg  = 0.0f;
    p_f->started   = false;
}

/* Keep an angle in -180..180 so roll does not jump when it wraps. */
static float wrap180 (float a)
{
    while (a > 180.0f)
    {
        a -= 360.0f;
    }

    while (a < -180.0f)
    {
        a += 360.0f;
    }

    return a;
}

void imu_filter_update (imu_filter_t * p_f, imu_sample_t const * p_s)
{
    float pitch_acc;
    float roll_acc;
    imu_accel_angles(p_s, &pitch_acc, &roll_acc);

    if (!p_f->started)
    {
        p_f->pitch_deg = pitch_acc;
        p_f->roll_deg  = roll_acc;
        p_f->started   = true;

        return;
    }

    float pitch_gyro = p_f->pitch_deg + (p_s->gy_dps * IMU_DT_S);
    float roll_gyro  = p_f->roll_deg + (p_s->gx_dps * IMU_DT_S);

    /* Blend towards the accelerometer by the shortest way round, so roll near +-180 doesn't swing. */
    p_f->pitch_deg = pitch_gyro + ((1.0f - IMU_ALPHA) * wrap180(pitch_acc - pitch_gyro));
    p_f->roll_deg  = wrap180(roll_gyro + ((1.0f - IMU_ALPHA) * wrap180(roll_acc - roll_gyro)));
}

void imu_yaw_reset (imu_yaw_t * p_y)
{
    p_y->bias[0] = 0.0f;
    p_y->bias[1] = 0.0f;
    p_y->bias[2] = 0.0f;
    p_y->still_n = 0U;
    p_y->still   = false;
    p_y->prev_w[0] = 0.0f;
    p_y->prev_w[1] = 0.0f;
    p_y->prev_w[2] = 0.0f;
    p_y->prev_rate = 0.0f;
    p_y->w_avg[0]  = 0.0f;
    p_y->w_avg[1]  = 0.0f;
    p_y->w_avg[2]  = 0.0f;
    p_y->q[0]      = 0.0f;                 /* all 0 = take the attitude from the accelerometer next sample */
    p_y->q[1]      = 0.0f;
    p_y->q[2]      = 0.0f;
    p_y->q[3]      = 0.0f;
    p_y->psi_deg   = 0.0f;
}

/* Hand attitude as a quaternion (sensor -> world, world Z up): turned by the gyro every sample and pulled towards the
 * accelerometer's "down" (Mahony-style, gain kp per second), which removes gyro error in pitch/roll but not the brief
 * swings of hand acceleration. No compass, so heading is the gyro alone. */
static void att_update (imu_yaw_t * p_y, imu_sample_t const * p_s, float const w_dps[3], float kp)
{
    float      *q = p_y->q;
    float const a = sqrtf((p_s->ax_g * p_s->ax_g) + (p_s->ay_g * p_s->ay_g) + (p_s->az_g * p_s->az_g));
    float       w[3] = {w_dps[0] / RAD_TO_DEG, w_dps[1] / RAD_TO_DEG, w_dps[2] / RAD_TO_DEG};
    if (((q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3])) < 0.25f)
    {
        if (a < 0.2f)
        {
            return;
        }

        /* Start level-referenced from the accelerometer, heading 0. */
        float const roll  = atan2f(p_s->ay_g, p_s->az_g);
        float const pitch = atan2f(-p_s->ax_g, sqrtf((p_s->ay_g * p_s->ay_g) + (p_s->az_g * p_s->az_g)));
        float const cr = cosf(0.5f * roll), sr = sinf(0.5f * roll), cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
        q[0]       = cr * cp;
        q[1]       = sr * cp;
        q[2]       = cr * sp;
        q[3]       = -sr * sp;
        p_y->psi_deg = 0.0f;

        return;
    }

    if (a > 0.2f)
    {
        /* Error between the measured "up" (accelerometer) and the attitude's "up" (world Z in sensor axes). */
        float const m[3] = {p_s->ax_g / a, p_s->ay_g / a, p_s->az_g / a};
        float const u[3] = {2.0f * ((q[1] * q[3]) - (q[0] * q[2])), 2.0f * ((q[2] * q[3]) + (q[0] * q[1])),
                            (q[0] * q[0]) - (q[1] * q[1]) - (q[2] * q[2]) + (q[3] * q[3])};
        w[0] += kp * ((m[1] * u[2]) - (m[2] * u[1]));
        w[1] += kp * ((m[2] * u[0]) - (m[0] * u[2]));
        w[2] += kp * ((m[0] * u[1]) - (m[1] * u[0]));
    }

    float const h = 0.5f * IMU_DT_S;
    float const d[4] = {-(q[1] * w[0]) - (q[2] * w[1]) - (q[3] * w[2]), (q[0] * w[0]) + (q[2] * w[2]) - (q[3] * w[1]),
                        (q[0] * w[1]) - (q[1] * w[2]) + (q[3] * w[0]), (q[0] * w[2]) + (q[1] * w[1]) - (q[2] * w[0])};
    float n = 0.0f;
    for (uint32_t i = 0U; i < 4U; i++)
    {
        q[i] += h * d[i];
        n    += q[i] * q[i];
    }

    n = 1.0f / sqrtf(n);
    for (uint32_t i = 0U; i < 4U; i++)
    {
        q[i] *= n;
    }
}

/* Heading of the sensor X axis (deg, counter-clockwise seen from above +). */
static float att_heading (float const q[4])
{
    return atan2f(2.0f * ((q[1] * q[2]) + (q[0] * q[3])), 1.0f - (2.0f * ((q[2] * q[2]) + (q[3] * q[3])))) * RAD_TO_DEG;
}

float imu_yaw_rate (imu_yaw_t * p_y, imu_sample_t const * p_s)
{
    float const w[3] = {p_s->gx_dps - p_y->bias[0], p_s->gy_dps - p_y->bias[1], p_s->gz_dps - p_y->bias[2]};
    float const a    = sqrtf((p_s->ax_g * p_s->ax_g) + (p_s->ay_g * p_s->ay_g) + (p_s->az_g * p_s->az_g));
    bool        calm = (fabsf(a - 1.0f) < IMU_STILL_G);
    for (uint32_t i = 0U; i < 3U; i++)
    {
        calm = calm && (fabsf(w[i]) < IMU_STILL_DPS);
    }

    /* Average rate over ~0.5 s: tremor (back and forth) averages out, a slow steady turn doesn't. */
    bool steady = true;
    for (uint32_t i = 0U; i < 3U; i++)
    {
        p_y->w_avg[i] += (IMU_DT_S / IMU_ZUPT_AVG_S) * (w[i] - p_y->w_avg[i]);
        steady         = steady && (fabsf(p_y->w_avg[i]) < IMU_ZUPT_LEARN_DPS);
    }

    if (!calm || !steady)
    {
        p_y->still_n = 0U;
    }
    else if (p_y->still_n < IMU_STILL_SAMPLES)
    {
        p_y->still_n++;
    }
    else
    {
        /* Saturated. */
    }

    /* Still = calm AND the averaged rate near 0, both for 0.5 s in a row. A slow steady movement (under the 6 dps
     * calm threshold) is NOT still: it is integrated (holding it lost slow returns, so yaw built up after each fast
     * turn) and not learned as bias (which would add up as yaw once the hand moves). The 0.5 s also keeps the
     * moment the average swings through 0 at a direction change from counting. */
    p_y->still = (p_y->still_n >= IMU_STILL_SAMPLES);
    if (p_y->still)
    {
        att_update(p_y, p_s, w, 1.0f / IMU_UP_TAU_STILL_S);
        p_y->psi_deg = att_heading(p_y->q);     /* at rest: heading held, no yaw */
        float const k = IMU_DT_S / IMU_ZUPT_TAU_S;
        float const g[3] = {p_s->gx_dps, p_s->gy_dps, p_s->gz_dps};
        for (uint32_t i = 0U; i < 3U; i++)
        {
            float b = p_y->bias[i] + (k * (g[i] - p_y->bias[i]));
            p_y->bias[i] = fminf(fmaxf(b, -IMU_ZUPT_MAX_DPS), IMU_ZUPT_MAX_DPS);
        }

        p_y->prev_rate = 0.0f;
        p_y->prev_w[0] = w[0];
        p_y->prev_w[1] = w[1];
        p_y->prev_w[2] = w[2];

        return 0.0f;
    }

    /* Spike guard: a reading near the +-500 dps limit or a jump no hand makes in 10 ms (I2C glitch, knock) is
     * not integrated; the last good rate is used for this sample instead. */
    bool spike = false;
    for (uint32_t i = 0U; i < 3U; i++)
    {
        spike = spike || (fabsf(w[i]) > IMU_YAW_MAX_DPS) || (fabsf(w[i] - p_y->prev_w[i]) > IMU_YAW_MAX_STEP_DPS);
        p_y->prev_w[i] = w[i];
    }

    if (spike)
    {
        p_y->spikes++;

        return p_y->prev_rate;
    }

    /* Yaw rate = change of the attitude's heading. Unlike adding up gyro . "up", this doesn't depend on the path:
     * circling or swaying the wrist (roll and pitch together) leaves no yaw behind (gyro . up gathered ~0.5 deg/s of
     * it on the glove, Dec 14). Pointing the hand nearly straight up or down (X axis within 30 deg of vertical) the
     * heading of X means nothing, so there the rate is gyro . "up" instead. */
    att_update(p_y, p_s, w, 1.0f / IMU_UP_TAU_S);
    float const *q   = p_y->q;
    float const  psi = att_heading(q);
    float        rate;
    if (fabsf(2.0f * ((q[1] * q[3]) - (q[0] * q[2]))) < 0.87f)
    {
        float d = psi - p_y->psi_deg;
        d    = (d > 180.0f) ? (d - 360.0f) : ((d < -180.0f) ? (d + 360.0f) : d);
        rate = d / IMU_DT_S;
    }
    else
    {
        float const u[3] = {2.0f * ((q[1] * q[3]) - (q[0] * q[2])), 2.0f * ((q[2] * q[3]) + (q[0] * q[1])),
                            (q[0] * q[0]) - (q[1] * q[1]) - (q[2] * q[2]) + (q[3] * q[3])};
        rate = (w[0] * u[0]) + (w[1] * u[1]) + (w[2] * u[2]);
    }

    p_y->psi_deg = psi;
    p_y->prev_rate = rate;

    return rate;
}
