/* PC unit test for firmware/src/imu.c.  Build and run:  cc -I firmware/src tests/test_imu.c firmware/src/imu.c -lm -o /tmp/test_imu && /tmp/test_imu */
#include <math.h>
#include <stdio.h>
#include "imu.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

int main (void)
{
    int16_t bias0[3] = {0, 0, 0};
    imu_sample_t s;

    /* Units: IMU_ACCEL_LSB_PER_G counts = 1 g, 655 counts = 10 deg/s. */
    int16_t a1[3] = {0, 0, (int16_t) IMU_ACCEL_LSB_PER_G_INT}, g1[3] = {655, -655, 0};
    imu_convert(a1, g1, bias0, &s);
    CHECK(fabsf(s.az_g - 1.0f) < 1e-6f, "az %f", s.az_g);
    CHECK(fabsf(s.gx_dps - 10.0f) < 1e-4f && fabsf(s.gy_dps + 10.0f) < 1e-4f, "gyro %f %f", s.gx_dps, s.gy_dps);

    /* Calibration: noisy still data around (+40, -25, 7) gives that bias. */
    imu_cal_t cal;
    imu_cal_reset(&cal);
    CHECK(cal.settle == IMU_CAL_SETTLE, "settle armed");
    {
        int16_t big[3] = {9000, 9000, 9000};               /* the S1 press: ignored while settling */
        for (unsigned i = 0; i < IMU_CAL_SETTLE; i++)
        {
            CHECK(imu_cal_add(&cal, big) == 0 && cal.count == 0U, "settle sample used");
        }
    }
    int r = 0;
    for (unsigned i = 0; (i < 1000U) && (r == 0); i++)
    {
        int16_t g[3] = {(int16_t) (40 + (int) (i % 7) - 3), (int16_t) (-25 + (int) (i % 5) - 2), 7};
        r = imu_cal_add(&cal, g);
    }
    CHECK(r == 1 && cal.bias[0] == 40 && cal.bias[1] == -25 && cal.bias[2] == 7, "bias %d %d %d", cal.bias[0], cal.bias[1], cal.bias[2]);

    /* Movement during calibration restarts it. */
    imu_cal_reset(&cal);
    cal.settle = 0U;
    int16_t still[3] = {0, 0, 0}, moved[3] = {2000, 0, 0};
    imu_cal_add(&cal, still);
    CHECK(imu_cal_add(&cal, moved) == -1 && cal.count == 0, "movement not detected");

    /* ... but only IMU_CAL_MAX_RETRIES times: then the attempt is kept (tremor can't be held still). */
    for (unsigned k = 1; k < IMU_CAL_MAX_RETRIES; k++)
    {
        cal.settle = 0U;
        imu_cal_add(&cal, still);
        CHECK(imu_cal_add(&cal, moved) == -1, "retry %u", k);
    }
    r = 0;
    cal.settle = 0U;
    for (unsigned i = 0; (i < 1000U) && (r == 0); i++)
    {
        int16_t g[3] = {(int16_t) ((i % 2) ? 700 : -700), 0, 0};   /* tremor-like swing, 21 dps peak to peak */
        r = imu_cal_add(&cal, g);
    }
    CHECK(r == 1 && cal.moved && cal.bias[0] == 0, "kept after retries: r=%d moved=%d bias=%d", r, cal.moved, cal.bias[0]);

    /* Slow steady drift during calibration (the hand easing down after the S1 press: z ramps 0 -> 300 counts, 0 -> 4.6
     * dps, within the spread limit): the halves differ, so it restarts instead of keeping a wrong bias. */
    imu_cal_reset(&cal);
    cal.settle = 0U;
    r = 0;
    for (unsigned i = 0; (i < 1000U) && (r == 0); i++)
    {
        int16_t g[3] = {0, 0, (int16_t) i};
        r = imu_cal_add(&cal, g);
    }
    CHECK(r == -1 && cal.retries == 1U, "slow drift not detected: r=%d", r);

    /* Accelerometer angles: tilted 30 deg about X (roll) and about Y (pitch). */
    float p, ro;
    int16_t ar[3] = {0, (int16_t) (IMU_ACCEL_LSB_PER_G * sinf(30 * M_PI / 180)), (int16_t) (IMU_ACCEL_LSB_PER_G * cosf(30 * M_PI / 180))};
    imu_convert(ar, bias0, bias0, &s);
    imu_accel_angles(&s, &p, &ro);
    CHECK(fabsf(ro - 30.0f) < 0.05f && fabsf(p) < 0.05f, "roll %f pitch %f", ro, p);
    int16_t ap[3] = {(int16_t) (-IMU_ACCEL_LSB_PER_G * sinf(30 * M_PI / 180)), 0, (int16_t) (IMU_ACCEL_LSB_PER_G * cosf(30 * M_PI / 180))};
    imu_convert(ap, bias0, bias0, &s);
    imu_accel_angles(&s, &p, &ro);
    CHECK(fabsf(p - 30.0f) < 0.05f && fabsf(ro) < 0.05f, "pitch %f roll %f", p, ro);

    /* Filter: start flat, then rotate about X at 45 deg/s for 1 s with matching accelerometer.
     * The filter should follow to ~45 deg with little lag. */
    imu_filter_t f;
    imu_filter_reset(&f);
    for (int i = 0; i <= 100; i++)
    {
        float ang = 45.0f * (float) i / 100.0f * (float) M_PI / 180.0f;
        int16_t a[3] = {0, (int16_t) (IMU_ACCEL_LSB_PER_G * sinf(ang)), (int16_t) (IMU_ACCEL_LSB_PER_G * cosf(ang))};
        int16_t g[3] = {(int16_t) (45 * 65.5f), 0, 0};
        if (i == 0) { g[0] = 0; }
        imu_convert(a, g, bias0, &s);
        imu_filter_update(&f, &s);
    }
    CHECK(fabsf(f.roll_deg - 45.0f) < 1.0f, "tracking roll %f", f.roll_deg);

    /* Gyro bias left in (1 deg/s) only causes a small bounded error, not drift. */
    imu_filter_reset(&f);
    for (int i = 0; i < 6000; i++)
    {
        int16_t a[3] = {0, 0, (int16_t) IMU_ACCEL_LSB_PER_G_INT}, g[3] = {66, 0, 0};
        imu_convert(a, g, bias0, &s);
        imu_filter_update(&f, &s);
    }
    CHECK(fabsf(f.roll_deg) < 1.0f, "bias drift roll %f", f.roll_deg);
    printf("roll error with 1 dps uncorrected bias after 60 s: %.3f deg\n", f.roll_deg);

    /* Roll across +-180 (upside down) does not swing through 0. */
    imu_filter_reset(&f);
    for (int i = 0; i < 300; i++)
    {
        float ang = (179.0f + (float) (i % 2) * 2.0f) * (float) M_PI / 180.0f;   /* alternates 179 / 181 deg */
        int16_t a[3] = {0, (int16_t) (IMU_ACCEL_LSB_PER_G * sinf(ang)), (int16_t) (IMU_ACCEL_LSB_PER_G * cosf(ang))};
        int16_t g[3] = {0, 0, 0};
        imu_convert(a, g, bias0, &s);
        imu_filter_update(&f, &s);
    }
    CHECK(fabsf(fabsf(f.roll_deg) - 180.0f) < 3.0f, "wrap roll %f", f.roll_deg);

    /* Yaw drift correction. 1: hand at rest 5 min, 0.8 dps bias left after calibration plus 3 dps 5 Hz tremor
     * on every axis: the still-hand update learns the bias, yaw stays put. */
    {
        imu_yaw_t y;
        imu_yaw_reset(&y);
        float yaw = 0.0f, yaw_raw = 0.0f;
        for (int i = 0; i < 30000; i++)
        {
            float tr = 3.0f * sinf(2.0f * (float) M_PI * 5.0f * (float) i * 0.01f);
            imu_sample_t r = {0.0f, 0.0f, 1.0f, tr, tr, 0.8f + tr};
            yaw     += imu_yaw_rate(&y, &r) * 0.01f;
            yaw_raw += r.gz_dps * 0.01f;
        }
        CHECK(fabsf(yaw) < 3.0f && fabsf(y.bias[2] - 0.8f) < 0.2f, "zupt yaw %f bias %f", yaw, y.bias[2]);
        printf("yaw after 5 min at rest (0.8 dps bias, tremor): corrected %.2f deg, uncorrected %.1f deg\n", yaw, yaw_raw);

        /* 2: a turn of 90 deg at 45 dps then still: kept (not learned as bias). */
        float before = yaw;
        for (int i = 0; i < 200; i++)
        {
            imu_sample_t r = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.8f + 45.0f};
            yaw += imu_yaw_rate(&y, &r) * 0.01f;
        }
        CHECK(fabsf(yaw - before - 90.0f) < 1.0f, "turn %f", yaw - before);

        /* 3: hand rolled 30 deg, pitching 20 dps about its own Y axis (q = rate cos 30, r = -rate sin 30):
         * no yaw (raw gz alone would drift 10 dps). */
        imu_yaw_reset(&y);
        float c = cosf(30.0f * (float) M_PI / 180.0f), sn = sinf(30.0f * (float) M_PI / 180.0f), yp = 0.0f;
        for (int i = 0; i < 100; i++)
        {
            imu_sample_t r = {0.0f, 0.5f, 0.87f, 0.0f, 20.0f * c, -20.0f * sn};
            yp += imu_yaw_rate(&y, &r) * 0.01f;
        }
        CHECK(fabsf(yp) < 0.1f, "tilted pitch leaks into yaw %f", yp);
    }

    /* 4. Hand pointing almost straight down (pitch -85), roll from the accelerometer is noise there (flips by
     * +-90 deg each sample) while the hand pitches at 100 dps: no yaw build-up (the old 1/cos pitch blew up). */
    {
        imu_yaw_t y;
        imu_yaw_reset(&y);
        float yaw = 0.0f;
        for (int i = 0; i < 500; i++)
        {
            imu_sample_t r = {0.99f, 0.0f, 0.09f, 0.0f, 100.0f * ((i / 50) % 2 ? 1.0f : -1.0f), 0.0f};
            yaw += imu_yaw_rate(&y, &r) * 0.01f;
        }
        CHECK(fabsf(yaw) < 1.0f, "pitch -85, random roll, pitching: yaw %f", yaw);

        /* 5. Single-sample gyro spike (I2C glitch) of 2000 dps on Z: ignored. */
        imu_yaw_reset(&y);
        yaw = 0.0f;
        for (int i = 0; i < 100; i++)
        {
            imu_sample_t r = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, (i == 50) ? 499.0f : 20.0f};
            yaw += imu_yaw_rate(&y, &r) * 0.01f;
        }
        CHECK(fabsf(yaw - 20.0f) < 0.5f && y.spikes >= 1U, "spike: yaw %f (want 20), spikes %lu", yaw, (unsigned long) y.spikes);

        /* 6. Turning about the vertical with the hand pitched 60 deg up: full rate (it shows on gx and gz). */
        imu_yaw_reset(&y);
        yaw = 0.0f;
        float th = 60.0f * (float) M_PI / 180.0f;
        for (int i = 0; i < 100; i++)
        {
            imu_sample_t r = {-sinf(th), 0.0f, cosf(th), -30.0f * sinf(th), 0.0f, 30.0f * cosf(th)};
            yaw += imu_yaw_rate(&y, &r) * 0.01f;
        }
        CHECK(fabsf(yaw - 30.0f) < 0.5f, "turn with hand pitched 60: yaw %f (want 30)", yaw);
    }

    /* 7. Slow steady turns (4 dps, under the still threshold) between bursts of pure pitching: the slow turn must
     * not be learned as bias, else yaw adds up during the pitching (Dec 11 hardware: steady build-up). */
    {
        imu_yaw_t y;
        imu_yaw_reset(&y);
        float during_pitch = 0.0f;
        for (int cyc = 0; cyc < 20; cyc++)
        {
            for (int i = 0; i < 200; i++)
            {
                imu_sample_t r = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 4.0f};
                (void) imu_yaw_rate(&y, &r);
            }
            for (int i = 0; i < 100; i++)
            {
                imu_sample_t r = {0.0f, 0.0f, 1.0f, 0.0f, 60.0f * sinf(6.2832f * (float) i / 100.0f), 0.0f};
                during_pitch += imu_yaw_rate(&y, &r) * 0.01f;
            }
        }
        CHECK(fabsf(y.bias[2]) < 0.1f && fabsf(during_pitch) < 1.0f, "slow turn learned as bias %f, yaw while pitching %f",
              y.bias[2], during_pitch);
    }

    /* 8. Dec 12 hardware (sensor nearly upside down, roll -153): fast turn one way, slow return (5 dps, under the
     * calm threshold) the other way, 5 times: yaw must come back to 0 each time (it built up ~27 deg per cycle). */
    {
        imu_yaw_t y;
        imu_yaw_reset(&y);
        float yaw = 0.0f, worst = 0.0f;
        for (int i = 0; i < 100; i++)
        {
            imu_sample_t r = {0.09f, -0.45f, -0.88f, 0.0f, 0.0f, 0.0f};
            yaw += imu_yaw_rate(&y, &r) * 0.01f;
        }
        for (int c = 0; c < 5; c++)
        {
            for (int i = 0; i < 50; i++)
            {
                imu_sample_t r = {0.09f, -0.45f, -0.88f, 0.0f, 0.0f, -60.0f};
                yaw += imu_yaw_rate(&y, &r) * 0.01f;
            }
            for (int i = 0; i < 100; i++)
            {
                imu_sample_t r = {0.09f, -0.45f, -0.88f, 0.0f, 0.0f, 0.0f};
                yaw += imu_yaw_rate(&y, &r) * 0.01f;
            }
            for (int i = 0; i < 600; i++)
            {
                imu_sample_t r = {0.09f, -0.45f, -0.88f, 0.0f, 0.0f, 5.0f};
                yaw += imu_yaw_rate(&y, &r) * 0.01f;
            }
            worst = fmaxf(worst, fabsf(yaw));
        }
        CHECK(worst < 1.0f, "fast turn + slow return x5: yaw off by %f", worst);
    }

    /* 9. Dec 14 hardware: rolling the hand back and forth (1 Hz, +-20 deg) about an axis a bit off the sensor X
     * (as a real wrist does), resting pose pitch 5 roll 9, for 60 s: yaw must not creep (with pitch/roll from the
     * complementary filter it crept ~0.3 deg per sway, -17 deg here). */
    {
        imu_yaw_t y;
        imu_yaw_reset(&y);
        double const n[3] = {1.0 / sqrt(1.09), 0.0, 0.3 / sqrt(1.09)};
        double const P = 5.0 * M_PI / 180.0, Q = 9.0 * M_PI / 180.0;
        double const g0[3] = {-sin(P), sin(Q) * cos(P), cos(Q) * cos(P)};   /* gravity at rest, sensor axes */
        float yaw = 0.0f, worst = 0.0f;
        for (int i = 0; i <= 6000; i++)
        {
            double t = i * 0.01, ang = (20.0 * M_PI / 180.0) * sin(2.0 * M_PI * t);
            double rate = 20.0 * 2.0 * M_PI * cos(2.0 * M_PI * t);          /* dps */
            /* gravity turned by -ang about n (Rodrigues): the sensor turned by +ang */
            double c = cos(-ang), sn = sin(-ang), d = (n[0] * g0[0]) + (n[1] * g0[1]) + (n[2] * g0[2]);
            double cx[3] = {(n[1] * g0[2]) - (n[2] * g0[1]), (n[2] * g0[0]) - (n[0] * g0[2]), (n[0] * g0[1]) - (n[1] * g0[0])};
            imu_sample_t r;
            r.ax_g = (float) ((g0[0] * c) + (cx[0] * sn) + (n[0] * d * (1.0 - c)));
            r.ay_g = (float) ((g0[1] * c) + (cx[1] * sn) + (n[1] * d * (1.0 - c)));
            r.az_g = (float) ((g0[2] * c) + (cx[2] * sn) + (n[2] * d * (1.0 - c)));
            r.gx_dps = (float) (n[0] * rate);
            r.gy_dps = (float) (n[1] * rate);
            r.gz_dps = (float) (n[2] * rate);
            yaw += imu_yaw_rate(&y, &r) * 0.01f;
            if ((i % 100) == 0)
            {
                worst = fmaxf(worst, fabsf(yaw));                        /* same phase each cycle */
            }
        }
        CHECK(worst < 1.0f, "roll sway 60 s: yaw crept %f deg", worst);
        printf("roll sway 60 s (axis 17 deg off X): yaw %.2f deg\n", worst);
    }

    printf(failures ? "%d FAILED\n" : "all imu tests passed\n", failures);
    return failures ? 1 : 0;
}
