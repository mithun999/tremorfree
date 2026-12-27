/* IMU maths: unit conversion, gyro bias calibration and a pitch/roll complementary filter.
 * Pure C with no hardware access, so it can be unit-tested on a PC (see tests/test_imu.c). */
#ifndef IMU_H_
#define IMU_H_

#include <stdbool.h>
#include <stdint.h>

/* Accelerometer full scale: 8 (default since fw dec15-rehab-v1, 4096 LSB/g) or 4 (8192 LSB/g). Hard fake shakes clip at +-4 g
 * (5-min BLE run, Dec 10). The "# SEG START" line and tools/rtt_to_csv.py carry the scale. */
#ifndef IMU_ACCEL_RANGE_G
#define IMU_ACCEL_RANGE_G      (8)   /* +-8 g chosen 2026-12-10 for the rehab data (shakes clipped at +-4 g) */
#endif
#if (IMU_ACCEL_RANGE_G != 4) && (IMU_ACCEL_RANGE_G != 8)
#error "IMU_ACCEL_RANGE_G must be 4 or 8"
#endif
#define IMU_ACCEL_LSB_PER_G_INT (32768U / (unsigned) IMU_ACCEL_RANGE_G)
#define IMU_ACCEL_LSB_PER_G    ((float) IMU_ACCEL_LSB_PER_G_INT)
#if (IMU_ACCEL_RANGE_G == 8)
#define IMU_ACCEL_LSB_STR      "4096"
#else
#define IMU_ACCEL_LSB_STR      "8192"
#endif
#define IMU_GYRO_LSB_PER_DPS   (65.5f)     /* +-500 deg/s range */
#define IMU_SAMPLE_HZ          (100U)
#define IMU_DT_S               (0.01f)
#define IMU_ALPHA              (0.98f)     /* complementary filter: 98 % gyro, 2 % accelerometer */

/* Gyro calibration: average this many samples while the hand is held roughly still. A hand with tremor can't be
 * perfectly still, but tremor swings back and forth, so it averages out; only a real turn of the hand spoils the
 * bias. So the limit is loose, and after IMU_CAL_MAX_RETRIES restarts the next attempt is accepted anyway
 * (imu_cal_t.moved tells; the bias then may be a little off, which the cursor dead zone and recentre absorb). */
#define IMU_CAL_SAMPLES        (300U)      /* 3 s at 100 Hz */
#define IMU_CAL_MAX_SPREAD     (1300)      /* raw counts (~20 deg/s peak to peak). Was 300 (~4.6 deg/s) */
#define IMU_CAL_MAX_RETRIES    (2U)        /* then the third attempt is kept even with more movement */
#define IMU_CAL_SETTLE         (100U)      /* first 1 s after the start is not used (hand settles after the
                                            * S1 press / the command) */
#define IMU_CAL_MAX_DRIFT      (60)        /* raw counts (~0.9 deg/s): first-half vs second-half average may differ
                                            * by this much; more = the hand was slowly turning, which tremor
                                            * (back and forth) can't cause, and which would bias every later sample */

/* One sample in physical units. */
typedef struct st_imu_sample
{
    float ax_g, ay_g, az_g;           /* acceleration, g */
    float gx_dps, gy_dps, gz_dps;     /* angular rate with bias removed, deg/s */
} imu_sample_t;

/* Gyro bias calibration state. */
typedef struct st_imu_cal
{
    int32_t  sum[3];
    int16_t  min[3];
    int16_t  max[3];
    uint32_t count;
    uint16_t settle;                  /* samples still to skip */
    int32_t  sum_half[3];             /* sum of the first half, for the drift check */
    int16_t  bias[3];                 /* result in raw counts, valid when done is true */
    bool     done;
    bool     moved;                   /* result kept although the hand moved more than IMU_CAL_MAX_SPREAD */
    uint8_t  retries;                 /* restarts since imu_cal_reset() */
} imu_cal_t;

/* Complementary filter state. */
typedef struct st_imu_filter
{
    float pitch_deg;
    float roll_deg;
    bool  started;
} imu_filter_t;

/* Convert raw counts to g and deg/s, subtracting the gyro bias (raw counts). */
void imu_convert(int16_t const accel[3], int16_t const gyro[3], int16_t const bias[3], imu_sample_t * p_out);

/* Calibration: call imu_cal_reset, then imu_cal_add once per sample. imu_cal_add returns:
 *   0 = still collecting, 1 = finished (bias valid), -1 = sensor moved, calibration restarted. */
void imu_cal_reset(imu_cal_t * p_cal);
int  imu_cal_add(imu_cal_t * p_cal, int16_t const gyro[3]);

/* Pitch and roll from the accelerometer alone (deg). Valid when the hand is not accelerating. */
void imu_accel_angles(imu_sample_t const * p_s, float * p_pitch_deg, float * p_roll_deg);

/* Complementary filter step, dt = 10 ms. The first call starts from the accelerometer angles.
 *   roll  = rotation about X (gx),  roll_acc  = atan2(ay, az)
 *   pitch = rotation about Y (gy),  pitch_acc = atan2(-ax, sqrt(ay^2 + az^2)) */
void imu_filter_reset(imu_filter_t * p_f);
void imu_filter_update(imu_filter_t * p_f, imu_sample_t const * p_s);

/* Yaw rate with drift correction (no compass on the MPU-6050, so yaw is the gyro added up):
 *  - from the attitude: a quaternion turned by the gyro every sample and pulled towards the accelerometer slowly
 *    while moving (IMU_UP_TAU_S) and fast at rest (IMU_UP_TAU_STILL_S). The yaw rate is the change of its heading,
 *    which doesn't depend on the path: circling or swaying the wrist leaves no yaw behind. (Dec 11-14 it was gyro .
 *    "up", the turn rate about the vertical; added up it isn't a true angle and gathered ~0.5 deg/s during vigorous
 *    wrist sways on the glove: replaying the person's Dec 14 run, 57 deg after 9 min -> 28.) With the hand pointing
 *    within 30 deg of straight up or down the heading means nothing, so there gyro . "up" is used;
 *  - spike guard: a sample near the gyro limit or jumping more than IMU_YAW_MAX_STEP_DPS is not integrated;
 *  - zero-velocity update: when every gyro axis stays under IMU_STILL_DPS and the accelerometer reads 1 g for
 *    IMU_STILL_SAMPLES, and the rate averaged over IMU_ZUPT_AVG_S is under IMU_ZUPT_LEARN_DPS (tremor averages
 *    out, a slow turn doesn't), the hand is still: the yaw rate is 0 and the remaining gyro bias is re-estimated
 *    slowly (time constant IMU_ZUPT_TAU_S, at most IMU_ZUPT_MAX_DPS from the calibration).
 * p_s rates already have the calibration bias removed. */
#define IMU_STILL_DPS        (6.0f)
#define IMU_STILL_G          (0.06f)
#define IMU_STILL_SAMPLES    (50U)      /* 0.5 s */
#define IMU_ZUPT_TAU_S       (4.0f)
#define IMU_ZUPT_MAX_DPS     (2.0f)     /* calibration leaves well under this; more = it was learning movement */
#define IMU_ZUPT_AVG_S       (0.5f)     /* averaging time of the 'steady' check */
#define IMU_ZUPT_LEARN_DPS   (1.5f)     /* bias is learned only while the averaged rate is under this */
#define IMU_YAW_MAX_DPS      (450.0f)   /* gyro range is +-500 */
#define IMU_YAW_MAX_STEP_DPS (250.0f)   /* per 10 ms sample */
#define IMU_UP_TAU_S         (5.0f)     /* attitude pulled towards the accelerometer with this time constant while moving
                                         * (hand acceleration in a sway tilts the accelerometer's "up": 1 s let that
                                         * leak back in as ~0.2 deg creep per sway in the sim, 5 s ~0.03) ... */
#define IMU_UP_TAU_STILL_S   (0.5f)     /* ... and faster at rest, where the accelerometer is right */

typedef struct st_imu_yaw
{
    float    bias[3];                   /* dps, on top of the calibration bias */
    uint16_t still_n;
    bool     still;
    float    prev_w[3];
    float    prev_rate;
    float    w_avg[3];                  /* rate averaged over ~0.5 s */
    uint32_t spikes;                    /* samples dropped by the spike guard */
    float    q[4];                      /* attitude quaternion w,x,y,z (sensor -> world); all 0 = from accel */
    float    psi_deg;                   /* heading of the sensor X axis at the last sample */
} imu_yaw_t;

void  imu_yaw_reset(imu_yaw_t * p_y);
float imu_yaw_rate(imu_yaw_t * p_y, imu_sample_t const * p_s);

#endif /* IMU_H_ */
