/* MPU-6050 driver for BGK-RA6E2: SCI0 simple I2C (g_i2c0) on PMOD2, P100 = SCL0, P101 = SDA0.
 *
 * Settings match the SSRP_Flexplay ESP32 firmware (Game_v3.cpp) so the FlexPlay page converts units the same way:
 *   accel +-8 g      -> 4096 LSB/g (IMU_ACCEL_RANGE_G in imu.h; FlexPlay used +-4 g = 8192 LSB/g)
 *   gyro  +-500 dps  -> 65.5 LSB/(deg/s)
 *   DLPF  44 Hz      (CONFIG = 3), sample rate divider 9 -> 100 Hz output rate
 *   temperature: deg C = raw / 340 + 36.53
 */
#ifndef MPU6050_H_
#define MPU6050_H_

#include <stdbool.h>
#include <stdint.h>
#include "hal_data.h"
#include "imu.h"

#define MPU6050_I2C_ADDR          (0x68U)   /* AD0 pin low (or left open on most GY-521 boards) */

#define MPU6050_ACCEL_LSB_PER_G   (IMU_ACCEL_LSB_PER_G_INT)   /* set by IMU_ACCEL_RANGE_G in imu.h */
#define MPU6050_GYRO_LSB_PER_DPS_X10 (655)  /* 65.5 LSB per deg/s, times 10 to stay in integers */

/* Result codes, so the caller can print a plain reason. */
typedef enum e_mpu6050_err
{
    MPU6050_OK = 0,
    MPU6050_ERR_I2C_OPEN,      /* R_SCI_I2C_Open failed (configuration problem, not wiring) */
    MPU6050_ERR_NO_ACK,        /* nothing answered at 0x68: not powered, not wired, or SDA/SCL swapped */
    MPU6050_ERR_TIMEOUT,       /* bus stuck: missing pull-ups, or SDA/SCL shorted */
    MPU6050_ERR_BAD_ID,        /* something answered but WHO_AM_I was unexpected */
    MPU6050_ERR_VERIFY,        /* a config register did not read back what was written */
} mpu6050_err_t;

/* One sample in raw counts, same order as the FlexPlay "M" line. */
typedef struct st_mpu6050_raw
{
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t temp;
} mpu6050_raw_t;

/* Opens the I2C driver (once), checks WHO_AM_I, wakes the chip and sets ranges, DLPF and rate.
 * p_who_am_i (may be NULL) receives the WHO_AM_I value that was read, for printing. */
mpu6050_err_t mpu6050_init(uint8_t * p_who_am_i);

/* Reads the 14 data bytes (0x3B..0x48) in one burst. */
mpu6050_err_t mpu6050_read_raw(mpu6050_raw_t * p_raw);

/* Short human-readable text for an error code. */
const char * mpu6050_err_str(mpu6050_err_t err);

#endif /* MPU6050_H_ */
