/* MPU-6050 driver for BGK-RA6E2 over SCI0 simple I2C (g_i2c0, PMOD2: P100 = SCL0, P101 = SDA0).
 * See mpu6050.h for the settings and units. */
#include "mpu6050.h"
#include "imu.h"

/* MPU-6050 registers used here (from the MPU-6000/6050 Register Map, rev 4.2). */
#define REG_SMPLRT_DIV    (0x19U)
#define REG_CONFIG        (0x1AU)
#define REG_GYRO_CONFIG   (0x1BU)
#define REG_ACCEL_CONFIG  (0x1CU)
#define REG_ACCEL_XOUT_H  (0x3BU)
#define REG_PWR_MGMT_1    (0x6BU)
#define REG_WHO_AM_I      (0x75U)

/* Register values, identical to SSRP_Flexplay Game_v3.cpp mpuInit(). */
#define VAL_PWR_WAKE_PLLX (0x01U)   /* clear SLEEP, clock = PLL with gyro X reference */
#define VAL_CONFIG_DLPF44 (0x03U)   /* DLPF_CFG = 3: accel 44 Hz, gyro 42 Hz, gyro output rate 1 kHz */
#define VAL_GYRO_500DPS   (0x08U)   /* FS_SEL = 1: +-500 deg/s */
#define VAL_ACCEL_4G      (0x08U)   /* AFS_SEL = 1: +-4 g */
#define VAL_ACCEL_8G      (0x10U)   /* AFS_SEL = 2: +-8 g */
#define VAL_SMPLRT_100HZ  (9U)      /* 1 kHz / (1 + 9) = 100 Hz, ready for the Dec 8 100 Hz timer */

/* One I2C transfer at 400 kHz takes well under 1 ms. 20 ms means the bus is stuck. */
#define I2C_TIMEOUT_US    (20000U)
#define I2C_POLL_US       (10U)

static volatile i2c_master_event_t g_i2c0_event = (i2c_master_event_t) 0;
static volatile bool               g_i2c0_done  = false;
static bool                        g_i2c0_open  = false;

/* SCI0 I2C callback (name set in configuration.xml, Stacks > g_i2c0 > Callback). Runs in the interrupt. */
void i2c0_callback (i2c_master_callback_args_t * p_args)
{
    g_i2c0_event = p_args->event;
    g_i2c0_done  = true;
}

/* Wait for the callback. Returns MPU6050_OK only if the transfer finished with the expected event. */
static mpu6050_err_t i2c_wait (i2c_master_event_t expected)
{
    for (uint32_t t = 0U; t < I2C_TIMEOUT_US; t += I2C_POLL_US)
    {
        if (g_i2c0_done)
        {
            if (expected == g_i2c0_event)
            {
                return MPU6050_OK;
            }

            /* I2C_MASTER_EVENT_ABORTED: usually no ACK from the sensor. */
            return MPU6050_ERR_NO_ACK;
        }

        R_BSP_SoftwareDelay(I2C_POLL_US, BSP_DELAY_UNITS_MICROSECONDS);
    }

    /* Nothing happened: free the driver so the next call can try again. */
    (void) R_SCI_I2C_Abort(&g_i2c0_ctrl);

    return MPU6050_ERR_TIMEOUT;
}

/* Write len bytes. restart = true keeps the bus (no STOP), for a register read that follows. */
static mpu6050_err_t i2c_write (uint8_t * p_buf, uint32_t len, bool restart)
{
    g_i2c0_done = false;
    if (FSP_SUCCESS != R_SCI_I2C_Write(&g_i2c0_ctrl, p_buf, len, restart))
    {
        (void) R_SCI_I2C_Abort(&g_i2c0_ctrl);

        return MPU6050_ERR_NO_ACK;
    }

    return i2c_wait(I2C_MASTER_EVENT_TX_COMPLETE);
}

static mpu6050_err_t i2c_read (uint8_t * p_buf, uint32_t len)
{
    g_i2c0_done = false;
    if (FSP_SUCCESS != R_SCI_I2C_Read(&g_i2c0_ctrl, p_buf, len, false))
    {
        (void) R_SCI_I2C_Abort(&g_i2c0_ctrl);

        return MPU6050_ERR_NO_ACK;
    }

    return i2c_wait(I2C_MASTER_EVENT_RX_COMPLETE);
}

static mpu6050_err_t reg_write (uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = {reg, value};

    return i2c_write(buf, 2U, false);
}

static mpu6050_err_t reg_read (uint8_t reg, uint8_t * p_buf, uint32_t len)
{
    mpu6050_err_t err = i2c_write(&reg, 1U, true);
    if (MPU6050_OK != err)
    {
        return err;
    }

    return i2c_read(p_buf, len);
}

/* Write a register and read it back, so a wrong setting is caught at start-up instead of as odd data later. */
static mpu6050_err_t reg_write_verify (uint8_t reg, uint8_t value)
{
    uint8_t       readback = 0U;
    mpu6050_err_t err      = reg_write(reg, value);
    if (MPU6050_OK == err)
    {
        err = reg_read(reg, &readback, 1U);
    }

    if ((MPU6050_OK == err) && (readback != value))
    {
        err = MPU6050_ERR_VERIFY;
    }

    return err;
}

mpu6050_err_t mpu6050_init (uint8_t * p_who_am_i)
{
    if (!g_i2c0_open)
    {
        /* Weak internal pull-ups on SCL/SDA. A GY-521 board has its own 4.7k or 2.2k pull-ups, which do the
         * real work; these only stop the lines floating (and the bus hanging) when nothing is plugged in. */
        (void) R_IOPORT_PinCfg(&g_ioport_ctrl, BSP_IO_PORT_01_PIN_00,
                               (uint32_t) IOPORT_CFG_NMOS_ENABLE | (uint32_t) IOPORT_CFG_PULLUP_ENABLE |
                               (uint32_t) IOPORT_CFG_PERIPHERAL_PIN | (uint32_t) IOPORT_PERIPHERAL_SCI0_2_4_6_8);
        (void) R_IOPORT_PinCfg(&g_ioport_ctrl, BSP_IO_PORT_01_PIN_01,
                               (uint32_t) IOPORT_CFG_NMOS_ENABLE | (uint32_t) IOPORT_CFG_PULLUP_ENABLE |
                               (uint32_t) IOPORT_CFG_PERIPHERAL_PIN | (uint32_t) IOPORT_PERIPHERAL_SCI0_2_4_6_8);

        if (FSP_SUCCESS != R_SCI_I2C_Open(&g_i2c0_ctrl, &g_i2c0_cfg))
        {
            return MPU6050_ERR_I2C_OPEN;
        }

        g_i2c0_open = true;
    }

    uint8_t       id  = 0U;
    mpu6050_err_t err = reg_read(REG_WHO_AM_I, &id, 1U);
    if (NULL != p_who_am_i)
    {
        *p_who_am_i = id;
    }

    if (MPU6050_OK != err)
    {
        return err;
    }

    /* 0x68 is a genuine MPU-6050. 0x70..0x73 are the MPU-6500/9250-family IDs some "MPU6050" boards carry;
     * the ESP32 firmware accepts the same list, and those chips use the same registers and scales. */
    if ((0x68U != id) && (0x70U != id) && (0x71U != id) && (0x72U != id) && (0x73U != id))
    {
        return MPU6050_ERR_BAD_ID;
    }

    /* Wake up (the chip powers up asleep) and let the PLL settle. */
    err = reg_write(REG_PWR_MGMT_1, VAL_PWR_WAKE_PLLX);
    if (MPU6050_OK != err)
    {
        return err;
    }

    R_BSP_SoftwareDelay(10, BSP_DELAY_UNITS_MILLISECONDS);

    err = reg_write_verify(REG_CONFIG, VAL_CONFIG_DLPF44);
    if (MPU6050_OK == err)
    {
        err = reg_write_verify(REG_GYRO_CONFIG, VAL_GYRO_500DPS);
    }

    if (MPU6050_OK == err)
    {
        err = reg_write_verify(REG_ACCEL_CONFIG, (8 == IMU_ACCEL_RANGE_G) ? VAL_ACCEL_8G : VAL_ACCEL_4G);
    }

    if (MPU6050_OK == err)
    {
        err = reg_write_verify(REG_SMPLRT_DIV, VAL_SMPLRT_100HZ);
    }

    return err;
}

mpu6050_err_t mpu6050_read_raw (mpu6050_raw_t * p_raw)
{
    uint8_t       b[14];
    mpu6050_err_t err = reg_read(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (MPU6050_OK != err)
    {
        return err;
    }

    /* Big-endian pairs: accel X, Y, Z, temperature, gyro X, Y, Z. */
    p_raw->ax   = (int16_t) (((uint16_t) b[0] << 8) | b[1]);
    p_raw->ay   = (int16_t) (((uint16_t) b[2] << 8) | b[3]);
    p_raw->az   = (int16_t) (((uint16_t) b[4] << 8) | b[5]);
    p_raw->temp = (int16_t) (((uint16_t) b[6] << 8) | b[7]);
    p_raw->gx   = (int16_t) (((uint16_t) b[8] << 8) | b[9]);
    p_raw->gy   = (int16_t) (((uint16_t) b[10] << 8) | b[11]);
    p_raw->gz   = (int16_t) (((uint16_t) b[12] << 8) | b[13]);

    return MPU6050_OK;
}

const char * mpu6050_err_str (mpu6050_err_t err)
{
    switch (err)
    {
        case MPU6050_OK:
        {
            return "OK";
        }

        case MPU6050_ERR_I2C_OPEN:
        {
            return "I2C driver open failed (configuration)";
        }

        case MPU6050_ERR_NO_ACK:
        {
            return "no reply at 0x68 (check 3.3V, GND, SDA=P101, SCL=P100)";
        }

        case MPU6050_ERR_TIMEOUT:
        {
            return "I2C bus stuck (check pull-ups, SDA/SCL not shorted)";
        }

        case MPU6050_ERR_BAD_ID:
        {
            return "unexpected WHO_AM_I value";
        }

        case MPU6050_ERR_VERIFY:
        {
            return "config register read-back mismatch";
        }

        default:
        {
            return "unknown error";
        }
    }
}
