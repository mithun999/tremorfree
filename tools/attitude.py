"""Python copy of firmware/src/imu.c: unit conversion, gyro bias calibration and the pitch/roll complementary filter.

Used by tools/validate_attitude.py (Dec 12) to recompute the board's pitch/roll from the raw counts in the
packets and compare. Keep the constants equal to firmware/src/imu.h. Standard library only.
"""

import math

ACCEL_LSB_PER_G = 8192.0   # +-4 g; at +-8 g (packet flag FLAG_ACCEL_8G) g values are 2x, angles unchanged
GYRO_LSB_PER_DPS = 65.5
DT_S = 0.01
ALPHA = 0.98
CAL_SAMPLES = 200
CAL_MAX_SPREAD = 300
RAD_TO_DEG = 57.29577951


def cal_bias(gyro_rows):
    """Rounded mean of raw gyro rows [(gx, gy, gz), ...] the way imu_cal_add() rounds (half away from 0).
    Returns (bias tuple, spread tuple); a spread above CAL_MAX_SPREAD means the board would have restarted."""
    n = len(gyro_rows)
    bias, spread = [], []
    for i in range(3):
        col = [g[i] for g in gyro_rows]
        s = sum(col)
        bias.append(int((s + n // 2) / n) if s >= 0 else -int((-s + n // 2) / n))
        spread.append(max(col) - min(col))
    return tuple(bias), tuple(spread)


def convert(ax, ay, az, gx, gy, gz, bias):
    return (ax / ACCEL_LSB_PER_G, ay / ACCEL_LSB_PER_G, az / ACCEL_LSB_PER_G,
            (gx - bias[0]) / GYRO_LSB_PER_DPS, (gy - bias[1]) / GYRO_LSB_PER_DPS, (gz - bias[2]) / GYRO_LSB_PER_DPS)


def accel_angles(ax_g, ay_g, az_g):
    """(pitch, roll) in deg from the accelerometer alone."""
    roll = math.atan2(ay_g, az_g) * RAD_TO_DEG
    pitch = math.atan2(-ax_g, math.sqrt(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG
    return pitch, roll


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


class Complementary:
    """imu_filter_update(): 98 % gyro, 2 % accelerometer, first sample from the accelerometer."""

    def __init__(self, alpha=ALPHA, dt=DT_S):
        self.alpha, self.dt = alpha, dt
        self.reset()

    def reset(self):
        self.pitch = self.roll = 0.0
        self.started = False

    def set(self, pitch, roll):
        """Continue from a known state (e.g. the board's own angles after packets were lost)."""
        self.pitch, self.roll, self.started = pitch, roll, True

    def update(self, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps=0.0):
        pitch_acc, roll_acc = accel_angles(ax_g, ay_g, az_g)
        if not self.started:
            self.pitch, self.roll, self.started = pitch_acc, roll_acc, True
            return self.pitch, self.roll
        pitch_gyro = self.pitch + gy_dps * self.dt
        roll_gyro = self.roll + gx_dps * self.dt
        self.pitch = pitch_gyro + (1.0 - self.alpha) * wrap180(pitch_acc - pitch_gyro)
        self.roll = wrap180(roll_gyro + (1.0 - self.alpha) * wrap180(roll_acc - roll_gyro))
        return self.pitch, self.roll
