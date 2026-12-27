# Sat Dec 12: validate pitch/roll and run 10 minutes

Firmware: **fw dec13-v1** (this branch). Flash it once; it is also the Dec 13 firmware.
Startup line on RTT: `# Hello from TremorFree on BGK-RA6E2 fw dec13-v1 ...`.
New sources: in VS Code run **CMake: Delete Cache and Reconfigure** once, then build.

PC once: `pip install pylink-square matplotlib bleak numpy`. Close J-Link RTT Viewer while `imu_live.py` runs.

## 1. Board pitch/roll = Python (about 10 min)

The board sends raw counts + its own pitch/roll. Python recomputes the gyro calibration (from the 200
calibration packets) and the complementary filter (alpha 0.98) from the raw counts alone and compares.

1. Reset the board, keep the glove still until calibration ends (both LEDs on -> LED1 slow blink).
   Start the logger **before** calibration ends so the calibration packets are in the log:
   ```
   python tools/imu_live.py --no-plot -d 120 --csv val_rtt.csv --text-log val_rtt.txt
   ```
   During the 2 minutes: slow tilts in all directions, a few fast turns, a roll past 90 deg, some rest.
2. Check:
   ```
   python tools/validate_attitude.py val_rtt.csv --plot val_rtt.png
   ```
   PASS = max difference < 0.05 deg on both axes (expected ~0.005 deg, the 0.01-deg packet rounding).
   If the log started after calibration, pass the bias from the `# CAL gyro_bias_raw=x,y,z` line
   (in `val_rtt.txt`): `--bias x,y,z`.
3. Same over Bluetooth (optional): `python tools/ble_receiver.py --seconds 120 --csv val_ble.csv`, then
   `python tools/validate_attitude.py val_ble.csv`. Lost packets are bridged with the board's angle
   ("re-seeded" count) and left out of the statistics.

## 2. 10-minute stability run

Two terminals at the same time, so one run gives the board counters (RTT) and the Bluetooth loss:
```
terminal 1:  python tools/imu_live.py --no-plot -d 600 --csv stab_rtt.csv --text-log stab_text.txt
terminal 2:  python tools/ble_receiver.py --seconds 600 --csv stab_ble.csv
```
Glove: first ~1 min still on the table, then worn and used normally, last ~1 min still again (gives drift).
Then:
```
python tools/stability_report.py stab_rtt.csv --text-log stab_text.txt --plot stab_rtt.png
python tools/stability_report.py stab_ble.csv --plot stab_ble.png
```
It prints PASS / WARN / FAIL for: lost packets (RTT 0; Bluetooth < 1 %), board resets, sensor dropouts,
board timing (10 ms per seq), drift at rest (< 1 deg), 100 Hz overruns, I2C errors / retries / held samples /
sensor restarts, Bluetooth counters, ERROR lines. Put the printed table in the report.

## What changed on the board for I2C errors (fw dec13-v1)

Before: one failed MPU-6050 read -> "no sensor" -> 2 s retry -> 2 s re-calibration (cursor dead ~4 s).
Now: a failed read is retried at once (not after a 20 ms bus timeout); up to 5 failed ticks in a row (50 ms)
reuse the last good sample; only then the sensor is restarted, and **the gyro bias is kept** (no re-calibration;
hold S1 2 s to force one). Counters in the `# proc` line every second and in Live Watch:
`g_i2c_errors`, `g_i2c_retry_ok`, `g_i2c_held`, `g_sensor_restarts`.
To test: wiggle the SDA wire for a moment; the `# proc` line should count errors and the stream should go on.
