# MPU-6050 bring-up and recording (branch feat/mpu6050)

## Wiring: GY-521 / MPU-6050 board to PMOD2 on the BGK-RA6E2

| MPU-6050 pin | Board | Notes |
|---|---|---|
| VCC | PMOD2 VCC (3.3 V) | Never 5 V from somewhere else. Measure it first: 3.3 V between VCC and GND. |
| GND | PMOD2 GND | |
| SCL | P100 (SCL0) | Pmod I2C standard: pin 3 |
| SDA | P101 (SDA0) | Pmod I2C standard: pin 4 |
| AD0 | GND or leave open | Gives address 0x68. Tied to 3.3 V it becomes 0x69 and won't be found. |
| XDA, XCL, INT | not connected | |

Pmod I2C (Type 6) header order is 1 INT, 2 RESET, 3 SCL, 4 SDA, 5 GND, 6 VCC. Check the silkscreen on your board before powering up, because a swapped VCC/GND can kill the sensor.

The GY-521 board has its own pull-up resistors, so no extra resistors are needed.

## What the board does now (Dec 8 build)

1. 3 quick flashes = new build running.
2. Finds the MPU6050. If it isn't found, both LEDs blink together and it retries every 2 s.
3. **Calibrates the gyro: both LEDs stay on for 2 s. Keep the sensor still.** If it moves, it starts the 2 s again.
4. Ready: LEDs alternate. RTT shows a live line 4 times a second:
   `# live pitch=1.23 roll=-0.50 deg | a=0.02,-0.01,1.00 g | w=0.03,-0.02,0.01 dps | loop now=450 max=600 us | i2c now=420 max=480 us | overruns=0 rtt_drop=0`

Quick checks:
- Flat and still: `a` is about `0,0,1.00` g, `w` is about `0,0,0` dps, pitch and roll near 0.
- Tilt it 45 degrees: pitch or roll follows to about 45 and doesn't creep when you hold it.
- `loop now` / `max` is how long one 100 Hz pass takes (now = worst in the last 250 ms, max = worst since calibration); `i2c` is the part spent reading the sensor. Normal is well under 1000 us. Must stay under 10000.
- `overruns=0` means the 100 Hz timing is steady (each pass finished inside 10 ms). It is a running total that restarts at 0 after each calibration; start-up and sensor reconnects are not counted. `SEG END` lines also give the overruns inside that segment.

## Recording the ML data set

The board steps through **rest, tilt_up, tilt_down, tilt_left, tilt_right, press**, 5 times each, 30 s per segment (30 segments, 15 minutes of data). The `GET READY` line says what to do for each. Shake is not recorded: tremor (> 5 Hz) is removed by the 4 Hz filter. `press` is clicking the FSRs or bending fingers to scroll, so the model learns that small wrist motion is not cursor movement.

| You do | Board does | LEDs |
|---|---|---|
| Press S1 | prints `GET READY: <label> starts in 3 s` | both blink fast |
| (wait 3 s) | records 30 s at 100 Hz | LED1 on, LED2 off |
| (after 30 s) | prints `SEG END`, then `READY. Next: ...` | alternating |
| Press S1 while recording | aborts this segment; the next press redoes it | alternating |
| Hold S1 for 2 s while ready | re-calibrates the gyro | both on |

Steps:
1. Open J-Link RTT Viewer as usual, then turn on logging to a file (Logging menu, Start Terminal logging), e.g. `rtt_log.txt`.
   Or close RTT Viewer and run J-Link RTT Logger instead:
   `JLinkRTTLogger.exe -Device R7FA6E2BB -If SWD -Speed 1000 -RTTChannel 0 rtt_log.txt`
   (Use only one of the two at a time: they share the data.)
2. Read the `READY. Next:` line, get into position, press S1, do the action for 30 s once LED1 is on.
3. Repeat until it prints `ALL DONE`.
4. Stop logging and convert:
   `python tools/rtt_to_csv.py rtt_log.txt`
   This writes `data/dataset/rest/rest_rep1.csv` ... and `data/dataset/all_segments.csv`, and prints a table of samples per segment (3000 expected) and anything missing. If you record in several sessions, pass all the logs in order: `python tools/rtt_to_csv.py log1.txt log2.txt`.

CSV columns: `t_s, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, pitch_deg, roll_deg, label, rep` (`--raw` adds raw counts). Gyro bias is already removed.

To change the labels, length or repeats, edit `g_seg_labels`, `SEG_SECONDS` and `SEG_REPEATS` at the top of `firmware/src/hal_entry.c`.

After pulling new source files, run "CMake: Delete Cache and Reconfigure" in VS Code (or delete the `build` folder) so CMake finds them.

Watch variables (VS Code Live Watch): `g_mpu_err` (0 = OK), `g_mpu_who_am_i` (104 = 0x68), `g_pitch_deg`, `g_roll_deg`, `g_overruns`, `g_loop_max_us`, `g_rtt_dropped`.

## Units (same as SSRP_Flexplay)

- accel: raw / 8192 = g
- gyro: raw / 65.5 = deg/s
- temperature: raw / 340 + 36.53 = deg C

The SCI9 UART (115200, P109) carries the `#` info lines plus FlexPlay `M,...` lines (`M,seq,t_ms,ax,ay,az,gx,gy,gz,temp,flags*XOR`, raw counts) at 100 Hz, for the FlexPlay page or the Dec 9 PC receiver. RTT carries the `D,...` recording lines instead.
