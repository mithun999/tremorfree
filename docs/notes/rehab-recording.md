# Rehab-score recording (fw dec15-rehab-v1)

Data for the teammate's rehab progress score (trained on PADS, tested on our glove). Raw accelerometer +
gyro at 100 Hz over RTT, no tremor filter in the CSV columns. No Bluetooth pairing, mouse or game needed.
The S1 recording mode now runs this protocol instead of the Dec 8 rest/tilt/press labels.

## Protocol (per person, about 10 min + breaks)

18 segments of 30 s, in this order:

1. `rest_table` normal, rep 1 and 2: hand flat on the table, relaxed.
2. For each of the 4 conditions, in the person's order: `rest_hold` rep 1, `voluntary` rep 1,
   `rest_hold` rep 2, `voluntary` rep 2.
   - `rest_hold`: arm stretched out, palm down, hand as still as possible.
   - `voluntary`: slow, purposeful tilts and pointing as if aiming at targets, short pause on each, keep moving.

| Condition | What |
|---|---|
| normal | nothing extra |
| light  | filled 500 ml bottle in the gloved hand |
| heavy  | filled 1 L bottle |
| shake  | no bottle, fake a small fast shake (about 5 per second) the whole time |

Condition order comes from the person number (balanced Latin square, so over 4 people every condition is in
every position once and follows every other condition once):

| Person | Order after rest_table |
|---|---|
| p1, p5, p9 ... | normal, light, shake, heavy |
| p2, p6 ...     | light, heavy, normal, shake |
| p3, p7 ...     | heavy, shake, light, normal |
| p4, p8 ...     | shake, normal, heavy, light |

When a new condition starts, the `READY` line says `NEW CONDITION: rest about 1 minute first`. The board
does not time the break; take it before pressing S1.

## Flash (once)

1. `git fetch` and check out the branch of this PR. VS Code: **CMake: Delete Cache and Reconfigure**, build,
   flash. RTT channel 0 shows `fw dec15-rehab-v1`.

## Record one person

1. Put the sensor on the hand in the **same place for everyone** (note it below), glove on the hand you
   chose (same hand for everyone if possible).
2. Open J-Link RTT Viewer, start terminal logging to a file named after the person, e.g. `p1.txt`
   (Logging menu, Start Terminal logging). Use RTT Viewer, not RTT Logger: you need to type the person number.
3. Wait for calibration (`# CAL ...`, then `# PERSON p1: condition order ...`). Type `p2` and Enter in the
   RTT Viewer input box for person 2, etc. (only while READY; it restarts at segment 1). Check the
   `# PERSON` line shows the right number and order.
4. Read the `READY p.. Next:` line, get into position, press S1. `GET READY` says what to do; recording starts
   3 s later (LED1 on) and stops by itself after 30 s.
   Press S1 during a segment to abort it; the next press redoes it.
5. Repeat until `ALL DONE`. Stop logging.
6. Convert:
   ```
   python tools/rtt_to_csv.py p1.txt --person p1 --hand right --out data/dataset/rehab
   ```
   Writes the 18 files `rest_table_normal_p1_right_rep1.csv` ... `voluntary_heavy_p1_right_rep2.csv`
   (task_condition_person_hand_repN.csv) plus `all_segments_p1.csv`, and prints samples per segment
   (3000 expected), gaps, and missing segments. `--person` can be left out (it is in the log); if it differs
   from the board's number you get a warning, because the condition order followed the board's number.
   A segment recorded twice: the last finished take keeps the normal name, older ones go to `superseded/`.

CSV columns: `t_s, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, pitch_deg, roll_deg, seq, ax_raw..gz_raw,
task, condition, person, hand, rep`. Gyro bias is removed in the dps columns only; raw counts are untouched.
MPU-6050 DLPF 44 Hz, gyro ±500 dps, accelerometer ±8 g (see below).

## Accelerometer range: ±8 g

Chosen 2026-12-10: the 5-min Bluetooth run showed `ax` clipping at ±4 g during hard shakes, so this firmware
records at **±8 g for everything** (`IMU_ACCEL_RANGE_G` in `firmware/src/imu.h`, 4096 LSB/g; still far finer than the
sensor noise). Tell the ML teammate the range. The g columns are converted correctly anyway: every
`# SEG START` line carries `accel_lsb_per_g=4096` and `rtt_to_csv.py` uses it. The `*_raw` columns are raw
counts at 4096 per g. `rtt_to_csv.py` still prints a `clip` column (samples at full scale).

Elsewhere: binary packets set flag 0x20 (`FLAG_ACCEL_8G`) and `tools/tfpacket.py` converts with it, so
imu_live.py / ble_receiver.py g values are right; pitch/roll are unaffected. The old Dec 8 `data/dataset/` files
were ±4 g. Only the FlexPlay "M" lines (UART, only with Bluetooth off) still assume 8192.

## Notes sheet (keep the same for everyone)

| Person | Date | Hand | Sensor position | Glove | Condition order | Notes |
|---|---|---|---|---|---|---|
| p1 | | right | back of hand, over the middle of the metacarpals, x axis to the fingers | | normal, light, shake, heavy | |
