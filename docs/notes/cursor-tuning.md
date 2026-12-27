# Cursor tuning for each person (fw dec11-wflc + cursor update, Dec 11)

From the glove test on Dec 11: roll right easier than left, pitching up hard, pitching adds a little roll,
calibration needed a perfectly still hand, dead zones of 10-20 deg wanted.

## What changed

| Issue | Change |
|---|---|
| Calibration needs a perfectly still hand | Gyro calibration: 1 s settle (not used), then 3 s that accept up to ~20 deg/s of wobble (was 4.6 deg/s): tremor swings back and forth and averages out. A slow steady turn doesn't: if the first and second 1.5 s averages differ by more than ~0.9 deg/s it restarts. Recalibrating with S1 starts only after S1 is let go (Dec 12: pressing / releasing S1 moved the hand during calibration, the bias came out wrong and yaw crept, uncorrected yaw too). After 2 restarts the third attempt is kept anyway, with a note on RTT. |
| Dead zones too small | Default 15 deg left/right/down, 12 deg up (tilting up is harder). Full speed 25 deg beyond the dead zone. |
| Different reach per direction | Range calibration, guided (14 s): 2 s at rest, then 3 s each for LEFT, RIGHT, UP, DOWN with a countdown and the angle reached so far printed on RTT every second. Per direction, dead zone = 40 % of the range (10 to 20 deg), full speed at 85 % of the range. A direction with under 12 deg of range keeps its old values. |
| Pitching adds roll / no diagonals | Round (elliptical) dead zone over both tilts: its half-axes are the per-direction dead zones. Outside it, speed follows the distance past the edge and the cursor travels in the direction of the tilt, so diagonals work. (Dec 11: the old per-axis zones plus the 0.25 cross-axis widening only allowed sideways OR up.) Yaw left/right plus tilt compensation removed the pitch-adds-roll problem. |
| Roll left harder than right | Per-direction gain (see `docs/ble-mouse-latency.md`), and range calibration now handles most of it. |
| Yaw instead of roll | Switchable: RTT key `y`, or `ble_control.py source yaw`. See below. |
| Rest pose | Average of the first 0.3 s after start-up, calibration or recentre. |

## Yaw (turning the hand flat) for left/right

The MPU-6050 has no magnetometer, so yaw is the gyro added up and drifts. First hardware test (Dec 11): left still
for 5 minutes it drifted a long way, and it wandered back and forth while moving. Two layers now hold it:

- **Tilt compensation** (`imu_yaw_rate` in `firmware/src/imu.c`): yaw uses the turn rate about the vertical,
  gyro . up = -gx sin(pitch) + (gy sin(roll) + gz cos(roll)) cos(pitch), so pitching or rolling a tilted hand
  doesn't leak into yaw. (Until Dec 11 evening it was (gy sin roll + gz cos roll) / cos pitch, which blew up with
  the hand pointing up or down, where roll is noise: yaw ran away to ~400 deg.)
  **Dec 14:** "up" is no longer taken from pitch/roll. It is a vector of its own, turned by the gyro every sample
  (exact for any rotation) and pulled towards the accelerometer slowly while moving (5 s) and quickly at rest
  (0.5 s). The complementary filter's pitch/roll step is only right for one axis at a time, so swaying the roll
  back and forth about an axis a little off the sensor X (as a real wrist does) made yaw creep each sway and never
  come back. Sim, 60 s of 1 Hz +-20 deg sway: -17 deg before, 0.3 deg after (0.5-4 deg with strong hand
  acceleration, was -15 to -30). imu_live.py does the same.
  **Dec 14, later:** the person's 9-minute glove run (stab10.csv) still crept ~0.5 deg/s during vigorous wrist
  sways (still ~0 at rest). Adding up gyro . up is not a true angle: circling the wrist (roll and pitch together)
  gathers yaw that never comes back. Yaw now comes from a full attitude quaternion (gyro-turned, accelerometer-
  corrected) and its heading change, which is path-independent. Replaying that run (`tools/replay_yaw.c`): 57 deg at
  the end before, 28 after (some of which may be a real turn at 310-320 s); the 190-300 s sway section went from
  +22 deg to -4. Within 30 deg of pointing straight up/down it falls back to gyro . up.
- **Re-centre at rest** (cursor only, **off by default since Dec 14**, key `e` / `ble_control.py yaw-recentre on`
  / Control `11 01`): the person found the pull back confusing for users, and the drift-corrected yaw alone was
  stable and roughly repeatable on the glove. When on: back at rest (the still check above) with yaw inside the left/right dead
  zone, yaw eases back to 0 (1 s). On the glove a turn and return left 4-9 deg (gyro scale error, ~3 % on the
  MPU-6050); this stops it adding up over many turns. A held or slow turn is never pulled back, and inside the
  dead zone the cursor doesn't move anyway. imu_live.py's yaw doesn't do this (it shows the raw repeatability);
  the `# live` yaw= does.
- **Spike guard**: a gyro sample near the +-500 deg/s limit or jumping > 250 deg/s in 10 ms is not integrated.
- **Limit**: yaw past +-90 deg from the rest pose for 1 s is a safety stop (not clamped: clamping lost the excess
  and moved the centre).
- **Still-hand bias update**: when all gyro axes stay under 6 deg/s and the accelerometer reads 1 g for 0.5 s,
  yaw holds; if the rate averaged over 0.5 s is also under 1 deg/s (tremor averages out, a slow steady turn
  doesn't), the leftover gyro bias is re-learned (4 s time constant, at most 1.5 deg/s). Slow steady movements are
  integrated, not held: on Dec 11-12 they were held (lost) or learned as bias, so yaw built up after every fast
  turn with a slow return. Small tremor (a few
  deg/s) still counts as still. Simulated: 5 min at rest with 0.8 deg/s bias left after calibration and tremor,
  0.6 deg corrected vs 240 deg uncorrected.

What is left: drift only builds up while the hand keeps moving without a still moment (roughly the bias error
at that time, typically well under 0.5 deg/s) and from gyro scale error on big turns (a few %). Recentre with `c`
if it creeps. `# live` shows `still=1` when the bias update is active and `zbias=` (the learned Z correction).

Yaw is the default for left/right since Dec 11 (on the glove it was steadier than roll or pitch). Key `y` cycles
roll -> yaw -> blend -> roll (`ble_control.py source roll|yaw|blend`, Control command `09 0/1/2`).
Pitch (up/down) is the same in all modes.

## Blend: turn and roll together (Dec 14)

In plain words: there are two ways to point the hand sideways. **Turning** it (like waving "no" with a flat hand,
yaw) is quick and easy but measured only by the gyro, so it can slowly creep. **Rolling** it (like turning a
doorknob, roll) is measured against gravity, so it never creeps, but it is harder to hold, especially to the left.
Blend mixes them: left/right = a x roll + (1 - a) x (quick part of the turn), with a = 0.85 by default (Dec 14:
on the glove roll was steadier than yaw, so roll does most of the work and the turn adds a little quick response).

- **Less effort:** with a = 0.5, half a turn plus half a roll reaches the same speed as a full one of either, so
  neither the forearm nor the wrist has to go far. With a = 0.85 it is mostly roll.
- **Like a complementary filter:** the turn gives the fast, responsive part; a turn that is *held* fades out over
  the fade time (default 2 s), so for a long sideways move the person rolls the wrist instead, which never drifts.
  Yaw creep can't pile up. Unlike a textbook complementary filter, roll is not slowed down (that would add seconds
  of delay), and turning back after a held turn never throws the cursor the other way.
- **Settings** (RTT keys / `ble_control.py blend` / Control command `0E fade weight`):
  - `t` / `T`: fade time -/+0.5 s. 0 = never fades: a plain weighted mix, which then carries (1 - a) of any
    yaw creep (15 % at a = 0.85); with the fade on, creep fades out too.
  - `w` / `W`: roll share a -/+0.05 (0 = all turn, 1 = all roll). `ble_control.py blend -a 0.85`.
  - The left/right dead zones, full-speed tilt and gains (`l L r R`) apply to the sum, so a lopsided wrist is
    tuned the same way as before. The neutral pose (start-up / `c`) takes out the roll rest angle (~-10 deg).
- Not handled: pitch leaking into roll on a bent wrist; if tilting up also moves the cursor sideways in blend,
  lower a.
- **Seeing it:** imu_live.py's bottom chart shows the roll part, the yaw part and their sum, worked out the same way
  on the PC, and the board's own `side=` (from the `# live` line) as black dots.

## Speed curve (Dec 14)

How fast the cursor goes as the hand tilts past the dead zone. m = how far past the dead zone, as a fraction of the
full-speed tilt (0 at the edge of the dead zone, 1 at full speed). Speed = max speed x f(m), same sign as the tilt
(so left still goes left). Every curve reaches max speed at full tilt; they differ in between:

| Curve (key `v` cycles) | f(m) | Half way past the dead zone (1200 max) |
|---|---|---|
| linear | m | 600 counts/s |
| power 1.5 (default, unchanged since Dec 10) | m^1.5 | 424 |
| squared | m^2 | 300: slow and precise near the dead zone, fast at full tilt; tremor left near the zone is squashed most |
| mix | 0.5 m + 0.5 m^2 | 450: precise but less sluggish than squared |

Writing it as max speed x (m)^2 instead of 0.5 k^2 means only the max speed needs tuning: the constant comes out of
the units. Bluetooth: `ble_control.py curve linear|pow15|squared|mix`, Control command `0F 0..3`.

## Seeing yaw

- RTT `# live` line: `yaw=` is the board's cursor yaw (turning right +), drift-corrected, no pull-back: a held turn stays. It is updated in roll mode too.
- `tools/imu_live.py`: yaw is drawn with pitch and roll and saved in the CSV. This one is
  corrected the same way as the board, next to the uncorrected gz sum for
  comparison (CSV `yaw_deg`, `yaw_raw_deg`). Press `z` in the plot window to zero both.

## Up / down direction

On the glove, tilting the hand up reads as negative pitch, so up/down is inverted by default (hand up = cursor up).
RTT key `i`, Control 0D or `ble_control.py invert-y off` flips it. The up/down dead zones and gains belong to the
cursor direction (the 12 deg "up" zone is for moving the cursor up), so they follow the swap.

## Stopping the mouse from the glove

- **Double press S1** (two short presses within 0.6 s): mouse stops (one report releases all buttons, then
  nothing). Double press again: recentres (hold still 0.3 s) and resumes. A recording countdown started by the
  first press is cancelled.
- **Safety stop**: if yaw sits at its +-90 deg limit for 1 s, or the cursor runs at full speed for 10 s (4 s until Dec 14), movement
  stops and RTT says `# CURSOR SAFETY STOP`. Resting the hand for 2 s recentres and resumes by itself (or key `c` / double press S1).

## Clicks and scroll from the FSRs / flex sensors

Off at start-up, so the mouse is movement-only until the sensors are wired: on Dec 11 the unconnected ADC pins
clicked and scrolled at random. Turn them on with RTT key `a` (again = off) or `ble_control.py analog on`.
The `# CURSOR clicks/scroll` line shows ON/OFF and which inputs are ignored as unconnected.

When on, each input needs: past its threshold (FSR 500 press / 300 release, flex 2500 / 2200 or its calibrated
values: hysteresis) for
30 ms (3 samples) in a row, and a steady reading. A pin whose value jumps around from sample to sample (average
change above 40 counts, clipped at 100 per sample) is marked unconnected and ignored until it reads steady again
(below 15); a sudden burst of noise also blocks new presses. After turning them on, each input must read steady
for about 0.3 s before it can click.
A change in the same direction as the sample before (the ramp of a press) counts only a quarter, so fast double and
triple clicks are not mistaken for a loose wire (Dec 16).

### Flex calibration (key `b`, Dec 16)

Cheap flex sensors differ a lot (250 kΩ to 1 MΩ straight, about half that bent), so one fixed threshold can't fit
them all. Give each sensor a divider resistor of about 0.7 × its straight resistance and 100 nF from the pin to GND,
then press RTT key `b` (or `ble_control.py flexcal`): 3 s fingers **straight**, then 3 s **bent** (a loose fist,
FSRs not pressed), following the `# FLEX` lines. The cursor stays still and nothing clicks meanwhile. Each finger
then counts as bent past 60 % of the way from its straight to its bent reading and straight again below 40 %, either
direction. Flex readings go through a median of 5 samples first (20 ms), so a single drop to 0 is ignored, and a
small but steady swing is accepted (the Dec 16 glove with 10k resistors: 0-10 straight, 40-80 bent; the `# FLEX`
line then suggests a bigger resistor). A finger is switched off, with the reason on its `# FLEX` line, only if
straight and bent differ by less than 25 counts or the bent reading keeps falling back to straight or 0 (more than
30 % of the time: a loose contact). Kept in RAM only: after a reset, press `b` again.

## On connecting: defaults or recalibrate

    C:\Python314\python.exe tools\ble_control.py --address <addr> setup

asks "Keep the default settings [Enter] or recalibrate for this person [r]?". `r` runs the gyro calibration (rest
the hand about 4 s), takes the rest pose, then prompts LEFT, RIGHT, UP, DOWN (3 s each, same timing as the board). The board prints the result:

    # RANGE done: L/R/U/D 22/35/18/30 deg ...
    # CURSOR L/R/U/D dead zone 10/14/10/12 deg, full speed +9/16/5/14 deg, gain 1.00/1.00/1.00/1.00

Without a PC tool: RTT key `k` starts the range calibration (14 s, follow the `# RANGE` lines), holding S1 for 2 s recalibrates the gyro.
Settings are kept until the board restarts (no flash storage). Good values can be made the defaults at the top
of `firmware/src/cursor.c`.

## Test steps

1. Flash, open RTT Viewer. At start-up, hold the hand roughly still: it should calibrate on the first try even
   with some tremor, then print two `# CURSOR` lines (roll, dead zones 15/15/12/15).
2. Pitch up and down about 30 deg: the cursor should not drift sideways.
3. Press `k` and follow the prompt (or run `setup` and answer `r`). Check that the `# RANGE done` numbers look
   like your reach and that the new dead zones feel right.
4. Press `y` for yaw, turn the hand left and right. Then leave the hand at rest for a minute: the cursor should
   not creep. `y` again goes back to roll.
5. Fine-tune with `L`/`l`, `R`/`r`, `U`/`u`, `D`/`d` (gain) or `ble_control.py zones --up 10` (dead zone).

All of this is cloud-built and unit-tested (`tests/test_cursor.c` 44 checks, `tests/test_imu.c`), not yet run on
the glove. RAM 38.2 of 40 KiB.

## Rest pose: clutch and rest follow (Dec 14)

The rest pose (where the hand is when the cursor should stand still) can drift as the person relaxes or shifts.

- **Clutch** (decided Dec 14): while the clutch is held the cursor doesn't move; when it is let go, the pose the
  hand is in becomes the new rest for pitch, roll and yaw (the next 0.3 s averaged, as a recentre). The person
  chooses when, so nothing moves by surprise. Today's trigger: RTT key `h` (first press holds, second lets go),
  `ble_control.py clutch hold|release`, Control `12 01/00`. The glove gesture for it is still to be chosen.
- **Rest follow** (option, off at start-up; key `f`, `ble_control.py rest-follow on`, Control `13 01`): while the
  hand is still *and* inside the dead zone, the rest eases to the current pose (3 s). A tilt held on purpose to move
  the cursor is outside the dead zone, so it never becomes the rest. (Resetting rest on every `still=1` would do
  exactly that, which is why it isn't done.)
- `c` / Bluetooth recentre stays as the manual way.
