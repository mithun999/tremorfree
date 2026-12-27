# Auto notch: Kalman + a tremor notch that switches on only with tremor (Dec 16)

**What it does.** The default tremor filter is now the 4 Hz Kalman (key 3). In front of it sits a notch (Q = 1, about
3-8 Hz wide) that fades in over 0.5 s when tremor is detected, follows the measured tremor frequency, and fades out
when the tremor stops. Without tremor the cursor has the Kalman's short delay (6 ms at 0.5 Hz, 21 ms at 1 Hz); with
tremor it gets the notch's stronger tremor removal (about 40-55 ms delay while it is on).

**Detector.** Uses the rehab score's 2 s windows (firmware/src/ml_score.c, a new one every second): gyro RMS in 3.5-7.5 Hz and
that band's share of all gyro power.
- on: tremor-band RMS >= 8 deg/s and share >= 0.30 (one window, so 2 s after tremor starts at the latest)
- off: RMS < 4.8 deg/s or share < 0.20 for 2 windows in a row (hysteresis, so it does not flicker)
- notch centre = the window's mean tremor-band frequency, clamped to 3.5-7.5 Hz, retuned when it moves > 0.1 Hz
Settings: `TREMOR_NOTCH_*` and `TREMOR_DET_*` in firmware/src/tremor_filter.h.

## Results on real tremor (PADS, tools/auto_notch_eval.py)

Same test as analysis/pads-eval (219 PADS records with tremor, added to synthetic movement). The detector sees the
PADS gyro plus the synthetic movement's rotation rate, as the glove's gyro would.

Threshold choice (share of time the notch is on, 3752 records; "no tremor" = below the 0.5 deg rule):

| T_on deg/s | share_on | tremor records | no-tremor records | healthy |
|---|---|---|---|---|
| 5 | 0.3 | 87 % | 6 % | 1 % |
| **8** | **0.3** | **85 %** | **3 %** | **0 %** |
| 10 | 0.4 | 80 % | 2 % | 0 % |
| 15 | 0.3 | 81 % | 1 % | 0 % |

Full table: run `tools/auto_notch_eval.py OUT`.

| Filter | Tremor left | Cursor error k = 1 / 2 / 4 (deg) | Worse than no filter (k = 2) | Added error, healthy hand k = 1 / 2 |
|---|---|---|---|---|
| none | 0 dB | 1.14 / 1.14 / 1.14 | - | 0.03 / 0.03 |
| Kalman 4 Hz | -4.3 dB | 0.95 / 0.70 / 0.65 | 13 | 0.60 / 0.19 |
| Kalman + notch always on (4.8 Hz) | -13.1 dB | 1.16 / 0.53 / 0.31 | 0 | 1.11 / 0.45 |
| **Kalman + auto notch (this)** | **-15.0 dB** | 1.05 / **0.50 / 0.30** | 17 | **0.60 / 0.19** |
| auto notch fixed at 4.8 Hz | -12.7 dB | 1.08 / 0.54 / 0.33 | 16 | 0.60 / 0.19 |

The notch was on 87 % of the time in the tremor records and 0 % in 60 healthy ones, so a healthy hand gets exactly
the Kalman. The 17 "worse" records are mostly the first seconds before the detector switches on and switch-over
moments. Limits: PADS is a wrist watch, the glove is on the hand; the movement is synthetic; thresholds come from the
same data they are scored on.

The C code matches the Python model to 4e-5 deg on 3 PADS records (same inputs, float32 vs float64).

## Using it on the board

- RTT key `N` cycles off -> auto -> on; Bluetooth Control `16 m` (0 off, 1 auto, 2 on); `python tools/ble_control.py notch auto|on|off`.
- It acts only with the Kalman method (key 3, the default now). Other methods are unchanged.
- Once a second the `# ml` RTT line shows `trem=<RMS> dps <freq> Hz notch=<mode> ON|off <centre> Hz`.
- Cost: RAM +88 B (40 550 of 40 960 B in the Debug build), one biquad per axis per sample.

## How to test (glove on, RTT Viewer open)

1. Flash, keep still for calibration. `# FILTER method=kf (3)` at start; `# ml ... notch=auto off`.
2. Hand still on the table for 5 s: `trem=` stays low (well under 8 dps), notch `off`.
3. Shake the hand at about 5 Hz (small fast wrist shake) for 5 s: within 1-2 s `notch=auto ON` and the centre follows
   your shake frequency; the cursor shakes less than with `N` set to `off`.
4. Stop shaking: after about 2-3 s `off` again, the cursor feels as quick as before.
5. Normal cursor use (slow and fast moves, no shake): the notch should stay `off`. If it switches on during normal
   moves, raise `TREMOR_DET_ON_DPS` (10 or 15 also scored well).
6. Attenuation test: the j/J/n test sine is added to the angles only (not the gyro), so auto stays off; press `N`
   until `mode=on` to measure Kalman + notch.
