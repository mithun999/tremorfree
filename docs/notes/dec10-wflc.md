# Dec 10: WFLC adaptive tremor canceller (Python study)

Question: can a WFLC (weighted-frequency Fourier linear combiner), which tracks the tremor frequency, reach the
20 dB tremor cut that the Kalman (about 7 dB at 6 Hz) misses, without the delay of a wide fixed notch?

Code: `tools/wflc.py` (filter, per-sample, C-like), `tools/wflc_eval.py` (test, plots in `results/wflc/`).

**Caveat:** there are no tremor recordings and no real tilt recordings yet (`data/dataset/` has 30 s at rest only).
The voluntary movement is the simulated minimum-jerk tilts from `tremor_eval.py`; the tremor is synthetic.
Every number below is from simulation.

## How it works

1. **WFLC** looks only at the tremor band (3-14 Hz band-pass) and fits a sine there, adapting amplitude and
   frequency every sample. Slow tilts do not reach it, so it locks to the tremor frequency (within about
   0.05 Hz on the drifting test).
2. **Canceller** subtracts a sine at that frequency from the raw angle. With the frequency fixed this is exactly
   a notch (width about 0.64 Hz); because it follows the tremor it can be this narrow, so slow movement passes
   almost untouched.
3. **Safety:** the canceller only runs while a sine explains at least half of the band power and the frequency is
   above 3.45 Hz. Otherwise it fades out (about 0.5 s) and the output is the raw angle. Its correction is also
   limited to 1.5 times the tremor amplitude the WFLC sees. With no tremor the output equals the input exactly
   (0.00 deg change on the simulated tilts).
4. Followed by the existing Kalman filter (4 Hz as now, or 8 Hz since the WFLC already removes the tremor).

## Results (simulated tilts + synthetic tremor, 2 records x 60 s)

| method | 6 Hz dB | worst 4-10 Hz dB | drift dB | chirp dB | to -20 dB ms | lag ms | dead-zone onset ms | cursor err deg | cursor err, no tremor deg |
|---|---|---|---|---|---|---|---|---|---|
| Kalman 4 Hz | -6.9 | -4.3 | -6.7 | -8.1 | never | 29 | 20 | 0.85 | 0.52 |
| Kalman + notch 6 Hz Q=2 | -41 | -5.5 | -21.9 | -11.2 | 230 | 43 | 40 | 0.71 | 0.69 |
| Kalman + notch 6 Hz Q=1 | -41 | -8.0 | -27.4 | -14.0 | 170 | 56 | 50 | 0.88 | 0.87 |
| WFLC + Kalman 4 Hz | -39.9 | -22.8 | -30.4 | -30.3 | 1825 | 32 | 20 | 0.86 | 0.52 |
| WFLC + Kalman 8 Hz | -37.9 | -21.6 | -25.0 | -25.3 | 2180 | 8 | 0 | 0.63 | 0.14 |

- dB = tremor left in the output (lock-in on the true tremor phase; about -40 dB is the floor of the measure).
- drift = 6 Hz +-1.5 Hz wandering, 1-3 deg; chirp = 3 to 12 Hz sweep over 60 s.
- to -20 dB = median time after tremor starts (6 Hz bursts, 4 s on / 4 s off) until it stays below -20 dB.
- lag = delay of the tilt with tremor present; cursor err = RMS(output - true tilt).

![tremor left vs frequency](../../results/wflc/residual_vs_freq.png)
![drift trace](../../results/wflc/drift_trace.png)
![bursts](../../results/wflc/bursts.png)

## Findings

- **Steady tremor: WFLC meets the 20 dB target from 4 to 10 Hz**, and on drifting or sweeping tremor (25-30 dB).
  A fixed 6 Hz notch reaches 20 dB only close to 6 Hz: at 5 and 7 Hz it gives 10-18 dB.
- **Delay: WFLC itself adds about 3 ms** (Kalman 4 Hz 29 ms -> WFLC + Kalman 4 Hz 32 ms). The fixed notch adds
  14 ms (Q=2) or 27 ms (Q=1). WFLC + Kalman 8 Hz gives 8 ms lag and the lowest cursor error.
- **Weak spot: start-up.** It needs about 2 s to lock after tremor starts, longer if the hand was moving
  just before (the third burst in the plot briefly made the tremor *worse*, +5 dB, while locking on). When the
  tremor stops suddenly, a fading "ghost" wobble stays for about 0.5 s. Steady tremor (the usual case) is fine.
- Fails at 3 Hz (band edge by design, to keep slow tilts out) and weakens above 10 Hz (-14 to -17 dB at 11-12 Hz).
- Board cost (estimate, not built): about 15 floats of state (~60 B RAM), one sinf/cosf pair and ~40
  multiply-adds per axis per sample, so roughly 0.5-1 k cycles for pitch + roll at 100 Hz (well under 1 % CPU).
  RAM fits the 37/40 KB budget.

## Settings (tools/wflc.py)

mu_w 0.02 (amplitude), mu_f 0.0015 (frequency, power-normalised), mu_c 0.02 (canceller, notch 0.64 Hz),
gate 0.15 deg RMS, fit ratio 0.5, band 3-14 Hz (two 2nd-order high-pass sections + one low-pass),
power averaging 0.03 per sample (~0.33 s), frequency 3-13 Hz. A larger mu_c (0.03-0.04) cancels a little more
and locks a little faster but adds lag and cursor error.

## C port (fw dec11-wflc, on top of dec11-ble / PR 9)

- `firmware/src/tremor_filter.c/.h`: new method `TREMOR_WFLC = 4` ("wflc") = WFLC canceller + Kalman 8 Hz, **default on**.
  Same maths and settings as `tools/wflc.py`; `TREMOR_WFLC_*` and `TREMOR_KF8_Q` in the header.
- Switch like the others: RTT key `0`-`4`, `python tools/imu_live.py --method wflc`, BLE control
  `python tools/ble_control.py method wflc` (cmd `04 04`), or `g_tremor_method_req = 4` in Live Watch.
- Extra RTT line once a second while it runs: `# wflc f_hz=<pitch>,<roll> on=<0/1>,<0/1>` (tracked tremor
  frequency, canceller on).
- Python side: `tremor_filters.make("wflc")`, so `imu_live.py --filter wflc`, `check_tremor_board.py` and
  `tfpacket` know it.
- PC check: `python tools/check_tremor_c.py` builds the C with the PC compiler and compares it with Python on
  12000 samples (dataset + steps + 60 s simulated tilts with drifting and sweeping tremor):
  max |C - Python| = 4e-5 deg, PASS. Unit test: 6 Hz pure tremor -52.8 dB.
- Cloud build (ATfE 21.1.1, Debug): builds clean; RAM 37.8 of 40 KiB (+0.4 KiB: `g_tremor` 748 B).
- CPU cycles: **not measured yet** (needs the board). Expected roughly 1-2 k cycles for pitch + roll
  (two `sinf`/`cosf` pairs dominate), i.e. under 10 us at 200 MHz. Read it from `filt_cyc max` in the `# proc`
  line or from `check_tremor_board.py`.

## Flash and test (Fri Dec 11)

1. Build and flash as usual (e2 studio / VS Code). RTT Viewer: the `# FILTER method=wflc (4)` line at start,
   then `# proc filter=wflc ...` and `# wflc f_hz=... on=...` once a second. Close RTT Viewer before step 3.
2. Hold still: `on=0,0` (canceller off, output = input, then Kalman 8 Hz). Shake the hand at a steady rhythm:
   within about 2 s `on=1` and `f_hz` shows your shake frequency. The cursor should stay calm while shaking.
3. Record a 30 s deliberate-shake clip (board on USB, J-Link):

       python tools/imu_live.py --no-plot -d 30 --method wflc --csv shake1.csv --out-csv shake1_out.csv --text-log shake1.txt

   Suggested: 5 s still, then 20 s steady small shake (wrist, as fast as you comfortably can, about 4-8 Hz)
   while slowly tilting up/down, then 5 s still. One clip per hand position is plenty.
4. Board C vs Python, plus cycle counts:

       python tools/check_tremor_board.py shake1_out.csv

5. All methods on the real clip (tremor band 3-14 Hz in vs out, delay of the slow part, WFLC frequency, plot
   `results/wflc/clip_trace.png`):

       python tools/wflc_eval.py --clip shake1.csv

   With no ground truth, "tremor" = whatever the hand did in 3-14 Hz, including the faster part of voluntary
   moves, so dB here will look smaller than in the synthetic table. Compare methods with each other.
6. Live view with every Python filter on the board's data: `python tools/imu_live.py --filter all --board-filter`.

To go back to the previous default, press `2` (Butterworth) or `3` (Kalman) in RTT Viewer, or build with
`-DTREMOR_DEFAULT_METHOD=TREMOR_BW`.

## Not done

- No real tremor data yet: step 3 above is the first real check.
- Start-up (about 2 s to lock, can briefly make tremor worse) and the 0.5 s ghost after an abrupt stop are
  unchanged from the Python study.
