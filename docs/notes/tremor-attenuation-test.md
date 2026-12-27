# Measuring tremor attenuation at 6 Hz on the board

Goal: a **measured** number, in dB, for how much each tremor filter reduces a 6 Hz tremor on the real board,
plus a plot for the report. Branch `tremor-attenuation-test` (built on PR 14, `yaw-roll-blend-cursor`).

## Why a test sine

A hand can't shake at exactly 6 Hz with a steady size, and we have no patient recordings. So the firmware can add
a known tremor, `2 deg x sin(2 pi f t)`, to pitch and roll **just before the tremor filter**. Everything else is
real: the real sensor, the real noise, the real C filters running at 100 Hz on the RA6E2. Since we know the
exact frequency, the analysis can pick out that frequency in the raw angle and in the filtered angle and compare:

    gain (dB) = 20 x log10(filtered amplitude / raw amplitude)     -6 dB = half left, -20 dB = a tenth left

A real hand shake is still useful as a second check (step 4), it's just less repeatable.

## Keys (J-Link RTT Viewer terminal, or `imu_live.py --tremor-test`)

| Key | What it does | Time |
|---|---|---|
| `j` | 6 Hz on moving average, Butterworth, Kalman, WFLC in turn, 10 s each, then back to your filter | 40 s |
| `J` | 3, 4, ... 12 Hz (8 s each) on the same 4 filters | 5.5 min |
| `n` | 6 Hz on the current filter until `n` again (to watch it in the live plot) | - |
| `j` / `J` / `n` / `0`-`4` while a test runs | stops it | |

The board prints `# TEST 6.0 Hz sine 2 deg on filter kf` at each step and `# TEST done` at the end. The OUT
packet (RTT channel 2) marks every sample with the test frequency (byte 5, was "reserved"), so the analysis knows
which part is which. The test adds 12 bytes of RAM.

## Steps

1. **Flash** the `tremor-attenuation-test` firmware as usual. Close J-Link RTT Viewer (it can't share the J-Link
   with Python).
2. **Put the glove flat on the table and leave it still** until calibration is done (LED1 slow blink).
   Optional: double press S1 so the cursor doesn't wobble during the test (the filters keep running).
3. **Run the 6 Hz test** (about 45 s, stops by itself):

       python tools/imu_live.py --no-plot --out-csv att_6hz.csv --text-log att_6hz.txt --tremor-test 6hz

   Optional, for the frequency plot (about 5.5 min):

       python tools/imu_live.py --no-plot --out-csv att_sweep.csv --tremor-test sweep

4. **Optional real-hand check**: glove on, filter WFLC, shake your wrist as fast and as evenly as you can for ~20 s
   (aim for about 6 Hz; the script finds the actual frequency):

       python tools/imu_live.py --no-plot -d 25 --out-csv shake_wflc.csv --method wflc

   Repeat with `--method kf` (and `bw`, `ma`) if you have time, so you can compare.
5. **Analyse**:

       python tools/tremor_attenuation.py att_6hz.csv att_sweep.csv shake_wflc.csv

   It prints the table and writes `results/attenuation/`:
   - `attenuation.md` and `attenuation.csv` - the table for the report
   - `attenuation_6hz.png` - bars per filter, measured vs theory
   - `attenuation_sweep.png` - gain vs frequency, measured dots vs theory lines (with the sweep file)
   - `attenuation_traces.png` - 1.5 s of raw vs filtered pitch for each filter at 6 Hz

## Reading the table

- **Measured on board**: the number for the report.
- **Python, same input**: the Python copy of the filter run on the exact input the board saw. Should match the
  board to about 0.1 dB for MA / BW / KF. For the WFLC it can differ a little, because Python starts it fresh at
  each step while the board keeps it running.
- **Theory**: from the filter's transfer function (same as the Bode plots): -7.4 / -7.9 / -6.7 dB for MA / BW / KF.
  The WFLC adapts to the tremor, so it has no fixed transfer function; the simulation showed far more than 20 dB.
- **Movement delay 0.5 / 1 Hz**: how far the filtered angle lags an intended, slow hand movement (with a 6 Hz
  tremor on top), from the Python copy of the filter. **This is the filter delay to quote**, and to add to the
  Bluetooth latency for the end-to-end figure. WFLC + Kalman 8 Hz: about 4 ms at 0.5 Hz, 6 ms at 1 Hz.
- **Lag of leftover 6 Hz**: the phase lag of the bit of tremor that gets through. It says nothing about how the
  cursor feels, and once the tremor is removed (below -20 dB) it is just the lag of noise, so it shows "n/a".
- Expect the board's WFLC number to be smaller than the simulation (around -30 to -50 dB instead of -55), because
  real sensor noise sets a floor. Anything beyond -20 dB means more than 90 % of the tremor is gone.

## Try it without the board

    python tools/tremor_attenuation.py --simulate sim_6hz.csv --test 6hz
    python tools/tremor_attenuation.py sim_6hz.csv --out results/attenuation_sim

Simulated files are marked, and every title and the report then say "SIMULATED".
