# Sun Dec 13: tremor filters (Python, then C on the board)

Three filters for pitch/roll at 100 Hz, from the team's Finger Piano report (2.4.2-2.4.4), all set to the
same **4 Hz** bandwidth so they compare fairly:

| filter | setting | 6 Hz gain | delay at 0.5 Hz | 10 deg step 50 % / 90 % | overshoot |
|---|---|---|---|---|---|
| moving average | N = 11 | -7.4 dB | 50 ms | 50 / 90 ms | 0 % |
| Butterworth (2nd order) | fc = 4 Hz | -7.9 dB | 57 ms | 60 / 110 ms | 4 % |
| Kalman, constant velocity | q = 2.5 deg^2/s^3, r = 0.01 deg^2 | -6.7 dB | 18 ms | 30 / 70 ms | 19 % |

(theory, from `tools/tremor_eval.py`). The trade-off: the Kalman filter starts the cursor fastest
(about 9 ms after the hand leaves a 6 deg dead zone vs ~50 ms for the others) but cuts 6 Hz tremor a little less
and overshoots on sudden moves; Butterworth cuts most. `--sweep` also shows 3 Hz and 5 Hz versions
(e.g. Kalman at 5 Hz bandwidth: 9 ms delay at 0.5 Hz, -4.6 dB at 6 Hz; Butterworth at 3 Hz: -12.5 dB, 77 ms).

Files: Python `tools/tremor_filters.py`, C `firmware/src/tremor_filter.c/.h` (same maths, same defaults).

## 1. Offline evaluation (Python, no board)

```
pip install numpy matplotlib
python tools/tremor_eval.py                 # all data/dataset/**/*.csv + a SIMULATED movement record
python tools/tremor_eval.py --sweep         # + 3 Hz and 5 Hz versions of each filter
python tools/tremor_eval.py rec1.csv rec2.csv --tremor-amp 3
```
Adds a synthetic 6 Hz, 2 deg tremor to the recorded angles and writes to `results/tremor/`:
`summary.md` (table for the report), `summary.csv`, `freq_response.png` (gain + group delay),
`step_response.png`, `example_trace.png`, `tradeoff.png` (delay vs 6 Hz attenuation).
Use real tilt recordings (data/dataset/tilt_*) once recorded; the simulated record is labelled SIMULATED.

Bode plots (magnitude, phase, group delay) and the exact transfer functions: `python tools/bode_plots.py`
(-> `results/bode/`).

Look at any recording raw vs filtered:
```
python tools/plot_filters.py val_rtt.csv                       # window with raw + all three filters
python tools/plot_filters.py data/dataset/rest/rest_rep1.csv --add-tremor 6 2 --save rest_filtered.png
```
Live: `python tools/imu_live.py --filter all` (Python filters on the live stream; `--demo` works without a board).

## 2. C on the board

The board filters the complementary-filter angles every sample and sends input + output + mouse report +
CPU cycles on RTT channel 2 (38-byte packet, `firmware/src/tf_packet.h`). Default method: Butterworth.
Switch at run time: `python tools/imu_live.py --method kf` (or `none` / `ma` / `bw`), or type
`0`/`1`/`2`/`3` in J-Link RTT Viewer's terminal, or set `g_tremor_method_req` in Live Watch.
Compile-time default: `TREMOR_DEFAULT_METHOD` in `firmware/src/tremor_filter.h`.

**C = Python on the PC** (any machine with cc/gcc/clang; the cloud run of this PR passed, max difference 2e-4 deg):
```
python tools/check_tremor_c.py
```
**C = Python on the board** (about 1 min per filter, move the hand):
```
python tools/imu_live.py --no-plot -d 60 --out-csv out_kf.csv --method kf
python tools/imu_live.py --no-plot -d 60 --out-csv out_bw.csv --method bw
python tools/imu_live.py --no-plot -d 60 --out-csv out_ma.csv --method ma
python tools/check_tremor_board.py out_kf.csv out_bw.csv out_ma.csv
```
PASS = max |board - Python| < 0.001 deg. The same command prints **CPU cycles per sample** (DWT counter) for the
filter and the cursor code, mean / max, in us at 200 MHz and as % of the 10 ms period (Mon Dec 14 CPU-load item).
Live: `python tools/imu_live.py --filter all --board-filter` overlays the board's own output (dashed).
The `# proc` line on RTT channel 0 shows method, worst cycles and the current mouse report once a second.

Memory (Mon Dec 14 item): fw dec13-v1 uses about 37.2 of 40 KB RAM. Biggest users: 8 KB heap (the BLE/GTL
driver mallocs its messages from it), 8 KB RTT channel 0 text buffer (sized for the 100 Hz recording D lines),
4.1 KB GTL message pool, 4 KB RTT channel 1 packets, 4 KB main stack, 1.5 KB RTT channel 2, ~0.3 KB filter state.
The unused 2 KB UART text queue is now 16 bytes while Bluetooth is on. After the ML recordings are done,
RTT channel 0 can drop to 4 KB (`BUFFER_SIZE_UP` in `firmware/src/SEGGER_RTT/SEGGER_RTT_Conf.h`) for 4 KB more.
