#!/usr/bin/env python3
"""Dec 13: check the board's C tremor filter against Python, and report its CPU cost. Needs fw dec13-v1+.

Record ~1 minute per filter (move the hand; the method is switched from the PC by --method):
    python tools/imu_live.py --no-plot -d 60 --out-csv out_kf.csv --method kf
    python tools/imu_live.py --no-plot -d 60 --out-csv out_bw.csv --method bw
    python tools/imu_live.py --no-plot -d 60 --out-csv out_ma.csv --method ma
(or one long run while typing 1 / 2 / 3 in J-Link RTT Viewer... but RTT Viewer and imu_live.py can't run
together, so the --method way is easier). Then:
    python tools/check_tremor_board.py out_kf.csv out_bw.csv out_ma.csv

Each output packet carries the filter input (the board's complementary-filter angle, float32) and output.
Python re-runs the same filter on the same input from every restart of the board's filter and compares.
After lost packets Python restarts and the next 300 samples (3 s, until the filters forget) are not compared.
PASS = max |board - Python| < 0.001 deg.

Also printed: CPU cycles per sample for the tremor filter (pitch + roll) and the cursor mapping, as
mean / max, in us at 200 MHz and as % of the 10 ms sample period (= CPU load of that step).
"""

import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402
import tfpacket as tp  # noqa: E402

TOL_DEG = 1e-3
SETTLE = 300
CPU_HZ = 200e6


def load(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: (float(v) if k in ("pitch_in", "roll_in", "pitch_out", "roll_out") else int(v))
                         for k, v in r.items()})
    return rows


def check(rows):
    per_method = {}
    fp = fr = None
    cur_m = None
    skip = 0
    prev = None
    for r in rows:
        if not r["flags"] & tp.OUT_FLAG_IMU:
            fp = None
            prev = r
            continue
        m = tp.METHOD_NAMES[r["method"]]
        gap = prev is not None and ((r["seq"] - prev["seq"] - 1) & 0xFFFF) != 0
        prev = r
        if r["flags"] & tp.OUT_FLAG_RESTART or fp is None or m != cur_m or gap:
            exact = bool(r["flags"] & tp.OUT_FLAG_RESTART)
            fp, fr, cur_m = tf.make(m), tf.make(m), m
            skip = 0 if exact else SETTLE
        py_p, py_r = fp.step(r["pitch_in"]), fr.step(r["roll_in"])
        st = per_method.setdefault(m, {"n": 0, "dmax": 0.0, "fc": [], "cc": []})
        st["fc"].append(r["filt_cyc"])
        st["cc"].append(r["cursor_cyc"])
        if skip:
            skip -= 1
            continue
        d = max(abs(py_p - r["pitch_out"]), abs(py_r - r["roll_out"]))
        st["n"] += 1
        st["dmax"] = max(st["dmax"], d)
    return per_method


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    merged = {}
    for path in sys.argv[1:]:
        rows = load(path)
        print(f"{path}: {len(rows)} output packets")
        for m, st in check(rows).items():
            t = merged.setdefault(m, {"n": 0, "dmax": 0.0, "fc": [], "cc": []})
            t["n"] += st["n"]
            t["dmax"] = max(t["dmax"], st["dmax"])
            t["fc"] += st["fc"]
            t["cc"] += st["cc"]
    ok = bool(merged)
    print(f"\n{'filter':6s} {'compared':>8s} {'max |board-Python|':>19s}   filter cycles mean/max (us, % of 10 ms)"
          "   cursor cycles mean/max")
    for m in tf.METHODS:
        if m not in merged:
            continue
        st = merged[m]
        good = st["n"] > 0 and st["dmax"] < TOL_DEG
        ok &= good or m == "none"
        fm, fx = sum(st["fc"]) / len(st["fc"]), max(st["fc"])
        cm, cx = sum(st["cc"]) / len(st["cc"]), max(st["cc"])
        print(f"{m:6s} {st['n']:8d} {st['dmax']:15.2e} deg {'PASS' if good else 'FAIL'}"
              f"   {fm:6.0f}/{fx:5d} ({fx / CPU_HZ * 1e6:5.2f} us, {fx / CPU_HZ / 0.01 * 100:.3f} %)"
              f"   {cm:5.0f}/{cx:5d}")
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
