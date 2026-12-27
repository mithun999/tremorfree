#!/usr/bin/env python3
"""Raw vs tremor-filtered pitch/roll for a saved recording (the offline twin of imu_live.py --filter).

    python tools/plot_filters.py run.csv                         # all three filters, opens a window
    python tools/plot_filters.py run.csv --filter kf,bw --save run_filters.png
    python tools/plot_filters.py run.csv --board run_out.csv     # + the board's own C output (imu_live --out-csv)
    python tools/plot_filters.py data/dataset/rest/rest_rep1.csv --add-tremor 6 2   # add a 6 Hz, 2 deg tremor first
    python tools/plot_filters.py run.csv --start 20 --seconds 10                # zoom on 20..30 s

Works with packet CSVs (imu_live.py --csv, ble_receiver.py --csv) and dataset CSVs (rtt_to_csv.py).
The Python filters are tools/tremor_filters.py, the same maths as the board's firmware/src/tremor_filter.c.
"""

import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402
import packet_csv  # noqa: E402

COLORS = {"ma": "#257de0", "bw": "#f47230", "kf": "#00b894"}
NAMES = {"ma": "moving average", "bw": "Butterworth", "kf": "Kalman"}


def load(path):
    """-> (t_s list, pitch list, roll list); NaN where the board was not calibrated."""
    t, p, r = [], [], []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            row = packet_csv.fix_order(row)
            if "pitch_deg" in row:
                t.append(float(row["t_s"]))
                p.append(float(row["pitch_deg"]))
                r.append(float(row["roll_deg"]))
            elif "pitch_cdeg" in row:
                ok = int(row["flags"]) & 0x01 and not int(row["flags"]) & 0x10
                t.append(int(row["t_ms"]) / 1000.0)
                p.append(int(row["pitch_cdeg"]) / 100.0 if ok else math.nan)
                r.append(int(row["roll_cdeg"]) / 100.0 if ok else math.nan)
            else:
                sys.exit(f"{path}: no pitch/roll columns")
    return t, p, r


def filt(method, xs):
    """Run a filter, restarting it after every uncalibrated (NaN) stretch, as the board does."""
    f = tf.make(method)
    out = []
    for x in xs:
        if math.isnan(x):
            f.reset()
            out.append(math.nan)
        else:
            out.append(f.step(x))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--filter", default="all", help="all, or a list like kf,bw")
    ap.add_argument("--board", help="board output CSV from imu_live.py --out-csv, drawn dashed")
    ap.add_argument("--add-tremor", nargs=2, type=float, metavar=("HZ", "DEG"), help="add a synthetic tremor first")
    ap.add_argument("--start", type=float, default=0.0, help="seconds from the start of the file")
    ap.add_argument("--seconds", type=float, help="length of the window shown")
    ap.add_argument("--save", help="save as PNG instead of opening a window")
    args = ap.parse_args()

    methods = ("ma", "bw", "kf") if args.filter == "all" else tuple(m.strip() for m in args.filter.split(","))
    t, pitch, roll = load(args.csv)
    if not t:
        sys.exit("empty file")
    if args.add_tremor:
        hz, amp = args.add_tremor
        pitch = [x + amp * math.sin(2 * math.pi * hz * ti) for x, ti in zip(pitch, t)]
        roll = [x + amp * math.sin(2 * math.pi * hz * ti + 1.0) for x, ti in zip(roll, t)]

    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = t[0]
    tt = [x - t0 for x in t]
    lo = args.start
    hi = lo + args.seconds if args.seconds else tt[-1]
    idx = [i for i, x in enumerate(tt) if lo <= x <= hi]
    sel = lambda v: [v[i] for i in idx]  # noqa: E731

    board = None
    if args.board:
        bt, bp, br = [], [], []
        with open(args.board, newline="") as f:
            for row in csv.DictReader(f):
                if int(row["flags"]) & 0x02:
                    x = int(row["t_ms"]) / 1000.0 - t0
                    if lo <= x <= hi:
                        bt.append(x)
                        bp.append(float(row["pitch_out"]))
                        br.append(float(row["roll_out"]))
        board = (bt, bp, br)

    fig, axs = plt.subplots(2, 1, sharex=True, figsize=(11, 7))
    for ax, name, raw, bcol in ((axs[0], "pitch", pitch, 1), (axs[1], "roll", roll, 2)):
        ax.plot(sel(tt), sel(raw), color="#b0b0b0", lw=1, label="raw (complementary filter)"
                + (" + tremor" if args.add_tremor else ""))
        for m in methods:
            ax.plot(sel(tt), sel(filt(m, raw)), color=COLORS[m], lw=1.8, label=NAMES[m] + " (Python)")
        if board:
            ax.plot(board[0], board[bcol], color="#222222", lw=1.2, ls="--", label="board output (C)")
        ax.set_ylabel(f"{name} (deg)")
        ax.grid(True, alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=5, fontsize=8, frameon=False)
    axs[1].set_xlabel("time (s)")
    fig.suptitle(os.path.basename(args.csv) + ": raw vs tremor-filtered", fontsize=11)
    fig.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=150)
        print(f"Saved {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
