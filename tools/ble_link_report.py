#!/usr/bin/env python3
"""Bluetooth link quality from a ble_receiver.py --csv log: rate, loss, notification timing, relative latency.

    python tools/ble_link_report.py ble_5min.csv                  # prints the numbers
    python tools/ble_link_report.py ble_5min.csv --plot ble_5min.png

Packets that arrived in the same notification share one PC timestamp (pc_time_s). From that:
  packets per notification, time between notifications (inter-arrival), and the "age" of each sample when it
  reached the PC = pc_time - board time, minus the smallest such value in the run. The age shows the
  latency *spread* (batching + link jitter); the fixed part of the latency (and any clock drift between board
  and PC, removed as a straight-line fit) can't be seen without a shared clock.
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import packet_csv as pc  # noqa: E402


def analyse(rows):
    seq = np.array([r["seq"] for r in rows])
    t_board = np.array([r["t_ms"] for r in rows]) / 1000.0
    t_pc = np.array([r["pc_time_s"] for r in rows])
    gaps = ((np.diff(seq) - 1) & 0xFFFF)
    lost = int(gaps[gaps < 0x8000].sum())
    # notifications = runs of equal PC time
    starts = np.r_[0, np.nonzero(np.diff(t_pc) > 0)[0] + 1]
    per_notif = np.diff(np.r_[starts, len(rows)])
    t_notif = t_pc[starts]
    inter_ms = np.diff(t_notif) * 1000.0
    # relative age with clock drift removed
    raw_age = t_pc - t_board
    fit = np.polyfit(t_board - t_board[0], raw_age, 1)
    age_ms = (raw_age - np.polyval(fit, t_board - t_board[0])) * 1000.0
    age_ms -= age_ms.min()
    dur = t_board[-1] - t_board[0] + 0.01
    return {"n": len(rows), "dur_s": dur, "rate": len(rows) / dur, "lost": lost,
            "pc_dur_s": t_pc[-1] - t_pc[0], "drift_ppm": fit[0] * 1e6,
            "per_notif": per_notif, "inter_ms": inter_ms, "t_notif": t_notif - t_pc[0],
            "age_ms": age_ms, "t_board": t_board - t_board[0]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--plot")
    args = ap.parse_args()
    rows = pc.load(args.csv)
    if not rows or "pc_time_s" not in rows[0]:
        sys.exit("needs a ble_receiver.py --csv file (pc_time_s column)")
    a = analyse(rows)
    pn, im, age = a["per_notif"], a["inter_ms"], a["age_ms"]
    print(f"{args.csv}: {a['n']} samples over {a['dur_s']:.1f} s board time ({a['pc_dur_s']:.1f} s PC time)")
    print(f"  rate {a['rate']:.2f} samples/s, lost {a['lost']} ({100 * a['lost'] / (a['n'] + a['lost']):.3f} %)")
    print(f"  notifications {len(pn)}: packets per notification mean {pn.mean():.2f}, "
          + ", ".join(f"{k}: {int((pn == k).sum())}" for k in range(1, int(pn.max()) + 1)))
    print(f"  time between notifications: mean {im.mean():.1f} ms, median {np.median(im):.1f}, "
          f"p95 {np.percentile(im, 95):.1f}, p99 {np.percentile(im, 99):.1f}, max {im.max():.1f} ms")
    print(f"  sample age spread (latency jitter): median {np.median(age):.1f} ms, p95 {np.percentile(age, 95):.1f}, "
          f"p99 {np.percentile(age, 99):.1f}, max {age.max():.1f} ms")
    print(f"  board vs PC clock: {a['drift_ppm']:+.0f} ppm")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(3, 1, figsize=(9, 9))
        sec = np.floor(a["t_board"]).astype(int)
        counts = np.bincount(sec)[:-1] if len(np.bincount(sec)) > 1 else np.bincount(sec)
        axs[0].plot(np.arange(len(counts)), counts, color="#257de0", lw=1.5)
        axs[0].axhline(100, color="#555555", lw=0.8, ls="--")
        axs[0].set_ylim(0, 110)
        axs[0].set_xlabel("time (s)")
        axs[0].set_ylabel("samples received per second")
        axs[0].set_title(f"{a['n']} samples, {a['lost']} lost, {a['rate']:.1f} /s", fontsize=9)
        bins = np.arange(0, max(im.max(), 60) + 2.5, 2.5)
        axs[1].hist(im, bins=bins, color="#257de0", edgecolor="white")
        axs[1].set_yscale("log")
        axs[1].set_xlabel("time between notifications (ms)")
        axs[1].set_ylabel("count (log)")
        axs[1].set_title(f"{len(pn)} notifications, {pn.mean():.1f} samples each on average; "
                         f"median {np.median(im):.1f} ms, max {im.max():.0f} ms", fontsize=9)
        axs[2].hist(age, bins=np.arange(0, age.max() + 2.5, 2.5), color="#00b894", edgecolor="white")
        axs[2].set_yscale("log")
        axs[2].set_xlabel("sample age spread at the PC (ms, relative to the fastest sample)")
        axs[2].set_ylabel("count (log)")
        axs[2].set_title(f"median {np.median(age):.0f} ms, p99 {np.percentile(age, 99):.0f} ms, "
                         f"max {age.max():.0f} ms", fontsize=9)
        for ax in axs:
            ax.grid(True, alpha=0.25)
            ax.spines[["top", "right"]].set_visible(False)
        fig.suptitle(os.path.basename(args.csv) + ": Bluetooth link at 100 Hz", fontsize=11)
        fig.tight_layout()
        fig.savefig(args.plot, dpi=150)
        print("Plot saved:", args.plot)


if __name__ == "__main__":
    main()
