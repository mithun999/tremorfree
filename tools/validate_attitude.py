#!/usr/bin/env python3
"""Dec 12 check 1: does the board compute pitch/roll the way we think it does?

Takes a packet log (raw counts + the board's pitch/roll), recomputes the gyro calibration and the
complementary filter (alpha 0.98) in Python from the raw counts only, and compares with the board.

Record (glove on, move the hand around for 1-2 minutes: tilts, fast turns, rest; also a roll past 90 deg):
    python tools/imu_live.py --no-plot -d 120 --csv val_rtt.csv           (RTT, through the USB cable)
    python tools/ble_receiver.py --seconds 120 --csv val_ble.csv          (Bluetooth)
Then:
    python tools/validate_attitude.py val_rtt.csv
    python tools/validate_attitude.py val_ble.csv --plot val_ble.png

The gyro bias comes from the 200 packets the board sent while calibrating (the last 200 before the first
"calibrated" packet). If the log starts after calibration, give the bias from the RTT "# CAL" line:
    python tools/validate_attitude.py run.csv --bias 12,-40,7
Where packets were lost (seq gap, normal on Bluetooth), Python continues from the board's angle at the next
packet; that sample is left out of the statistics.

PASS = max difference below 0.05 deg on both axes (the packet rounds to 0.01 deg; float32 on the board vs
float64 here adds ~0.001 deg). A bigger difference means the board's maths differs from firmware/src/imu.c as written
(wrong bias, wrong dt, missed samples, ...).
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import attitude as att  # noqa: E402
import packet_csv as pc  # noqa: E402

PASS_MAX_DEG = 0.05


def analyse(rows, bias_override=None):
    """Returns (samples, info). samples: list of (t_s, board_pitch, board_roll, py_pitch, py_roll, used)."""
    filt = att.Complementary()
    bias = bias_override
    uncal = []                 # consecutive calibrating packets (raw gyro)
    prev = None
    was_cal = False
    out = []
    info = {"cal_windows": 0, "biases": [], "reseeds": 0, "no_bias_skipped": 0, "sensor_restarts": 0}
    for r in rows:
        gap = pc.seq_gap(prev, r) if prev else 0
        prev = r
        if r["flags"] & pc.FLAG_NO_IMU:
            uncal = []
            if was_cal:
                info["sensor_restarts"] += 1
            was_cal = False
            filt.reset()       # board: sensor restart -> imu_filter_reset()
            continue
        if not r["flags"] & pc.FLAG_CALIBRATED:
            if gap:
                uncal = []
            uncal.append((r["gx"], r["gy"], r["gz"]))
            uncal = uncal[-att.CAL_SAMPLES:]
            was_cal = False
            filt.reset()
            continue

        board_p, board_r = r["pitch_cdeg"] / 100.0, r["roll_cdeg"] / 100.0
        if not was_cal:
            # First calibrated packet after calibrating (or after a sensor restart that kept the bias).
            if len(uncal) == att.CAL_SAMPLES and bias_override is None:
                bias, spread = att.cal_bias(uncal)
                info["cal_windows"] += 1
                info["biases"].append(bias)
                if max(spread) > att.CAL_MAX_SPREAD:
                    print(f"  note: calibration window spread {spread} > {att.CAL_MAX_SPREAD}: "
                          "some calibration packets were probably lost; bias may be off")
            uncal = []
            was_cal = True
            filt.reset()
        if bias is None:
            info["no_bias_skipped"] += 1
            continue
        a = att.convert(r["ax"], r["ay"], r["az"], r["gx"], r["gy"], r["gz"], bias)
        used = True
        if gap and filt.started:
            filt.set(board_p, board_r)       # samples missing: continue from the board's angle
            info["reseeds"] += 1
            used = False
            py_p, py_r = board_p, board_r
        else:
            py_p, py_r = filt.update(*a)
        out.append((r["t_ms"] / 1000.0, board_p, board_r, py_p, py_r, used))
    return out, info


def stats(samples):
    used = [s for s in samples if s[5]]
    if not used:
        return None
    ep = [s[3] - s[1] for s in used]
    er = [att.wrap180(s[4] - s[2]) for s in used]
    rms = lambda e: math.sqrt(sum(x * x for x in e) / len(e))  # noqa: E731
    return {"n": len(used), "pitch_max": max(abs(x) for x in ep), "roll_max": max(abs(x) for x in er),
            "pitch_rms": rms(ep), "roll_rms": rms(er),
            "pitch_range": (min(s[1] for s in used), max(s[1] for s in used)),
            "roll_range": (min(s[2] for s in used), max(s[2] for s in used))}


def plot(samples, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = [s[0] - samples[0][0] for s in samples]
    fig, axs = plt.subplots(2, 1, sharex=True, figsize=(10, 6), gridspec_kw={"height_ratios": [2, 1]})
    axs[0].plot(t, [s[1] for s in samples], color="#257de0", lw=2, label="pitch, board")
    axs[0].plot(t, [s[3] for s in samples], color="#0e3d7e", lw=1, ls="--", label="pitch, Python")
    axs[0].plot(t, [s[2] for s in samples], color="#f47230", lw=2, label="roll, board")
    axs[0].plot(t, [s[4] for s in samples], color="#8a3a10", lw=1, ls="--", label="roll, Python")
    axs[0].set_ylabel("angle (deg)")
    axs[0].legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=4, fontsize=8, frameon=False)
    axs[1].plot(t, [s[3] - s[1] for s in samples], color="#257de0", lw=1, label="pitch")
    axs[1].plot(t, [att.wrap180(s[4] - s[2]) for s in samples], color="#f47230", lw=1, label="roll")
    axs[1].set_ylabel("Python - board (deg)")
    axs[1].set_xlabel("time (s)")
    axs[1].legend(loc="upper left", ncol=2, fontsize=8, frameon=False)
    for ax in axs:
        ax.grid(True, alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"Plot saved: {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", help="packet CSV from imu_live.py --csv or ble_receiver.py --csv")
    ap.add_argument("--bias", help="gyro bias in raw counts gx,gy,gz (from the RTT '# CAL' line)")
    ap.add_argument("--plot", help="save a plot (PNG) of board vs Python")
    args = ap.parse_args()

    bias = tuple(int(v) for v in args.bias.split(",")) if args.bias else None
    rows = pc.load(args.csv)
    runs = pc.split_resets(rows)
    print(f"{args.csv}: {len(rows)} packets, {len(runs)} board run(s)")
    all_samples = []
    ok = True
    for i, run in enumerate(runs, 1):
        samples, info = analyse(run, bias)
        st = stats(samples)
        print(f"run {i}: {len(run)} packets, calibrations seen {info['cal_windows']} bias {info['biases'] or bias}, "
              f"sensor restarts {info['sensor_restarts']}, re-seeded after lost packets {info['reseeds']}")
        if info["no_bias_skipped"]:
            print(f"  {info['no_bias_skipped']} calibrated packets skipped: no calibration in the log. "
                  "Give --bias from the '# CAL gyro_bias_raw=' line.")
        if st is None:
            print("  nothing to compare")
            continue
        verdict = "PASS" if max(st["pitch_max"], st["roll_max"]) < PASS_MAX_DEG else "FAIL"
        ok &= verdict == "PASS"
        print(f"  {verdict}: {st['n']} samples compared | pitch max {st['pitch_max']:.4f} rms {st['pitch_rms']:.4f} deg"
              f" | roll max {st['roll_max']:.4f} rms {st['roll_rms']:.4f} deg"
              f" | covered pitch {st['pitch_range'][0]:.0f}..{st['pitch_range'][1]:.0f},"
              f" roll {st['roll_range'][0]:.0f}..{st['roll_range'][1]:.0f} deg")
        all_samples += samples
    if not all_samples:
        print("FAIL: no calibrated samples to compare")
        return 1
    if args.plot:
        plot(all_samples, args.plot, os.path.basename(args.csv) + ": board vs Python complementary filter")
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
