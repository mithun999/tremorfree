#!/usr/bin/env python3
"""Dec 13: offline evaluation of the tremor filters (moving average, Butterworth, Kalman) on recorded pitch/roll.

    pip install numpy matplotlib
    python tools/tremor_eval.py                          # data/dataset/**/*.csv (from tools/rtt_to_csv.py)
    python tools/tremor_eval.py run1.csv run2.csv        # packet CSVs (imu_live.py / ble_receiver.py) work too
    python tools/tremor_eval.py --sweep                  # also each filter at 3 Hz and 5 Hz bandwidth
    python tools/tremor_eval.py --tremor-amp 3 --tremor-hz 6 --out results/tremor

Method: a synthetic tremor (default 6 Hz, 2 deg) is added to the recorded angle x, every filter runs on x + tremor
(exactly as the board would, sample by sample, from tools/tremor_filters.py = the same maths as the C code), and:

  atten_6hz_db       6 Hz amplitude after the filter / before (lock-in on filter(x + tremor) - filter(x))
  lag_ms             delay of the voluntary movement: cross-correlation lag between filter(x) and x, on the
                     rate of change (only records where the hand moves; median over records)
  onset_ms           cursor start delay: time from x leaving a 6 deg dead zone to filter(x) leaving it
  track_rms_deg      RMS of filter(x + tremor) - x: total error the cursor sees (residual tremor + lag)
  + theory from the difference equations: -3 dB frequency, gain at 6 Hz, group delay at 0.5 and 1 Hz,
    10 deg step: time to 50 % / 90 %, overshoot.

A synthetic voluntary-movement record (smooth random tilts, marked "SIMULATED" in the outputs) is always added,
so this runs before real tilt recordings exist. Outputs in --out: summary.csv, summary.md, freq_response.png,
step_response.png, example_trace.png, tradeoff.png.
"""

import argparse
import csv
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402
import packet_csv  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FS = tf.FS_HZ
DEAD_ZONE_DEG = 6.0
COLORS = {"none": "#9c9c9c", "ma": "#257de0", "bw": "#f47230", "kf": "#00b894"}
LABELS = {"none": "no filter", "ma": "moving average", "bw": "Butterworth", "kf": "Kalman"}


# ---------------------------------------------------------------- settings
def default_settings(sweep):
    s = [("none", "", {}),
         ("ma", f"N={tf.MA_N}", {"n": tf.MA_N}),
         ("bw", f"fc={tf.BW_FC_HZ:g} Hz", {"fc_hz": tf.BW_FC_HZ}),
         ("kf", f"q={tf.KF_Q:g} r={tf.KF_R:g}", {"q": tf.KF_Q, "r": tf.KF_R})]
    if sweep:
        for fc in (3.0, 5.0):
            n = int(round(0.443 * FS / fc))
            q = tf.kalman_q_for_bandwidth(fc, tf.KF_R)
            s += [("ma", f"N={n}", {"n": n}), ("bw", f"fc={fc:g} Hz", {"fc_hz": fc}),
                  ("kf", f"q={q:.3g} r={tf.KF_R:g}", {"q": q, "r": tf.KF_R})]
    return s


# ---------------------------------------------------------------- data
def load_records(paths):
    """Each record: (name, {"pitch": array, "roll": array}) at 100 Hz."""
    recs = []
    for p in paths:
        with open(p, newline="") as f:
            rows = [packet_csv.fix_order(r) for r in csv.DictReader(f)]
        if not rows:
            continue
        if "pitch_deg" in rows[0]:
            pitch = [float(r["pitch_deg"]) for r in rows]
            roll = [float(r["roll_deg"]) for r in rows]
        elif "pitch_cdeg" in rows[0]:
            rows = [r for r in rows if int(r["flags"]) & 0x01 and not int(r["flags"]) & 0x10]
            pitch = [int(r["pitch_cdeg"]) / 100.0 for r in rows]
            roll = [int(r["roll_cdeg"]) / 100.0 for r in rows]
        else:
            print(f"skip {p}: no pitch/roll columns")
            continue
        if len(pitch) < 300:
            print(f"skip {p}: shorter than 3 s")
            continue
        recs.append((os.path.relpath(p, REPO) if p.startswith(REPO) else p,
                     {"pitch": np.array(pitch), "roll": np.array(roll)}))
    return recs


def synthetic_movement(seconds=60, seed=1):
    """Smooth random tilts (minimum-jerk moves of 5-30 deg lasting 0.3-1.0 s, holds of 0.3-2 s) plus 0.05 deg
    sensor noise. Clearly a stand-in for real tilt recordings."""
    rng = np.random.default_rng(seed)
    n = int(seconds * FS)
    out = {}
    for axis in ("pitch", "roll"):
        x = np.zeros(n)
        i, pos = 0, 0.0
        while i < n:
            hold = int(rng.uniform(0.3, 2.0) * FS)
            x[i:i + hold] = pos
            i += hold
            dur = int(rng.uniform(0.3, 1.0) * FS)
            target = float(np.clip(pos + rng.choice([-1, 1]) * rng.uniform(5, 30), -40, 40))
            tau = np.linspace(0, 1, dur)
            seg = pos + (target - pos) * (10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5)
            x[i:i + dur] = seg[:max(0, min(dur, n - i))]
            i += dur
            pos = target
        out[axis] = x + rng.normal(0, 0.05, n)
    return out


# ---------------------------------------------------------------- metrics
def run_filter(method, params, x):
    return np.array(tf.run(method, x, **params))


def lockin_amp(y, f_hz, start):
    t = np.arange(len(y)) / FS
    yy, tt = y[start:], t[start:]
    return 2.0 * abs(np.mean(yy * np.exp(-2j * np.pi * f_hz * tt)))


def movement_lag_ms(x, y, max_ms=200):
    """Lag (ms) that best aligns dy with dx; None if the record has too little movement."""
    dx, dy = np.diff(x), np.diff(y)
    if np.std(x) < 2.0 or np.std(dx) < 1e-3:
        return None
    best, best_k, vals = -1e9, 0, []
    for k in range(0, int(max_ms / 10) + 1):
        c = float(np.dot(dx[:len(dx) - k], dy[k:]))
        vals.append(c)
        if c > best:
            best, best_k = c, k
    k = best_k
    if 0 < k < len(vals) - 1:                       # parabolic interpolation between samples
        a, b, c = vals[k - 1], vals[k], vals[k + 1]
        den = a - 2 * b + c
        frac = 0.5 * (a - c) / den if den else 0.0
        return (k + frac) * 10.0
    return k * 10.0


def onset_delays_ms(x, y, thr=DEAD_ZONE_DEG):
    """For each time |x| leaves the dead zone (after 200 ms inside), delay until |y| leaves it (within 500 ms)."""
    out = []
    inside = np.abs(x) <= thr
    i = 20
    while i < len(x):
        if not inside[i] and inside[i - 20:i].all():
            j = np.nonzero(np.abs(y[i - 10:i + 50]) > thr)[0]
            if len(j):
                out.append((j[0] - 10) * 10.0)
            i += 50
        else:
            i += 1
    return out


def step_metrics(method, params):
    x = np.r_[np.zeros(50), np.full(200, 10.0)]
    y = run_filter(method, params, x)[50:]
    t50 = int(np.argmax(y >= 5.0)) * 10.0
    t90 = int(np.argmax(y >= 9.0)) * 10.0
    return t50, t90, max(0.0, (y.max() - 10.0) / 10.0 * 100.0), y


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="*", help="CSV files (default: data/dataset/**/*.csv except all_segments.csv)")
    ap.add_argument("--tremor-hz", type=float, default=6.0)
    ap.add_argument("--tremor-amp", type=float, default=2.0, help="synthetic tremor amplitude, deg (default 2)")
    ap.add_argument("--sweep", action="store_true", help="also evaluate each filter at 3 Hz and 5 Hz bandwidth")
    ap.add_argument("--no-synthetic", action="store_true", help="don't add the simulated movement record")
    ap.add_argument("--out", default=os.path.join(REPO, "results", "tremor"))
    args = ap.parse_args()

    paths = args.csv or [p for p in glob.glob(os.path.join(REPO, "data", "dataset", "**", "*.csv"), recursive=True)
                         if os.path.basename(p) != "all_segments.csv"]
    recs = load_records(paths)
    if not args.no_synthetic:
        recs.append(("SIMULATED movement (60 s)", synthetic_movement()))
    if not recs:
        sys.exit("no data")
    os.makedirs(args.out, exist_ok=True)
    print(f"{len(recs)} record(s): " + ", ".join(r[0] for r in recs))
    print(f"tremor: {args.tremor_amp:g} deg at {args.tremor_hz:g} Hz added to pitch and roll\n")

    settings = default_settings(args.sweep)
    rng = np.random.default_rng(7)
    rows = []
    for method, label, params in settings:
        th = {
            "f3db_hz": tf.cutoff_hz(method, **params) if method != "none" else float("nan"),
            "gain_6hz_db": tf.gain_db(method, args.tremor_hz, **params),
            "gd_0p5hz_ms": tf.group_delay_ms(method, 0.5, **params),
            "gd_1hz_ms": tf.group_delay_ms(method, 1.0, **params),
        }
        t50, t90, overshoot, _ = step_metrics(method, params)
        att, lags, onsets, track = [], [], [], []
        for _, rec in recs:
            for axis in ("pitch", "roll"):
                x = rec[axis]
                t = np.arange(len(x)) / FS
                trem = args.tremor_amp * np.sin(2 * np.pi * args.tremor_hz * t + rng.uniform(0, 2 * np.pi))
                y_clean = run_filter(method, params, x)
                y_trem = run_filter(method, params, x + trem)
                a_out = lockin_amp(y_trem - y_clean, args.tremor_hz, start=100)
                att.append(20 * math.log10(max(a_out, 1e-9) / args.tremor_amp))
                lag = movement_lag_ms(x, y_clean)
                if lag is not None:
                    lags.append(lag)
                onsets += onset_delays_ms(x, y_clean)
                track.append(float(np.sqrt(np.mean((y_trem - x)[100:] ** 2))))
        th = {k: (0.0 if abs(v) < 1e-9 else v) for k, v in th.items()}
        row = {"method": method, "setting": label, **th, "step_t50_ms": t50, "step_t90_ms": t90,
               "overshoot_pct": overshoot,
               "atten_6hz_db": float(np.mean(att)) + 0.0,
               "lag_ms": float(np.median(lags)) if lags else float("nan"),
               "onset_ms": float(np.mean(onsets)) if onsets else float("nan"),
               "onset_n": len(onsets),
               "track_rms_deg": float(np.mean(track))}
        rows.append(row)

    # ---- table
    keys = ["method", "setting", "f3db_hz", "gain_6hz_db", "atten_6hz_db", "gd_0p5hz_ms", "gd_1hz_ms", "lag_ms",
            "onset_ms", "step_t50_ms", "step_t90_ms", "overshoot_pct", "track_rms_deg", "onset_n"]
    with open(os.path.join(args.out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{r[k]:.2f}" if isinstance(r[k], float) else r[k]) for k in keys})
    head = ("| filter | setting | -3 dB (Hz) | 6 Hz gain, theory (dB) | 6 Hz atten., data (dB) | delay 0.5 Hz (ms) "
            "| delay 1 Hz (ms) | movement lag, data (ms) | dead-zone onset delay (ms) | step 50 % / 90 % (ms) "
            "| overshoot (%) | tracking RMS (deg) |")
    lines = [head, "|" + "---|" * (head.count("|") - 1)]
    for r in rows:
        f3 = "-" if math.isnan(r["f3db_hz"]) else f"{r['f3db_hz']:.1f}"
        lines.append(f"| {LABELS[r['method']]} | {r['setting'] or '-'} | {f3} | {r['gain_6hz_db']:.1f} "
                     f"| {r['atten_6hz_db']:.1f} | {r['gd_0p5hz_ms']:.0f} | {r['gd_1hz_ms']:.0f} | {r['lag_ms']:.0f} "
                     f"| {r['onset_ms']:.0f} | {r['step_t50_ms']:.0f} / {r['step_t90_ms']:.0f} "
                     f"| {r['overshoot_pct']:.0f} | {r['track_rms_deg']:.2f} |")
    note = (f"\nTremor: {args.tremor_amp:g} deg at {args.tremor_hz:g} Hz added. Records: "
            + ", ".join(r[0] for r in recs) + ". Movement lag and onset delay use records where the hand moves; "
            "the SIMULATED record stands in until real tilt recordings exist.\n")
    md = "\n".join(lines) + "\n" + note
    with open(os.path.join(args.out, "summary.md"), "w") as f:
        f.write(md)
    print(md)

    plots(rows, settings, recs, args)
    print(f"Saved in {args.out}: summary.csv, summary.md, freq_response.png, step_response.png, "
          "example_trace.png, tradeoff.png")


def _style(ax):
    ax.grid(True, alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)


def plots(rows, settings, recs, args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    defaults = settings[:4]

    # frequency response: gain and group delay (two charts, one axis each)
    f = np.linspace(0.05, 20, 800)
    fig, axs = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    axs[0].axvspan(4, 12, color="#efefef", zorder=0)
    axs[0].text(4.2, 1.5, "tremor band 4-12 Hz", fontsize=8, color="#555555")
    for m, label, p in defaults:
        h = tf.freq_response(m, f, **p)
        axs[0].plot(f, 20 * np.log10(np.abs(h)), color=COLORS[m], lw=2, label=f"{LABELS[m]} {label}")
        ph = np.unwrap(np.angle(h))
        gd = -np.gradient(ph, 2 * np.pi * f) * 1000
        gd[np.abs(h) < 0.02] = np.nan          # phase jumps at the moving average's zeros: not a delay
        axs[1].plot(f, gd, color=COLORS[m], lw=2, label=LABELS[m])
    axs[0].axvline(args.tremor_hz, color="#555555", lw=1, ls=":")
    axs[0].axhline(-3, color="#555555", lw=0.8, ls=":")
    axs[0].set_ylim(-40, 4)
    axs[0].set_ylabel("gain (dB)")
    axs[0].legend(loc="lower left", fontsize=8, frameon=False)
    axs[1].set_ylim(0, 120)
    axs[1].set_ylabel("group delay (ms)")
    axs[1].set_xlabel("frequency (Hz)")
    for ax in axs:
        _style(ax)
    fig.suptitle("Tremor filters at 100 Hz: gain and delay", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "freq_response.png"), dpi=150)
    plt.close(fig)

    # step response
    fig, ax = plt.subplots(figsize=(8, 4))
    t = np.arange(150) * 10
    ax.plot(t, np.where(t >= 0, 10.0, 0.0), color="#9c9c9c", lw=1, ls="--", label="input (10 deg step)")
    for m, label, p in defaults[1:]:
        _, _, _, y = step_metrics(m, p)
        ax.plot(t, y[:150], color=COLORS[m], lw=2, label=LABELS[m])
    ax.set_xlabel("time after the step (ms)")
    ax.set_ylabel("angle (deg)")
    ax.set_xlim(-10, 400)
    ax.legend(loc="lower right", fontsize=8, frameon=False)
    _style(ax)
    fig.suptitle("Response to a sudden 10 deg tilt", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "step_response.png"), dpi=150)
    plt.close(fig)

    # example trace: the record with most movement, 4 s around its largest move
    name, rec = max(recs, key=lambda r: np.std(np.diff(r[1]["pitch"])))
    x = rec["pitch"]
    tt = np.arange(len(x)) / FS
    trem = args.tremor_amp * np.sin(2 * np.pi * args.tremor_hz * tt)
    centre = int(np.argmax(np.abs(np.diff(x))))
    a, b = max(0, centre - 200), min(len(x), centre + 200)
    fig, axs = plt.subplots(len(defaults) - 1, 1, figsize=(9, 7), sharex=True, sharey=True)
    for ax, (m, label, p) in zip(axs, defaults[1:]):
        y = run_filter(m, p, x + trem)
        ax.plot(tt[a:b], (x + trem)[a:b], color="#cccccc", lw=1, label="pitch + tremor (filter input)")
        ax.plot(tt[a:b], x[a:b], color="#555555", lw=1, ls="--", label="pitch as recorded")
        ax.plot(tt[a:b], y[a:b], color=COLORS[m], lw=2, label=f"{LABELS[m]} output")
        ax.legend(loc="upper left", fontsize=7, frameon=False, ncol=3)
        ax.set_ylabel("deg")
        _style(ax)
    axs[-1].set_xlabel("time (s)")
    fig.suptitle(f"{name}: {args.tremor_amp:g} deg {args.tremor_hz:g} Hz tremor added", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "example_trace.png"), dpi=150)
    plt.close(fig)

    # trade-off: delay vs tremor cut
    fig, ax = plt.subplots(figsize=(7, 5))
    for r in rows:
        if r["method"] == "none":
            continue
        ax.plot(r["onset_ms"], -r["atten_6hz_db"], "o", ms=9, color=COLORS[r["method"]],
                mec="white", mew=2)
        ax.annotate(f"{LABELS[r['method']]} {r['setting']}", (r["onset_ms"], -r["atten_6hz_db"]),
                    textcoords="offset points", xytext=(8, -3), fontsize=8)
    ax.set_xlabel("cursor start delay after leaving the dead zone (ms)  -> slower")
    ax.set_ylabel(f"tremor cut at {args.tremor_hz:g} Hz (dB)  -> better")
    ax.set_xlim(left=0)
    ax.set_ylim(bottom=0)
    _style(ax)
    fig.suptitle("Delay vs tremor attenuation", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "tradeoff.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
