#!/usr/bin/env python3
"""Measured tremor attenuation of the board's filters: raw vs filtered angle, in dB, at 6 Hz (and 3-12 Hz).

Needs the Dec 15 firmware (branch tremor-attenuation-test), which can add a known test sine (2 deg) to pitch and
roll *before* the tremor filter (RTT keys j / J / n). The board's OUT packets carry the filter input (with the sine)
and output, plus the sine's frequency, so the gain at that exact frequency can be measured on the real board, in
real time, on top of the real sensor noise. Full procedure: docs/tremor-attenuation-test.md.

    # 1. record (glove still on the table; imu_live.py sends the key and stops when the test ends)
    python tools/imu_live.py --no-plot --out-csv att_6hz.csv --tremor-test 6hz        # ~45 s, MA/BW/KF/WFLC
    python tools/imu_live.py --no-plot --out-csv att_sweep.csv --tremor-test sweep    # ~5.5 min, 3-12 Hz
    # optional real-hand check: shake ~6 Hz for 20 s with one filter on
    python tools/imu_live.py --no-plot -d 25 --out-csv shake_wflc.csv --method wflc

    # 2. analyse -> table on screen + results/attenuation/{attenuation.md, attenuation.csv, *.png}
    python tools/tremor_attenuation.py att_6hz.csv att_sweep.csv shake_wflc.csv

    # try it without the board (Python filters on fake board data)
    python tools/tremor_attenuation.py --simulate sim_6hz.csv --test 6hz && python tools/tremor_attenuation.py sim_6hz.csv

How it is measured (test-sine segments): for each filter and frequency the first --skip seconds are dropped (filter
switch-over, WFLC lock-in ~2 s); on the rest, a least-squares fit of sin + cos at the known frequency (+ offset and
slow drift) gives the sine's amplitude and phase in the input and in the output, for pitch and roll.
gain dB = 20 log10(A_out / A_in) (negative = tremor reduced); delay ms = phase lag / (2 pi f).
Columns "Python" re-run the same Python filter (tools/tremor_filters.py) on the board's own input, and "theory" is
the exact frequency response (linear filters only; the WFLC is adaptive, so it has none).

Real-shake segments (no test sine, >= 6 s): the input's strongest peak in 3-12 Hz is found by FFT, and
gain dB = 10 log10(output power / input power) within +-0.75 Hz of that peak.
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402
import tfpacket as tp  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FS = 100.0
METHODS = ("ma", "bw", "kf", "wflc")
LABELS = {"none": "No filter", "ma": "Moving average", "bw": "Butterworth 4 Hz", "kf": "Kalman",
          "wflc": "WFLC + Kalman 8 Hz"}
COLORS = {"ma": "#257de0", "bw": "#f47230", "kf": "#00b894", "wflc": "#f2a600"}
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
SHAKE_MIN_S = 6.0
SIM_FLAG = 0x80          # set by --simulate on every row; the board never sets it
SIM_NOTE = ""            # " (SIMULATED, not the board)" when the input is simulated
SHAKE_MIN_RMS = 0.2     # deg in the tremor band; below this there is no tremor to measure


# ---------------------------------------------------------------- loading and segments
def load(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            flags = int(r["flags"])
            if not flags & tp.OUT_FLAG_IMU:
                continue
            rows.append((int(r["method"]), int(r.get("inject") or 0), int(r["seq"]), flags,
                         float(r["pitch_in"]), float(r["roll_in"]), float(r["pitch_out"]), float(r["roll_out"])))
    return rows


def segments(rows):
    """Runs of rows with the same filter and test frequency -> dicts with numpy arrays."""
    out, cur = [], []

    def close():
        if len(cur) < 50:
            return
        a = np.array([c[4:] for c in cur])
        seq = np.array([c[2] for c in cur], dtype=np.int64)
        seq = np.concatenate([[0], np.cumsum((np.diff(seq) & 0xFFFF))])   # unwrap, keeps gaps
        m = cur[0][0]
        out.append({"method": tp.METHOD_NAMES[m] if m < len(tp.METHOD_NAMES) else str(m),
                    "f_hz": cur[0][1] / 10.0, "t": seq / FS, "lost": int(seq[-1] + 1 - len(seq)),
                    "pin": a[:, 0], "rin": a[:, 1], "pout": a[:, 2], "rout": a[:, 3]})

    for r in rows:
        if cur and (r[0] != cur[-1][0] or r[1] != cur[-1][1]):
            close()
            cur = []
        cur.append(r)
    close()
    return out


# ---------------------------------------------------------------- measurements
def sine_fit(t, y, f_hz):
    """Least-squares amplitude and phase of the f_hz component (with offset and drift removed): complex phasor."""
    w = 2 * np.pi * f_hz
    tc = t - t.mean()
    X = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones_like(t), tc, tc * tc])
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    return complex(c[1], -c[0])         # y ~ Re(P e^{jwt}) with P = c - j s: |P| = amplitude, arg P = phase


def gain_delay(t, x, y, f_hz):
    px, py = sine_fit(t, x, f_hz), sine_fit(t, y, f_hz)
    g = abs(py) / abs(px)
    lag = (np.angle(px) - np.angle(py) + np.pi) % (2 * np.pi) - np.pi      # output behind input = positive
    return 20 * math.log10(max(g, 1e-6)), lag / (2 * np.pi * f_hz) * 1000.0, abs(px)


def python_rerun(method, x):
    """The Python twin of the board filter on the board's own input (starts settled, as on the board)."""
    if method == "none":
        return np.array(x)
    return np.array(tf.run(method, x))


def movement_delay_ms(method, f_move=1.0, tremor_deg=2.0, tremor_hz=6.0):
    """Lag of an intended slow movement (10 deg sine at f_move) through the Python twin of the filter, with a
    6 Hz tremor on top. This is the delay the user feels; the '6 Hz delay' is only the leftover tremor's lag."""
    t = np.arange(3000) / FS
    x = 10 * np.sin(2 * np.pi * f_move * t) + tremor_deg * np.sin(2 * np.pi * tremor_hz * t)
    y = python_rerun(method, x)
    k = t > 10
    return gain_delay(t[k], x[k], y[k], f_move)[1]


def theory_db(method, f_hz):
    if method in ("ma", "bw", "kf", "none"):
        return tf.gain_db(method, f_hz)
    return float("nan")


def measure_sine(seg, skip_s):
    """Per test-sine segment: board gain/delay (mean of pitch and roll), Python re-run gain, theory."""
    f, t = seg["f_hz"], seg["t"]
    keep = t >= t[0] + skip_s
    if keep.sum() < 2 * FS:
        return None
    res = {"method": seg["method"], "f_hz": f, "kind": "test sine", "seconds": float(t[keep][-1] - t[keep][0]),
           "lost": seg["lost"]}
    g, d, a, gp = [], [], [], []
    for ax in ("p", "r"):
        x, y = seg[ax + "in"], seg[ax + "out"]
        gd = gain_delay(t[keep], x[keep], y[keep], f)
        g.append(gd[0]); d.append(gd[1]); a.append(gd[2])
        yp = python_rerun(seg["method"], x)
        gp.append(gain_delay(t[keep], x[keep], yp[keep], f)[0])
    res.update(board_db=float(np.mean(g)), pitch_db=g[0], roll_db=g[1], delay_ms=float(np.mean(d)),
               in_amp_deg=float(np.mean(a)), python_db=float(np.mean(gp)), theory_db=theory_db(seg["method"], f))
    return res


def measure_shake(seg):
    t = seg["t"]
    if t[-1] - t[0] < SHAKE_MIN_S:
        return None
    best = None
    for ax in ("p", "r"):
        x, y = seg[ax + "in"], seg[ax + "out"]
        n = len(x)
        tt = np.arange(n)
        win = np.hanning(n)
        X = np.fft.rfft((x - np.polyval(np.polyfit(tt, x, 1), tt)) * win)
        Y = np.fft.rfft((y - np.polyval(np.polyfit(tt, y, 1), tt)) * win)
        fr = np.fft.rfftfreq(n, 1 / FS)
        band = (fr >= 3) & (fr <= 12)
        px, py = np.abs(X) ** 2, np.abs(Y) ** 2
        fpk = fr[band][np.argmax(px[band])]
        near = np.abs(fr - fpk) <= 0.75
        rms = math.sqrt(2 * px[near].sum() / (win ** 2).sum() / n)     # deg rms of the tremor peak
        db = 10 * math.log10(max(py[near].sum(), 1e-12) / px[near].sum())
        if best is None or rms > best[2]:
            best = (db, fpk, rms, ax)
    if best[2] < SHAKE_MIN_RMS:
        return None
    return {"method": seg["method"], "f_hz": round(float(best[1]), 2), "kind": "hand shake",
            "seconds": float(t[-1] - t[0]), "lost": seg["lost"], "board_db": best[0], "in_amp_deg": best[2],
            "axis": "pitch" if best[3] == "p" else "roll", "delay_ms": float("nan"), "python_db": float("nan"),
            "theory_db": theory_db(seg["method"], best[1])}


# ---------------------------------------------------------------- report
def fmt(v, nd=1):
    return "-" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{nd}f}"


def pct(v):
    return f"{v:.0f} %" if v >= 1 else f"{v:.1f} %" if v >= 0.1 else "< 0.1 %"


def table_6hz(res):
    out = []
    for m in METHODS:
        r = [x for x in res if x["method"] == m and x["kind"] == "test sine" and abs(x["f_hz"] - 6.0) < 0.05]
        if r:
            out.append({"method": m, "board_db": np.mean([x["board_db"] for x in r]),
                        "delay_ms": np.mean([x["delay_ms"] for x in r]),
                        "python_db": np.mean([x["python_db"] for x in r]), "theory_db": r[0]["theory_db"],
                        "move_05": movement_delay_ms(m, 0.5), "move_1": movement_delay_ms(m, 1.0),
                        "pct_left": 100 * 10 ** (np.mean([x["board_db"] for x in r]) / 20), "n": len(r)})
    return out


def write_report(res, t6, outdir, files):
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, "attenuation.csv"), "w", newline="") as f:
        keys = ["kind", "method", "f_hz", "board_db", "pitch_db", "roll_db", "delay_ms", "python_db", "theory_db",
                "in_amp_deg", "seconds", "lost", "axis"]
        w = csv.DictWriter(f, keys, extrasaction="ignore")
        w.writeheader()
        for r in res:
            w.writerow({k: (f"{v:.3f}" if isinstance(v, float) else v) for k, v in r.items()})
    lines = ["# Measured tremor attenuation" + SIM_NOTE, "", "Files: " + ", ".join(os.path.basename(p) for p in files), ""]
    if t6:
        lines += ["## Test sine at 6 Hz (2 deg, added on the board before the filter)", "",
                  "| Filter | Measured on board (dB) | Tremor left | Python, same input (dB) | Theory (dB) "
                  "| Movement delay 0.5 / 1 Hz (ms) | Lag of leftover 6 Hz (ms) |",
                  "|---|---|---|---|---|---|---|"]
        for r in t6:
            lines.append(f"| {LABELS[r['method']]} | **{fmt(r['board_db'])}** | {pct(r['pct_left'])} | "
                         f"{fmt(r['python_db'])} | {fmt(r['theory_db'])} | {fmt(r['move_05'], 0)} / {fmt(r['move_1'], 0)} | "
                         f"{'n/a (removed)' if r['board_db'] < -20 else fmt(r['delay_ms'], 0)} |")
        lines += ["", "Negative dB = tremor reduced. -6 dB = half the tremor amplitude left, -20 dB = a tenth.",
                  "Movement delay = how far the cursor lags an intended slow hand movement (10 deg at 0.5 / 1 Hz, with "
                  "a 2 deg 6 Hz tremor on top), from the Python copy of each filter. This is the filter delay to add "
                  "to the Bluetooth latency (ble_control.py latency) for the end-to-end figure.",
                  "Lag of leftover 6 Hz = phase lag of the tremor that gets through. It is about the tremor, not the "
                  "user's movement, and is meaningless once the tremor is removed (below -20 dB).", ""]
    sw = [r for r in res if r["kind"] == "test sine" and abs(r["f_hz"] - 6.0) >= 0.05]
    if sw:
        freqs = sorted({r["f_hz"] for r in res if r["kind"] == "test sine"})
        lines += ["## Sweep (measured on board, dB)", "", "| Filter | " + " | ".join(f"{f:g} Hz" for f in freqs) + " |",
                  "|---|" + "---|" * len(freqs)]
        for m in METHODS:
            cells = []
            for fq in freqs:
                v = [r["board_db"] for r in res if r["method"] == m and r["kind"] == "test sine" and r["f_hz"] == fq]
                cells.append(fmt(float(np.mean(v))) if v else "-")
            if any(c != "-" for c in cells):
                lines.append(f"| {LABELS[m]} | " + " | ".join(cells) + " |")
        lines.append("")
    sh = [r for r in res if r["kind"] == "hand shake"]
    if sh:
        lines += ["## Real hand shake", "", "| Filter | Shake peak (Hz) | Shake size (deg rms) | Measured (dB) | Theory at that frequency (dB) |",
                  "|---|---|---|---|---|"]
        for r in sh:
            lines.append(f"| {LABELS.get(r['method'], r['method'])} | {r['f_hz']:.1f} | {r['in_amp_deg']:.2f} | "
                         f"**{fmt(r['board_db'])}** | {fmt(r['theory_db'])} |")
        lines.append("")
    with open(os.path.join(outdir, "attenuation.md"), "w") as f:
        f.write("\n".join(lines))
    print("\n".join(lines))


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def plots(res, t6, segs, outdir, skip_s):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    made = []
    if t6:
        fig, ax = plt.subplots(figsize=(7.5, 3.8), dpi=150)
        _style(ax)
        ax.grid(axis="x", visible=False)
        x = np.arange(len(t6))
        for i, r in enumerate(t6):
            ax.bar(i - 0.18, r["board_db"], 0.34, color=COLORS[r["method"]], zorder=2)
            th = r["theory_db"] if not math.isnan(r["theory_db"]) else r["python_db"]
            ax.bar(i + 0.18, th, 0.34, color="white", edgecolor=COLORS[r["method"]], lw=1.5, hatch="///", zorder=2)
            ax.text(i - 0.18, r["board_db"] - 0.6, f"{r['board_db']:.1f}", ha="center", va="top", fontsize=9, color=INK)
            ax.text(i + 0.18, th - 0.6, f"{th:.1f}", ha="center", va="top", fontsize=9, color=INK2)
        ax.axhline(0, color=INK2, lw=1)
        ax.set_xticks(x, [LABELS[r["method"]] for r in t6], color=INK, fontsize=9)
        lo = min(min(r["board_db"] for r in t6), min((r["python_db"] for r in t6), default=0))
        ax.set_ylim(min(lo - 4, -10), 1)
        ax.set_ylabel("Gain at 6 Hz (dB)", color=INK2, fontsize=9)
        ax.set_title("Tremor attenuation at 6 Hz: solid = measured on the board, hatched = theory / Python" + SIM_NOTE,
                     fontsize=10, color=INK, loc="left")
        fig.tight_layout()
        p = os.path.join(outdir, "attenuation_6hz.png")
        fig.savefig(p)
        plt.close(fig)
        made.append(p)

    sw = [r for r in res if r["kind"] == "test sine"]
    if len({r["f_hz"] for r in sw}) >= 3:
        fig, ax = plt.subplots(figsize=(7.5, 4.2), dpi=150)
        _style(ax)
        fgrid = np.linspace(2.5, 12.5, 200)
        for m in METHODS:
            pts = sorted((r["f_hz"], r["board_db"]) for r in sw if r["method"] == m)
            if not pts:
                continue
            if m != "wflc":
                ax.plot(fgrid, 20 * np.log10(np.abs(tf.freq_response(m, fgrid))), color=COLORS[m], lw=1, ls="--")
            fx, gy = zip(*pts)
            ax.plot(fx, gy, color=COLORS[m], lw=2, marker="o", ms=6, mec="white", mew=1.5, label=LABELS[m])
        ax.axvline(6, color=INK2, lw=0.8, ls=":")
        ax.axhline(0, color=INK2, lw=1)
        ax.set_xlabel("Tremor frequency (Hz)", color=INK2, fontsize=9)
        ax.set_ylabel("Gain (dB)", color=INK2, fontsize=9)
        ax.set_xlim(2.5, 12.5)
        ax.legend(fontsize=8, frameon=False, loc="lower left")
        ax.set_title("Measured on the board (dots) vs theory (dashed)" + SIM_NOTE, fontsize=10, color=INK, loc="left")
        fig.tight_layout()
        p = os.path.join(outdir, "attenuation_sweep.png")
        fig.savefig(p)
        plt.close(fig)
        made.append(p)

    six = {s["method"]: s for s in segs if abs(s["f_hz"] - 6.0) < 0.05 and s["method"] in METHODS}
    if six:
        ms = [m for m in METHODS if m in six]
        fig, axs = plt.subplots(len(ms), 1, figsize=(7.5, 1.7 * len(ms) + 0.4), dpi=150, sharex=True, squeeze=False)
        for ax, m in zip(axs[:, 0], ms):
            s = six[m]
            t = s["t"] - s["t"][0]
            k = (t >= skip_s + 3) & (t < skip_s + 4.5)
            _style(ax)
            ax.plot(t[k], s["pin"][k], color="#b5b5b5", lw=1.5, label="raw (with 6 Hz test sine)")
            ax.plot(t[k], s["pout"][k], color=COLORS[m], lw=2, label="filtered")
            ax.set_ylabel("pitch (deg)", color=INK2, fontsize=8)
            ax.text(0.01, 0.95, LABELS[m], transform=ax.transAxes, fontsize=9, color=INK, va="top")
        axs[0, 0].legend(fontsize=8, frameon=False, loc="upper right", ncol=2)
        axs[0, 0].set_title("Raw vs filtered pitch, 6 Hz test sine" + SIM_NOTE, fontsize=10, color=INK, loc="left")
        axs[-1, 0].set_xlabel("time in the test (s)", color=INK2, fontsize=9)
        fig.tight_layout()
        p = os.path.join(outdir, "attenuation_traces.png")
        fig.savefig(p)
        plt.close(fig)
        made.append(p)
    return made


# ---------------------------------------------------------------- simulation (no board)
def simulate(path, test, seed=1):
    """Fake board CSV: the firmware's test sequence, Python filters, sensor noise and a little hand drift."""
    rng = np.random.default_rng(seed)
    if test == "6hz":
        plan = [(m, 6.0, 1000) for m in METHODS]
    else:
        plan = [(m, f, 800) for m in METHODS for f in range(3, 13)]
    rows, seq, phase = [], 0, 0.0
    flt = None
    prev_m = None
    drift_p = drift_r = 0.0
    for m, f, n in plan:
        if m != prev_m:
            flt = (tf.make(m), tf.make(m))
            prev_m = m
            restart = True
        for _ in range(n):
            drift_p += rng.normal(0, 0.01); drift_r += rng.normal(0, 0.01)
            v = 2.0 * math.sin(phase)
            phase = (phase + 2 * math.pi * f / FS) % (2 * math.pi)
            pin = 3.0 + drift_p + v + rng.normal(0, 0.05)
            rin = -1.0 + drift_r + v + rng.normal(0, 0.05)
            po, ro = flt[0].step(pin), flt[1].step(rin)
            flags = SIM_FLAG | tp.OUT_FLAG_IMU | (tp.OUT_FLAG_RESTART if restart else 0)
            restart = False
            rows.append(tp.OutPacket(flags, tp.METHOD_NAMES.index(m), seq & 0xFFFF, seq * 10, pin, rin, po, ro,
                                     0, 0, 0, 0, 0, 0, int(round(f * 10))))
            seq += 1
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(tp.OUT_CSV_HEADER)
        w.writerows(rows)
    print(f"Wrote {len(rows)} simulated output packets to {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="*", help="--out-csv files from imu_live.py")
    ap.add_argument("--out", default=os.path.join(REPO, "results", "attenuation"), help="folder for the report")
    ap.add_argument("--skip", type=float, default=3.0, help="seconds dropped at the start of each step (default 3)")
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--simulate", metavar="CSV", help="write fake board data instead (no board needed)")
    ap.add_argument("--test", choices=("6hz", "sweep"), default="6hz", help="with --simulate")
    args = ap.parse_args()
    if args.simulate:
        simulate(args.simulate, args.test)
        return 0
    if not args.csv:
        ap.error("give one or more CSV files (or --simulate)")
    global SIM_NOTE
    res, segs = [], []
    for p in args.csv:
        rows = load(p)
        if any(r[3] & SIM_FLAG for r in rows):
            SIM_NOTE = " (SIMULATED data, not the board)"
        ss = segments(rows)
        if not ss:
            print(f"{p}: no valid output packets (IMU calibrated?)")
        for s in ss:
            r = measure_sine(s, args.skip) if s["f_hz"] > 0 else measure_shake(s)
            if r:
                res.append(r)
                segs.append(s)
    if not res:
        sys.exit("Nothing to measure: no test-sine segments (firmware too old or test not started?) and no "
                 f"hand-shake segment >= {SHAKE_MIN_S:.0f} s with a tremor peak >= {SHAKE_MIN_RMS} deg rms.")
    lost = sum(r["lost"] for r in res)
    if lost:
        print(f"Note: {lost} output packets were lost in the measured parts (the fit uses the real sample times).")
    t6 = table_6hz(res)
    write_report(res, t6, args.out, args.csv)
    if not args.no_plot:
        for p in plots(res, t6, segs, args.out, args.skip):
            print("Plot:", os.path.relpath(p))
    print("Report:", os.path.relpath(os.path.join(args.out, "attenuation.md")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
