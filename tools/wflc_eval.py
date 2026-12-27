#!/usr/bin/env python3
"""Dec 10: does a WFLC adaptive tremor canceller beat Kalman and Kalman + fixed 6 Hz notch?

    pip install numpy matplotlib
    python tools/wflc_eval.py                     # outputs in results/wflc/
    python tools/wflc_eval.py --clip shake1.csv   # real recordings instead (e.g. a 30 s deliberate shake)
    python tools/wflc_eval.py --tune              # also a small mu_f / mu_c grid (WFLC + Kalman 4 Hz, drift)

No real tremor recordings and no real tilt recordings exist yet, so the voluntary movement is the SIMULATED
minimum-jerk tilts from tremor_eval.py (pitch and roll records, 60 s each), and the tremor is synthetic:

  fixed     sine at 3, 4, ... 12 Hz, 2 deg amplitude
  drift     6 Hz +-1.5 Hz random walk (changes over ~2-3 s), amplitude 1-3 deg slowly varying
  chirp     3 -> 12 Hz linear sweep over 60 s, 2 deg
  bursts    6 Hz, 2 deg, 4 s on / 4 s off (convergence each time tremor starts)

Metrics (from 5 s on, so start-up is excluded except in bursts):
  residual_db   tremor left in the output / tremor injected: lock-in on the true tremor phase of
                (output - tilt), after removing its slow part (see residual_db())
  err_rms_deg   RMS of output - voluntary angle: everything the cursor gets wrong (tremor left + lag + distortion)
  lag_ms        delay of the voluntary movement, tremor present (cross-correlation of rates after a zero-phase
                2.5 Hz low-pass of both, so the tremor does not dominate)
  onset_ms      median time from the tilt leaving a 6 deg dead zone to the output leaving it (same low-pass)
  passthru_deg  RMS of output - input with NO tremor (distortion of clean movement, excluding plain lag for LTI)
  conv_ms       bursts only: median time from tremor start until its envelope stays below -20 dB
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402
import tremor_eval as te  # noqa: E402
import wflc  # noqa: E402

FS = tf.FS_HZ
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T_SKIP = 5.0
KF8_Q = tf.KF8_Q

# fixed categorical order (dataviz reference palette, slots 1-5); raw = gray
METHODS = [
    ("kf", "Kalman 4 Hz", "#257de0", lambda **kw: tf.KalmanCV()),
    ("kf_n2", "Kalman + notch 6 Hz Q=2", "#f47230", lambda **kw: wflc.Cascade(wflc.Notch(6.0, 2.0), tf.KalmanCV())),
    ("kf_n1", "Kalman + notch 6 Hz Q=1", "#00b894", lambda **kw: wflc.Cascade(wflc.Notch(6.0, 1.0), tf.KalmanCV())),
    ("wflc_kf", "WFLC + Kalman 4 Hz", "#f2a600",
     lambda **kw: wflc.Cascade(wflc.WFLCCanceller(**kw), tf.KalmanCV())),
    ("wflc_kf8", "WFLC + Kalman 8 Hz", "#ee7fac",
     lambda **kw: wflc.Cascade(wflc.WFLCCanceller(**kw), tf.KalmanCV(q=KF8_Q))),
]


# ---------------------------------------------------------------- tremor signals: (tremor, phase, amplitude)
def tremor_fixed(n, f, amp=2.0):
    ph = 2 * np.pi * f * np.arange(n) / FS
    return amp * np.sin(ph), ph, np.full(n, amp)


def smooth_walk(n, rng, step, tau_s):
    w = np.cumsum(rng.normal(0, step, n))
    k = int(tau_s * FS)
    w = np.convolve(w, np.ones(k) / k, mode="same")
    return w - w.mean()


def tremor_drift(n, seed=7):
    rng = np.random.default_rng(seed)
    f = 6.0 + smooth_walk(n, rng, 0.03, 2.0)
    f = 6.0 + 1.5 * (f - 6.0) / np.max(np.abs(f - 6.0))
    a = 2.0 + smooth_walk(n, rng, 0.03, 3.0)
    a = 2.0 + 1.0 * (a - 2.0) / np.max(np.abs(a - 2.0))
    ph = 2 * np.pi * np.cumsum(f) / FS
    return a * np.sin(ph), ph, a, f


def tremor_chirp(n, f0=3.0, f1=12.0):
    t = np.arange(n) / FS
    f = f0 + (f1 - f0) * t / t[-1]
    ph = 2 * np.pi * np.cumsum(f) / FS
    return 2.0 * np.sin(ph), ph, np.full(n, 2.0), f


def tremor_bursts(n, f=6.0, on_s=4.0, off_s=4.0):
    tr, ph, a = tremor_fixed(n, f)
    gate = ((np.arange(n) / FS) % (on_s + off_s)) >= off_s
    return tr * gate, ph, a * gate


# ---------------------------------------------------------------- metrics
def run(make, x, **kw):
    f = make(**kw)
    return np.array([f.step(float(v)) for v in x])


def residual_db(e, ph, amp, start):
    """e = filter(tilt + tremor) - tilt. Slow error (lag) removed by a zero-phase 2.5 Hz low-pass, then a
    lock-in on the TRUE tremor phase in Hann-windowed 1 s blocks (half overlap): tremor amplitude left / injected
    amplitude, RMS over blocks, in dB. Only error near the tremor frequency counts; lag and distortion of the
    tilt show up in err_rms_deg and lag_ms instead. Same measure for linear and adaptive filters."""
    e = e - zero_phase_lp(e)
    win = np.hanning(100)
    z = e * np.exp(-1j * ph)
    res, inj = [], []
    for i in range(start, len(e) - 100, 50):
        res.append(2 * abs(np.sum(z[i:i + 100] * win)) / win.sum())
        inj.append(np.sum(amp[i:i + 100] * win) / win.sum())
    return 20 * math.log10(math.sqrt(np.mean(np.square(res))) / math.sqrt(np.mean(np.square(inj))))


def zero_phase_lp(x, fc=2.5):
    f = tf.Butterworth2(fc_hz=fc)
    y = np.array([f.step(float(v)) for v in x])
    f = tf.Butterworth2(fc_hz=fc)
    return np.array([f.step(float(v)) for v in y[::-1]])[::-1]


def envelope(y, ph, f=6.0):
    k = int(round(FS / f))                            # one tremor period: kills the 2f term
    return 2 * np.abs(np.convolve(y * np.exp(-1j * ph), np.ones(k) / k, mode="same"))


def convergence_ms(d, ph, amp):
    env = envelope(d - zero_phase_lp(d), ph)
    onsets = np.nonzero(np.diff((amp > 0).astype(int)) == 1)[0] + 1
    out = []
    for i in onsets:
        seg = env[i:i + 400] < 0.1 * amp[i]
        ok = [j for j in range(len(seg) - 50) if seg[j:j + 50].all()]
        out.append(ok[0] * 10.0 if ok else float("nan"))
    return float(np.nanmedian(out)) if out else float("nan")


def evaluate(make, recs, scen, **kw):
    """Average the metrics over the voluntary records for one tremor scenario."""
    start = int(T_SKIP * FS)
    m = {"residual_db": [], "err_rms_deg": [], "lag_ms": [], "onset_ms": [], "conv_ms": []}
    for x in recs:
        tr, ph, amp = scen[:3]
        y = run(make, x + tr, **kw)
        d = y - x
        m["residual_db"].append(residual_db(d, ph, amp, start))
        m["err_rms_deg"].append(float(np.sqrt(np.mean((y - x)[start:] ** 2))))
        # delay of the tilt with tremor present: compare slow parts only (zero-phase 2.5 Hz low-pass on both)
        xs, ysl = zero_phase_lp(x), zero_phase_lp(y)
        lag = te.movement_lag_ms(xs, ysl)
        if lag is not None:
            m["lag_ms"].append(lag)
        m["onset_ms"] += te.onset_delays_ms(xs, ysl)
        m["conv_ms"].append(convergence_ms(d, ph, amp))
    return {k: (float(np.nanmedian(v)) if len(v) else float("nan")) for k, v in m.items()}


def passthru(make, recs, **kw):
    """Distortion of clean movement (no tremor): RMS(output - input) and lag."""
    errs, lags = [], []
    for x in recs:
        y = run(make, x, **kw)
        errs.append(float(np.sqrt(np.mean((y - x) ** 2))))
        lags.append(te.movement_lag_ms(x, y))
    return float(np.mean(errs)), float(np.median([v for v in lags if v is not None]))


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(REPO, "results", "wflc"))
    ap.add_argument("--tune", action="store_true")
    ap.add_argument("--clip", nargs="+", help="real recordings (imu_live.py --csv or rtt_to_csv.py CSV): run every "
                    "method on them instead of the synthetic tests (no ground truth: tremor = 3-14 Hz band)")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.clip:
        return clip_eval(args.clip, args.out)

    sim = te.synthetic_movement(60)
    recs = [sim["pitch"], sim["roll"]]
    n = len(recs[0])

    if args.tune:
        drift = tremor_drift(n)
        print("tune on drift: mu_f mu_c -> residual dB, lag ms")
        for mu_f in (0.0005, 0.0015, 0.004):
            for mu_c in (0.01, 0.02, 0.04):
                r = evaluate(METHODS[3][3], recs, drift, mu_f=mu_f, mu_c=mu_c)
                print(f"  {mu_f:<7g} {mu_c:<5g} {r['residual_db']:6.1f} {r['lag_ms']:5.1f}")

    freqs = list(range(3, 13))
    fixed = {k: [] for k, *_ in METHODS}
    for f in freqs:
        sc = tremor_fixed(n, f)
        for k, _, _, mk in METHODS:
            fixed[k].append(evaluate(mk, recs, sc)["residual_db"])

    scen = {"drift": tremor_drift(n), "chirp": tremor_chirp(n), "bursts": tremor_bursts(n)}
    rows = []
    for k, label, _, mk in METHODS:
        pt_err, pt_lag = passthru(mk, recs)
        row = {"method": label, "passthru_deg": pt_err, "lag_clean_ms": pt_lag,
               "fixed6_db": fixed[k][freqs.index(6)], "fixed_worst_4_10_db": max(fixed[k][1:8])}
        for s, sc in scen.items():
            r = evaluate(mk, recs, sc)
            row[f"{s}_db"] = r["residual_db"]
            if s == "drift":
                row.update(drift_err_deg=r["err_rms_deg"], drift_lag_ms=r["lag_ms"], drift_onset_ms=r["onset_ms"])
            if s == "bursts":
                row["bursts_conv_ms"] = r["conv_ms"]
        rows.append(row)

    with open(os.path.join(args.out, "summary.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.2f}" if isinstance(v, float) else v) for k, v in r.items()})
    cols = [("method", "method", "{}"), ("fixed6_db", "6 Hz dB", "{:.1f}"),
            ("fixed_worst_4_10_db", "worst 4-10 Hz dB", "{:.1f}"), ("drift_db", "drift dB", "{:.1f}"),
            ("chirp_db", "chirp dB", "{:.1f}"), ("bursts_conv_ms", "to -20 dB ms", "{:.0f}"),
            ("drift_lag_ms", "lag ms", "{:.0f}"), ("drift_onset_ms", "dead-zone onset ms", "{:.0f}"),
            ("drift_err_deg", "cursor err deg", "{:.2f}"), ("passthru_deg", "cursor err, no tremor deg", "{:.2f}")]
    md = ["| " + " | ".join(c[1] for c in cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        md.append("| " + " | ".join(c[2].format(r[c[0]]) for c in cols) + " |")
    with open(os.path.join(args.out, "summary.md"), "w") as fh:
        fh.write("SIMULATED voluntary movement + synthetic tremor (no real recordings yet).\n\n" + "\n".join(md) + "\n")
    print("\n".join(md))
    plots(args.out, freqs, fixed, recs, scen)


# ---------------------------------------------------------------- real clips
def band(x, lo=3.0, hi=14.0):
    """Zero-phase 3-14 Hz part of x (what counts as tremor in a real clip)."""
    return x - zero_phase_lp(x, lo) - (x - zero_phase_lp(x, hi))


def dominant_hz(x):
    sp = np.abs(np.fft.rfft(band(x) * np.hanning(len(x))))
    f = np.fft.rfftfreq(len(x), 1.0 / FS)
    sel = (f >= 3.0) & (f <= 14.0)
    return float(f[sel][np.argmax(sp[sel])])


def clip_eval(paths, out):
    """Real shaking: for each method, tremor-band RMS out / in (dB) and the delay of the slow part (< 2.5 Hz).
    With no ground truth, the 'tremor' is whatever the hand did in 3-14 Hz (zero-phase band-pass)."""
    recs = te.load_records(paths)
    if not recs:
        sys.exit("no usable records (need pitch/roll columns, >= 3 s)")
    allm = [("kf", "Kalman 4 Hz", "#257de0", lambda: tf.KalmanCV())] + \
           [(k, lab, c, mk) for k, lab, c, mk in METHODS if k != "kf"]
    rows = []
    for name, rec in recs:
        for axis in ("pitch", "roll"):
            x = np.asarray(rec[axis], dtype=float)
            bin_ = np.sqrt(np.mean(band(x)[100:] ** 2))
            row = {"record": f"{os.path.basename(name)} {axis}", "tremor_rms_deg": bin_, "peak_hz": dominant_hz(x)}
            w = wflc.WFLCCanceller()
            fh, act = [], []
            for v in x:
                w.step(float(v))
                fh.append(w.f_hz)
                act.append(w.active)
            row["wflc_f_hz"] = float(np.median(np.array(fh)[np.array(act)])) if any(act) else float("nan")
            row["wflc_on_pct"] = 100.0 * float(np.mean(act))
            for k, lab, _, mk in allm:
                y = run(mk, x)
                row[f"{k}_db"] = 20 * math.log10(max(np.sqrt(np.mean(band(y)[100:] ** 2)), 1e-6) / max(bin_, 1e-6))
                lag = te.movement_lag_ms(zero_phase_lp(x), zero_phase_lp(y))
                row[f"{k}_lag_ms"] = float("nan") if lag is None else lag
            rows.append(row)
            if axis == "pitch" and name == recs[0][0]:
                clip_plot(out, name, x, fh, act, {k: (lab, c, run(mk, x)) for k, lab, c, mk in allm})
    keys = list(rows[0])
    with open(os.path.join(out, "clip_summary.csv"), "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=keys)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.2f}" if isinstance(v, float) else v) for k, v in r.items()})
    print("tremor band 3-14 Hz: dB = output / input (more negative = more tremor removed); lag of the slow part")
    print(f"{'record':28s} {'rms':>5s} {'peak':>5s} {'wflc f':>6s} {'on%':>4s}  " +
          "  ".join(f"{k:>12s}" for k, *_ in allm))
    for r in rows:
        print(f"{r['record'][:28]:28s} {r['tremor_rms_deg']:5.2f} {r['peak_hz']:5.1f} {r['wflc_f_hz']:6.2f} "
              f"{r['wflc_on_pct']:4.0f}  " +
              "  ".join(f"{r[k + '_db']:5.1f}dB/{r[k + '_lag_ms']:3.0f}ms" for k, *_ in allm))
    print(f"\nsaved {os.path.join(out, 'clip_summary.csv')} and clip_trace.png")
    return 0


def clip_plot(out, name, x, fh, act, ys):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = np.arange(len(x)) / FS
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 5.4), dpi=150, sharex=True,
                                 gridspec_kw={"height_ratios": [1, 2]})
    f_on = np.where(np.array(act), np.array(fh), np.nan)
    a1.plot(t, fh, color="#c8c8c8", lw=1, label="WFLC frequency (canceller off)")
    a1.plot(t, f_on, color="#f2a600", lw=1.5, label="WFLC frequency (canceller on)")
    a1.set_ylabel("Hz", fontsize=9)
    a1.set_title(f"{os.path.basename(name)} pitch: real recording", fontsize=9)
    a1.legend(fontsize=7, frameon=False, loc="upper right")
    _style(a1)
    a2.plot(t, x, color="#c8c8c8", lw=1, label="input (board pitch)")
    for k in ("kf", "kf_n2", "wflc_kf8"):
        lab, c, y = ys[k]
        a2.plot(t, y, color=c, lw=1.3, label=lab)
    a2.set_xlabel("time (s)", fontsize=9)
    a2.set_ylabel("pitch (deg)", fontsize=9)
    a2.legend(fontsize=7, frameon=False, loc="upper left", ncol=2)
    _style(a2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "clip_trace.png"))
    plt.close(fig)


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(True, color="#e5e5e5", lw=0.6)
    ax.tick_params(colors="#555555", labelsize=8)


def plots(out, freqs, fixed, recs, scen):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # 1. residual vs frequency
    fig, ax = plt.subplots(figsize=(6.4, 3.8), dpi=150)
    for k, label, col, _ in METHODS:
        ax.plot(freqs, fixed[k], "-o", color=col, lw=2, ms=4, label=label)
    ax.axhline(-20, color="#555555", lw=1, ls="--")
    ax.text(12, -19, "target -20 dB", ha="right", fontsize=8, color="#555555")
    ax.set_xlabel("tremor frequency (Hz)", fontsize=9)
    ax.set_ylabel("tremor left in output (dB)", fontsize=9)
    ax.set_title("Tremor left after filtering, fixed-frequency tremor 2 deg\n"
                 "SIMULATED tilts + synthetic tremor", fontsize=9)
    _style(ax)
    ax.legend(fontsize=7, frameon=False, loc="lower left")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "residual_vs_freq.png"))
    plt.close(fig)

    # 2. drift: frequency tracking + trace
    x = recs[0]
    tr, ph, amp, f_true = scen["drift"]
    w = wflc.WFLCCanceller()
    y_w, f_est = [], []
    for v in x + tr:
        y_w.append(w.step(float(v)))
        f_est.append(w.f_hz)
    t = np.arange(len(x)) / FS
    ys = {k: run(mk, x + tr) for k, _, _, mk in METHODS}
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 5.4), dpi=150, sharex=True,
                                 gridspec_kw={"height_ratios": [1, 2]})
    a1.plot(t, f_true, color="#9c9c9c", lw=2, label="true tremor frequency")
    a1.plot(t, f_est, color="#f2a600", lw=1.5, label="WFLC estimate")
    a1.set_ylabel("Hz", fontsize=9)
    a1.set_title("Drifting tremor (6 +- 1.5 Hz, 1-3 deg) on SIMULATED tilts", fontsize=9)
    a1.legend(fontsize=7, frameon=False, loc="upper right")
    _style(a1)
    a2.plot(t, x + tr, color="#c8c8c8", lw=1, label="input (tilt + tremor)")
    a2.plot(t, x, color="#555555", lw=1, ls="--", label="tilt only (ideal)")
    for k, label, col, _ in METHODS:
        if k in ("kf", "kf_n2", "wflc_kf8"):
            a2.plot(t, ys[k], color=col, lw=1.5, label=label)
    a2.set_xlim(20, 30)
    sel = (t >= 20) & (t <= 30)
    a2.set_ylim((x + tr)[sel].min() - 3, (x + tr)[sel].max() + 8)
    a2.set_xlabel("time (s)", fontsize=9)
    a2.set_ylabel("pitch (deg)", fontsize=9)
    a2.legend(fontsize=7, frameon=False, loc="upper left", ncol=2)
    _style(a2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "drift_trace.png"))
    plt.close(fig)

    # 3. bursts: envelope of the tremor left
    tr, ph, amp = scen["bursts"]
    fig, ax = plt.subplots(figsize=(6.4, 3.6), dpi=150)
    for k, label, col, mk in METHODS:
        if k not in ("kf", "kf_n2", "wflc_kf8"):
            continue
        d = run(mk, recs[0] + tr) - recs[0]
        env = envelope(d - zero_phase_lp(d), ph)
        ax.plot(t, 20 * np.log10(np.maximum(env, 1e-3) / 2.0), color=col, lw=1.5, label=label)
    ax.axhline(-20, color="#555555", lw=1, ls="--")
    for t0 in (4, 12, 20):
        ax.axvspan(t0, t0 + 4, color="#f2f2f2", zorder=0)
    ax.set_xlim(3, 25)
    ax.set_ylim(-45, 5)
    ax.set_xlabel("time (s); shaded = tremor on", fontsize=9)
    ax.set_ylabel("tremor envelope in output (dB re 2 deg)", fontsize=9)
    ax.set_title("Tremor starting and stopping (6 Hz, 2 deg bursts), SIMULATED tilts", fontsize=9)
    _style(ax)
    ax.legend(fontsize=7, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "bursts.png"))
    plt.close(fig)


if __name__ == "__main__":
    sys.exit(main())
