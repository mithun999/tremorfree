#!/usr/bin/env python3
"""Bode-style comparison: WFLC and WFLC + Kalman 8 Hz (board defaults, PR 11) vs Kalman 4 Hz and Kalman 4 Hz +
6 Hz notch (Q=2, Q=1).

    python tools/bode_wflc.py          # -> results/wflc/bode_wflc.png, bode_wflc.md

The Kalman and notch filters are linear, so their curves are exact (from the difference equations). The WFLC is
adaptive, so it has no transfer function: its "response" depends on what else is in the signal. Measured here
by steady-state sine tests (sample by sample, tools/wflc.py = same maths as the C code):

  A. while cancelling a 6 Hz tremor (2 deg): a small probe sine (0.5 deg) at f is added after the WFLC has
     locked (10 s); gain and phase of the probe through the filter by lock-in over the next 10 s (Hann window).
     This is what slow voluntary movement and other frequencies see while the canceller is on.
  B. single sine on its own (2 deg) at f, no other tremor: the WFLC treats a steady sine in about 3.5-10.5 Hz
     as tremor and removes it (it needs longer than this 10 s test to climb from 6 Hz to 11-13 Hz); below
     3.5 Hz it stays off (output = input).
Group delay of the measured curves = -d(phase)/d(omega) from neighbouring points.
"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402
import wflc  # noqa: E402

FS = tf.FS_HZ
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TABLE_F = (0.5, 1.0, 4.0, 6.0, 8.0, 10.0)
C = {"kf": "#257de0", "n2": "#f47230", "n1": "#00b894", "w": "#f2a600", "wk": "#ee7fac"}
L = {"kf": "Kalman 4 Hz", "n2": "Kalman 4 Hz + notch 6 Hz Q=2", "n1": "Kalman 4 Hz + notch 6 Hz Q=1",
     "w": "WFLC alone", "wk": "WFLC + Kalman 8 Hz"}


def notch_resp(f, q, f0=6.0):
    (b0, b1, b2), (a1, a2) = wflc.notch_coeffs(f0, q)
    z = np.exp(-2j * np.pi * np.asarray(f) / FS)
    return (b0 + b1 * z + b2 * z * z) / (1 + a1 * z + a2 * z * z)


def analytic(f):
    kf = tf.freq_response("kf", f)
    return {"kf": kf, "n2": kf * notch_resp(f, 2.0), "n1": kf * notch_resp(f, 1.0)}


def make(kind):
    if kind == "w":
        return wflc.WFLCCanceller()
    return wflc.Cascade(wflc.WFLCCanceller(), tf.KalmanCV(q=tf.KF8_Q))


def lockin(y, f, i0, n):
    t = np.arange(i0, i0 + n) / FS
    w = np.hanning(n)
    return 2 * np.sum(y[i0:i0 + n] * w * np.exp(-2j * np.pi * f * t)) / w.sum()


def measure(kind, f, mode):
    """Complex gain at f. mode 'probe': 6 Hz 2 deg tremor + 0.5 deg probe from 10 s; 'single': 2 deg sine only."""
    n_lock, n_meas = (1000, 1000) if mode == "probe" else (1000, 500)
    n = n_lock + n_meas
    t = np.arange(n) / FS
    amp = 0.5 if mode == "probe" else 2.0
    x = amp * np.sin(2 * np.pi * f * t)
    if mode == "probe":
        x = x * (t >= n_lock / FS) + 2.0 * np.sin(2 * np.pi * 6.0 * t)
    flt = make(kind)
    y = np.array([flt.step(float(v)) for v in x])
    xin = amp * np.sin(2 * np.pi * f * t)
    return lockin(y, f, n_lock, n_meas) / lockin(xin, f, n_lock, n_meas)


def group_delay(f, h):
    ph = np.unwrap(np.angle(h))
    return -np.gradient(ph, 2 * np.pi * np.asarray(f)) * 1000.0


def main():
    out = os.path.join(REPO, "results", "wflc")
    os.makedirs(out, exist_ok=True)
    fd = np.geomspace(0.2, 15.0, 400)
    an = analytic(fd)
    # measured grid: log spaced + table points, skip +-0.3 Hz around the 6 Hz tremor in the probe test
    fm = np.unique(np.r_[np.geomspace(0.2, 15.0, 70), TABLE_F])
    fp = fm[np.abs(fm - 6.0) > 0.3]
    meas_p = {k: np.array([measure(k, f, "probe") for f in fp]) for k in ("w", "wk")}
    meas_s = {k: np.array([measure(k, f, "single") for f in fm]) for k in ("w", "wk")}

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(4, 1, sharex=True, figsize=(9, 11.5), gridspec_kw={"height_ratios": [3, 2, 2, 2]})
    a_mag, a_ph, a_gd, a_single = axs
    for k in ("kf", "n2", "n1"):
        h = an[k]
        a_mag.semilogx(fd, 20 * np.log10(np.abs(h)), color=C[k], lw=2, label=L[k])
        a_ph.semilogx(fd, np.degrees(np.unwrap(np.angle(h))), color=C[k], lw=2)
        a_gd.semilogx(fd, group_delay(fd, h), color=C[k], lw=2)
    for k in ("w", "wk"):
        h = meas_p[k]
        lab = L[k] + " (measured, locked on 6 Hz tremor)"
        lo, hi = fp < 6.0, fp > 6.0                       # no line / derivative across the 6 Hz gap
        for j, sel in enumerate((lo, hi)):
            a_mag.semilogx(fp[sel], 20 * np.log10(np.abs(h[sel])), "-o", color=C[k], lw=2, ms=3,
                           label=lab if j == 0 else None)
            a_ph.semilogx(fp[sel], np.degrees(np.angle(h[sel])), "-o", color=C[k], lw=2, ms=3)
            a_gd.semilogx(fp[sel], group_delay(fp[sel], h[sel]), "-o", color=C[k], lw=2, ms=3)
        a_mag.plot([6.0], [-45], marker="v", color=C[k], ms=8, mec="white", mew=1.5, zorder=5)
        hs = meas_s[k]
        a_single.semilogx(fm, np.maximum(20 * np.log10(np.abs(hs)), -60), "-o", color=C[k], lw=2, ms=3,
                          label=L[k])
    a_single.semilogx(fd, 20 * np.log10(np.abs(an["kf"])), color=C["kf"], lw=2, label=L["kf"])
    for ax in axs:
        ax.axvspan(4, 12, color="#f2f2f2", zorder=0)
        ax.axvline(6.0, color="#555555", lw=0.8, ls=":")
        ax.grid(True, which="both", color="#e5e5e5", lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.tick_params(labelsize=8, colors="#555555")
    a_mag.axhline(-20, color="#555555", lw=1, ls="--")
    a_mag.text(0.21, -19, "-20 dB target", fontsize=8, color="#555555")
    a_mag.text(6.15, -44, "6 Hz tremor cancelled (< -40 dB)", fontsize=7, color="#555555")
    a_mag.set_ylim(-50, 5)
    a_mag.set_ylabel("magnitude (dB)", fontsize=9)
    a_mag.set_title("Tremor filters, fs = 100 Hz. Kalman/notch: exact. WFLC: measured with sine tests "
                    "(adaptive, no fixed response)", fontsize=9)
    a_mag.legend(fontsize=7, frameon=False, loc="lower left")
    a_ph.set_ylabel("phase (deg)", fontsize=9)
    a_gd.set_ylabel("group delay (ms)", fontsize=9)
    a_gd.set_ylim(-60, 120)
    a_single.set_ylim(-62, 5)
    a_single.set_ylabel("magnitude (dB)", fontsize=9)
    a_single.set_title("A single sine on its own (no other tremor): WFLC removes any steady sine in "
                       "about 3.5-10.5 Hz, passes slower ones", fontsize=9)
    a_single.legend(fontsize=7, frameon=False, loc="lower left")
    a_single.set_xlabel("frequency (Hz)  (shaded: tremor band 4-12 Hz)", fontsize=9)
    fig.tight_layout()
    png = os.path.join(out, "bode_wflc.png")
    fig.savefig(png, dpi=150)
    plt.close(fig)

    # table
    def at(f, k):
        if k in an:
            h = analytic(np.array([f]))[k][0]
            gd = group_delay(np.array([f - 0.01, f, f + 0.01]), analytic(np.array([f - 0.01, f, f + 0.01]))[k])[1]
            return 20 * math.log10(abs(h)), math.degrees(np.angle(h)), gd
        if abs(f - 6.0) < 0.3:
            return None
        h3 = np.array([measure(k, ff, "probe") for ff in (f * 0.97, f, f * 1.03)])
        return 20 * math.log10(abs(h3[1])), math.degrees(np.angle(h3[1])), \
            group_delay(np.array([f * 0.97, f, f * 1.03]), h3)[1]

    lines = ["| method | " + " | ".join(f"{f:g} Hz" for f in TABLE_F) + " |", "|---|" + "---|" * len(TABLE_F)]
    for k in ("kf", "n2", "n1", "w", "wk"):
        cells = []
        for f in TABLE_F:
            v = at(f, k)
            if v is None:
                cells.append("< -40 dB (tremor removed)")
            elif v[0] < -100:
                cells.append("notch zero (-inf dB)")
            else:
                cells.append(f"{v[0]:.1f} dB, {v[1]:.0f} deg, {v[2]:.0f} ms")
        lines.append(f"| {L[k]} | " + " | ".join(cells) + " |")
    md = ("Gain, phase and group delay. WFLC rows: measured while it cancels a 6 Hz, 2 deg tremor (probe 0.5 deg); "
          "at 6 Hz the value is what is left of the tremor itself.\n\n" + "\n".join(lines) + "\n")
    with open(os.path.join(out, "bode_wflc.md"), "w") as fh:
        fh.write(md)
    print(md)
    print("saved", png)


if __name__ == "__main__":
    main()
