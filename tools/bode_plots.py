#!/usr/bin/env python3
"""Bode plots (magnitude, phase, group delay) of the three tremor filters as the board runs them at 100 Hz,
plus their exact transfer functions H(z) = B(z^-1) / A(z^-1).

    pip install numpy matplotlib
    python tools/bode_plots.py                      # -> results/bode/*.png and transfer_functions.md
    python tools/bode_plots.py --out figs --fmax 50

Settings are the defaults of firmware/src/tremor_filter.h (mirrored in tools/tremor_filters.py):
  moving average N = 11, Butterworth 2nd order fc = 4 Hz (bilinear, pre-warped),
  constant-velocity Kalman q = 2.5 deg^2/s^3, r = 0.01 deg^2. In steady state the Kalman filter is an alpha-beta
  filter with fixed gains alpha = K0, beta = K1 * dt (the board starts from this steady-state covariance, so it
  runs at these gains from the first sample).
Butterworth coefficients are computed in float32 exactly as tr_bw_init() does on the board.
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FS = tf.FS_HZ
DT = 1.0 / FS
COLORS = {"ma": "#257de0", "bw": "#f47230", "kf": "#00b894"}
NAMES = {"ma": "Moving average", "bw": "Butterworth", "kf": "Kalman (alpha-beta)"}


def bw_coeffs_float32(fc_hz=tf.BW_FC_HZ, fs_hz=FS):
    """tr_bw_init() in float32: returns b = [b0, b1, b2], a = [1, a1, a2]."""
    f = np.float32
    k = f(np.tan(f(np.pi) * f(fc_hz) / f(fs_hz)))
    sq2k = f(1.41421356) * k
    norm = f(1.0) + sq2k + k * k
    b0 = (k * k) / norm
    a1 = (f(2.0) * (k * k - f(1.0))) / norm
    a2 = ((f(1.0) - sq2k) + k * k) / norm
    return np.array([b0, f(2.0) * b0, b0], dtype=float), np.array([1.0, a1, a2], dtype=float)


def kf_gains(q=tf.KF_Q, r=tf.KF_R, dt=DT):
    """Steady-state Kalman gains (K0, K1) of the constant-velocity filter -> alpha = K0, beta = K1 * dt."""
    p00, p01, p11 = tf.kalman_steady_p(q, r, dt)
    a00 = p00 + 2 * dt * p01 + dt * dt * p11 + q * dt ** 3 / 3
    a01 = p01 + dt * p11 + q * dt * dt / 2
    return a00 / (a00 + r), a01 / (a00 + r)


def transfer_functions():
    """{method: (b, a, description)} with H(z) = sum b_k z^-k / sum a_k z^-k."""
    n = tf.MA_N
    tfs = {"ma": (np.full(n, 1.0 / n), np.array([1.0]), f"N = {n}")}
    b, a = bw_coeffs_float32()
    tfs["bw"] = (b, a, f"fc = {tf.BW_FC_HZ:g} Hz")
    k0, k1 = kf_gains()
    alpha, beta = k0, k1 * DT
    # alpha-beta filter, output = position estimate:
    #   H(z) = (alpha + (beta - alpha) z^-1) / (1 + (alpha + beta - 2) z^-1 + (1 - alpha) z^-2)
    tfs["kf"] = (np.array([alpha, beta - alpha]), np.array([1.0, alpha + beta - 2.0, 1.0 - alpha]),
                 f"q = {tf.KF_Q:g}, r = {tf.KF_R:g}: alpha = {alpha:.6f}, beta = {beta:.6f}")
    return tfs


def response(b, a, f_hz):
    zinv = np.exp(-2j * np.pi * np.asarray(f_hz) / FS)
    num = sum(bk * zinv ** k for k, bk in enumerate(b))
    den = sum(ak * zinv ** k for k, ak in enumerate(a))
    return num / den


def group_delay_ms(b, a, f_hz):
    df = 1e-3
    ph_hi = np.unwrap(np.angle(response(b, a, f_hz + df)))
    ph_lo = np.unwrap(np.angle(response(b, a, f_hz - df)))
    d = np.angle(np.exp(1j * (ph_hi - ph_lo)))           # phase step, wrapped to +-pi
    return -d / (2 * np.pi * 2 * df) * 1000.0


def bode(ax_mag, ax_ph, ax_gd, items, f, tremor_hz):
    at6 = []
    for m, (b, a, desc) in items:
        h = response(b, a, f)
        mag = 20 * np.log10(np.maximum(np.abs(h), 1e-12))
        ph = np.degrees(np.unwrap(np.angle(h)))
        gd = group_delay_ms(b, a, f)
        # The moving average has zeros on the unit circle (multiples of 100/N Hz): there the phase jumps by
        # 180 deg and the group delay is undefined, so those points are left out.
        dead = (np.abs(h) < 0.01) if m == "ma" else np.zeros(len(f), dtype=bool)
        ph = np.where(dead, np.nan, ph)
        gd = np.where(dead, np.nan, gd)
        label = f"{NAMES[m]} ({desc.split(':')[0]})"
        ax_mag.semilogx(f, mag, color=COLORS[m], lw=2, label=label)
        ax_ph.semilogx(f, ph, color=COLORS[m], lw=2, label=label)
        ax_gd.semilogx(f, gd, color=COLORS[m], lw=2, label=label)
        g6 = 20 * np.log10(abs(response(b, a, [tremor_hz])[0]))
        ax_mag.plot([tremor_hz], [g6], "o", color=COLORS[m], ms=8, mec="white", mew=2, zorder=5)
        at6.append(f"{NAMES[m].split(' (')[0]}: {g6:.1f} dB")
    for ax in (ax_mag, ax_ph, ax_gd):
        ax.axvspan(4, 12, color="#efefef", zorder=0)
        ax.axvline(tremor_hz, color="#555555", lw=1, ls=":")
        ax.grid(True, which="both", alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
    ax_mag.text(0.99, 0.97, f"gain at {tremor_hz:g} Hz\n" + "\n".join(at6), transform=ax_mag.transAxes,
                ha="right", va="top", fontsize=8, color="#333333",
                bbox=dict(boxstyle="round,pad=0.4", fc="white", ec="#cccccc"))
    ax_mag.axhline(-3.0103, color="#555555", lw=0.8, ls="--")
    ax_mag.text(f[0] * 1.1, -6.5, "-3 dB", fontsize=8, color="#555555")
    ax_mag.text(4.3, 3.0, "tremor band 4-12 Hz", fontsize=8, color="#555555")
    ax_mag.set_ylim(-50, 6)
    ax_mag.set_ylabel("magnitude (dB)")
    ax_ph.set_ylabel("phase (deg)")
    ax_gd.set_ylabel("group delay (ms)")
    ax_gd.set_ylim(-20, 120)              # the Kalman filter has negative group delay above ~7 Hz
    ax_gd.set_xlabel("frequency (Hz)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(REPO, "results", "bode"))
    ap.add_argument("--fmax", type=float, default=50.0, help="highest frequency shown (Nyquist = 50 Hz)")
    ap.add_argument("--tremor-hz", type=float, default=6.0)
    args = ap.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(args.out, exist_ok=True)
    tfs = transfer_functions()
    f = np.logspace(np.log10(0.1), np.log10(min(args.fmax, FS / 2 - 0.01)), 2000)

    # Check: the closed-form alpha-beta H(z) equals the Kalman filter as implemented (steady state).
    h_impl = tf.freq_response("kf", [0.5, 2.0, 6.0, 20.0])
    h_tf = response(tfs["kf"][0], tfs["kf"][1], [0.5, 2.0, 6.0, 20.0])
    assert np.allclose(h_impl, h_tf, atol=1e-9), (h_impl, h_tf)

    def figure(items, name, title):
        fig, (a1, a2, a3) = plt.subplots(3, 1, sharex=True, figsize=(9, 9))
        bode(a1, a2, a3, items, f, args.tremor_hz)
        a1.legend(loc="lower left", fontsize=8, frameon=False)
        fig.suptitle(title, fontsize=11)
        fig.tight_layout()
        path = os.path.join(args.out, name)
        fig.savefig(path, dpi=150)
        plt.close(fig)
        print("saved", path)

    figure(list(tfs.items()), "bode_all.png", "Tremor filters at fs = 100 Hz: Bode plot")
    for m, v in tfs.items():
        figure([(m, v)], f"bode_{m}.png", f"{NAMES[m]}, {v[2]} (fs = 100 Hz)")

    # Transfer functions as text (report-ready Markdown).
    lines = ["# Tremor filter transfer functions (fs = 100 Hz)", "",
             "H(z) = (b0 + b1 z^-1 + ... ) / (1 + a1 z^-1 + a2 z^-2), from `tools/bode_plots.py`.", ""]
    b, a, d = tfs["ma"]
    lines += ["## Moving average, " + d, "",
              f"H(z) = (1/{len(b)}) * sum_(k=0..{len(b) - 1}) z^-k, all b_k = 1/{len(b)} = {b[0]:.9f}, a = [1]", ""]
    b, a, d = tfs["bw"]
    lines += ["## Butterworth, 2nd order, " + d + " (bilinear transform with pre-warping; float32 as on the board)", "",
              f"b0 = {b[0]:.9f}", f"b1 = {b[1]:.9f}", f"b2 = {b[2]:.9f}",
              f"a1 = {a[1]:.9f}", f"a2 = {a[2]:.9f}",
              f"poles at |z| = {abs(np.roots(a)[0]):.4f}, DC gain = {sum(b) / sum(a):.6f}", ""]
    b, a, d = tfs["kf"]
    k0, k1 = kf_gains()
    lines += ["## Kalman, constant velocity, steady state = alpha-beta filter", "",
              f"q = {tf.KF_Q:g} deg^2/s^3, r = {tf.KF_R:g} deg^2, dt = {DT:g} s",
              f"steady-state gains K0 = {k0:.6f}, K1 = {k1:.6f} 1/s",
              f"alpha = K0 = {b[0]:.6f}, beta = K1 * dt = {b[0] + b[1]:.6f}", "",
              "H(z) = (alpha + (beta - alpha) z^-1) / (1 + (alpha + beta - 2) z^-1 + (1 - alpha) z^-2)", "",
              f"b0 = {b[0]:.9f}", f"b1 = {b[1]:.9f}", f"a1 = {a[1]:.9f}", f"a2 = {a[2]:.9f}",
              f"poles at |z| = {abs(np.roots(a)[0]):.4f}, DC gain = {sum(b) / sum(a):.6f}", "",
              "## Key numbers", "",
              "| filter | -3 dB (Hz) | gain at 6 Hz (dB) | phase at 6 Hz (deg) | group delay 0.5 / 1 / 2 Hz (ms) | peak gain (dB) |",
              "|---|---|---|---|---|---|"]
    fine = np.linspace(0.01, 49.9, 20000)
    for m, (b, a, d) in tfs.items():
        h = response(b, a, fine)
        g = 20 * np.log10(np.abs(h))
        pk = int(np.argmax(g))
        f3 = fine[pk + np.nonzero(g[pk:] <= -3.0103)[0][0]]
        h6 = response(b, a, [args.tremor_hz])[0]
        gds = [float(group_delay_ms(b, a, np.array([x]))[0]) for x in (0.5, 1.0, 2.0)]
        lines.append(f"| {NAMES[m]} | {f3:.2f} | {20 * np.log10(abs(h6)):.2f} | {np.degrees(np.angle(h6)):.1f} "
                     f"| {gds[0]:.0f} / {gds[1]:.0f} / {gds[2]:.0f} | {max(g[pk], 0):.2f} |")
    path = os.path.join(args.out, "transfer_functions.md")
    with open(path, "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("saved", path)
    print("\n".join(lines))


if __name__ == "__main__":
    main()
