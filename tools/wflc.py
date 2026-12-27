"""WFLC adaptive tremor canceller and fixed notch, for pitch/roll at 100 Hz (Python study, Dec 10).

WFLC = weighted-frequency Fourier linear combiner (Riviere, Rader & Thakor 1998). Two stages share one phase:

  1. WFLC tracks the tremor frequency w0. It sees only the tremor band (band-pass 3-14 Hz, so slow voluntary
     tilts do not pull it) and fits  s ~ a sin(phi) + b cos(phi),  phi += w0 each sample, adapting a, b and w0
     by LMS on the fit error e:
         w0 += 2 mu_f e (a cos(phi) - b sin(phi)) / power      (power-normalised so any tremor size adapts alike)
         a  += 2 mu_w e sin(phi),   b += 2 mu_w e cos(phi)
     w0 is frozen while the band power is below the gate (no tremor), and clamped to f_min..f_max.
  2. FLC canceller on the RAW angle with the same phase: tremor_est = c sin(phi) + d cos(phi),
     out = x - tremor_est,  c += 2 mu_c out sin(phi),  d += 2 mu_c out cos(phi).
     With w0 fixed this is exactly an LTI notch at w0 (Glover 1977) of -3 dB width about mu_c * fs / pi Hz,
     so DC and slow movement pass with gain 1. Because the notch follows the tremor, it can be narrow, and a
     narrow notch adds little delay to voluntary motion.

Also here: Notch (fixed RBJ biquad), and Cascade (filters in series, e.g. canceller then Kalman).
Pure Python per-sample code, like the C code would be.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402

FS_HZ = tf.FS_HZ

# ---- defaults (chosen in tools/wflc_eval.py --tune) ----
WFLC_F_INIT_HZ = 6.0
WFLC_F_MIN_HZ = 3.0
WFLC_F_MAX_HZ = 13.0
WFLC_MU_W = 0.02         # WFLC amplitude step (time constant ~ 1 / (2 mu) = 25 samples)
WFLC_MU_F = 0.0015       # WFLC frequency step (power-normalised, rad/sample)
WFLC_MU_C = 0.02         # canceller step: notch width ~ mu_c * fs / pi = 0.64 Hz
WFLC_GATE_DEG = 0.15     # freeze frequency below this band RMS (deg)
WFLC_BAND_HZ = (3.0, 14.0)
WFLC_FIT_RATIO = 0.5     # >0: canceller adapts only while a sinusoid explains this share of the band power
WFLC_POW_ALPHA = 0.03    # band / fit-error power averaging per sample (0.03 = ~0.33 s)
WFLC_HP_STAGES = 2       # 2nd-order high-pass sections in the WFLC band-pass


class Biquad:
    """TDF-II biquad, starts settled at its first input."""

    def __init__(self, b, a):
        self.b0, self.b1, self.b2 = b
        self.a1, self.a2 = a
        self.dc = (self.b0 + self.b1 + self.b2) / (1.0 + self.a1 + self.a2)
        self.started = False
        self.z1 = self.z2 = 0.0

    def step(self, x):
        if not self.started:
            y = self.dc * x
            self.z2 = self.b2 * x - self.a2 * y
            self.z1 = self.b1 * x - self.a1 * y + self.z2
            self.started = True
        y = self.b0 * x + self.z1
        self.z1 = self.b1 * x - self.a1 * y + self.z2
        self.z2 = self.b2 * x - self.a2 * y
        return y


def butter2_hp(fc_hz, fs_hz=FS_HZ):
    k = math.tan(math.pi * fc_hz / fs_hz)
    norm = 1.0 + math.sqrt(2.0) * k + k * k
    b0 = 1.0 / norm
    return (b0, -2.0 * b0, b0), (2.0 * (k * k - 1.0) / norm, (1.0 - math.sqrt(2.0) * k + k * k) / norm)


def notch_coeffs(f0_hz, q, fs_hz=FS_HZ):
    """RBJ cookbook notch: -3 dB width = f0 / Q."""
    w0 = 2.0 * math.pi * f0_hz / fs_hz
    al = math.sin(w0) / (2.0 * q)
    a0 = 1.0 + al
    c = -2.0 * math.cos(w0)
    return (1.0 / a0, c / a0, 1.0 / a0), (c / a0, (1.0 - al) / a0)


class Notch(Biquad):
    name = "notch"

    def __init__(self, f0_hz=6.0, q=2.0, **_):
        super().__init__(*notch_coeffs(f0_hz, q))


class WFLCCanceller:
    name = "wflc"

    def __init__(self, f_init=WFLC_F_INIT_HZ, f_min=WFLC_F_MIN_HZ, f_max=WFLC_F_MAX_HZ, mu_w=WFLC_MU_W,
                 mu_f=WFLC_MU_F, mu_c=WFLC_MU_C, gate_deg=WFLC_GATE_DEG, band=WFLC_BAND_HZ,
                 fit_ratio=WFLC_FIT_RATIO, hp_stages=WFLC_HP_STAGES, pow_alpha=WFLC_POW_ALPHA, **_):
        self.pow_alpha = pow_alpha
        self.w0 = 2.0 * math.pi * f_init / FS_HZ
        self.wmin, self.wmax = 2.0 * math.pi * f_min / FS_HZ, 2.0 * math.pi * f_max / FS_HZ
        self.mu_w, self.mu_f, self.mu_c = mu_w, mu_f, mu_c
        self.gate2 = gate_deg * gate_deg
        self.fit_ratio = fit_ratio
        self.hps = [Biquad(*butter2_hp(band[0])) for _ in range(hp_stages)]
        self.err_pow = 0.0
        self.active = False
        b0, b1, b2, a1, a2 = tf.butter2_coeffs(band[1])
        self.lp = Biquad((b0, b1, b2), (a1, a2))
        self.phi = 0.0
        self.a = self.b = 0.0          # WFLC weights (band-passed signal)
        self.c = self.d = 0.0          # canceller weights (raw signal)
        self.pow = 0.0                 # band power (deg^2), 1-pole average, ~1 s
        self.f_hz = f_init             # for logging

    def step(self, x):
        s = self.lp.step(x)
        for hp in self.hps:
            s = hp.step(s)
        self.pow += self.pow_alpha * (s * s - self.pow)
        self.phi += self.w0
        if self.phi > math.pi:
            self.phi -= 2.0 * math.pi
        sn, cs = math.sin(self.phi), math.cos(self.phi)
        # 1. WFLC: frequency + amplitude of the band-passed tremor
        e = s - (self.a * sn + self.b * cs)
        self.err_pow += self.pow_alpha * (e * e - self.err_pow)
        # tremor present = enough band power AND a sinusoid explains most of it (voluntary moves do not)
        self.active = (self.pow > self.gate2 and self.err_pow < (1.0 - self.fit_ratio) * self.pow
                       and self.w0 > self.wmin * 1.15)   # slow tilts drag w0 to the bottom clamp: not tremor
        if self.pow > self.gate2:
            self.w0 += 2.0 * self.mu_f * e * (self.a * cs - self.b * sn) / (self.pow + 1e-6)
            self.w0 = min(self.wmax, max(self.wmin, self.w0))
        self.a += 2.0 * self.mu_w * e * sn
        self.b += 2.0 * self.mu_w * e * cs
        # 2. canceller on the raw angle
        # the correction never exceeds the tremor the WFLC sees (+50 %), so a voluntary move cannot be "cancelled".
        # (Clamp the correction, not c/d: with a slow tilt in x the weights legitimately ripple at w0.)
        corr = self.c * sn + self.d * cs
        lim = 1.5 * math.sqrt(self.a * self.a + self.b * self.b) + 0.1
        corr = min(lim, max(-lim, corr))
        out = x - corr
        if self.active or self.fit_ratio <= 0.0:
            self.c += 2.0 * self.mu_c * out * sn
            self.d += 2.0 * self.mu_c * out * cs
        else:                          # no tremor: fade the canceller out (~0.5 s), output -> raw angle
            self.c *= 0.98
            self.d *= 0.98
        self.f_hz = self.w0 * FS_HZ / (2.0 * math.pi)
        return out


class Cascade:
    def __init__(self, *stages):
        self.stages = stages

    def step(self, x):
        for s in self.stages:
            x = s.step(x)
        return x
