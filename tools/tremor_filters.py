"""TremorFree tremor filters for pitch/roll at 100 Hz (Python reference; the board runs firmware/src/tremor_filter.c).

Three methods, the same as in the team's Finger Piano report (sections 2.4.2-2.4.4), tuned for hand angles:

    ma   moving average of N samples (FIR, linear phase, delay (N-1)/2 samples)
    bw   2nd-order Butterworth low-pass, bilinear transform with pre-warping, one biquad (TDF-II)
    kf   constant-velocity Kalman filter, state [angle, rate],
             F = [[1, dt], [0, 1]],  Q = q [[dt^3/3, dt^2/2], [dt^2/2, dt]],  H = [1, 0],  R = r
         r = measurement noise of the angle at rest (deg^2), q (deg^2/s^3) sets the bandwidth.
         Low delay for steady movements; weaker tremor cut than the Butterworth.
    wflc WFLC adaptive tremor canceller (tools/wflc.py) then Kalman with q = KF8_Q (Dec 10 study,
         docs/dec10-wflc.md). Adaptive, so it has no fixed frequency response.
    none pass-through (for comparison)

Every filter starts settled at its first sample (no start-up transient), like the C code.
The defaults below MUST match firmware/src/tremor_filter.h; tools/check_tremor_c.py checks that the C code gives the
same output as this file.

Pure Python (no numpy) so the step-by-step code reads like the C code. The analysis helpers at the end
(frequency response, Kalman tuning) use numpy.
"""

import math

FS_HZ = 100.0
DT_S = 1.0 / FS_HZ

# ---- defaults (keep in step with firmware/src/tremor_filter.h) ----
MA_N = 11              # 11 samples = 110 ms window, -3 dB near 0.443 * 100 / 11 = 4.0 Hz
BW_FC_HZ = 4.0         # Butterworth cut-off
KF_R = 0.01            # deg^2: about +-0.1 deg wobble of the complementary-filter angle at rest
KF_Q = 2.5             # deg^2/s^3: with KF_R gives a 4 Hz -3 dB bandwidth (see kalman_q_for_bandwidth)

KF8_Q = 47.2483198     # deg^2/s^3: Kalman after the WFLC, -3 dB at 8 Hz (= kalman_q_for_bandwidth(8, KF_R))

METHODS = ("none", "ma", "bw", "kf", "wflc")


class PassThrough:
    name = "none"

    def __init__(self, **_):
        pass

    def reset(self):
        pass

    def step(self, x):
        return x


class MovingAverage:
    """y[n] = mean of the last N inputs. Starts with the buffer full of the first sample."""
    name = "ma"

    def __init__(self, n=MA_N, **_):
        self.n = int(n)
        self.reset()

    def reset(self):
        self.buf = None
        self.pos = 0

    def step(self, x):
        if self.buf is None:
            self.buf = [x] * self.n
        self.buf[self.pos] = x
        self.pos = (self.pos + 1) % self.n
        s = 0.0
        for v in self.buf:             # plain sum each time (no running-sum drift), same as the C code
            s += v
        return s / self.n


def butter2_coeffs(fc_hz=BW_FC_HZ, fs_hz=FS_HZ):
    """(b0, b1, b2, a1, a2) of a 2nd-order Butterworth low-pass, bilinear transform with pre-warping."""
    k = math.tan(math.pi * fc_hz / fs_hz)
    norm = 1.0 + math.sqrt(2.0) * k + k * k
    b0 = k * k / norm
    return b0, 2.0 * b0, b0, 2.0 * (k * k - 1.0) / norm, (1.0 - math.sqrt(2.0) * k + k * k) / norm


class Butterworth2:
    """One biquad, transposed direct form II. Starts settled at the first sample."""
    name = "bw"

    def __init__(self, fc_hz=BW_FC_HZ, fs_hz=FS_HZ, **_):
        self.b0, self.b1, self.b2, self.a1, self.a2 = butter2_coeffs(fc_hz, fs_hz)
        self.reset()

    def reset(self):
        self.started = False
        self.z1 = self.z2 = 0.0

    def step(self, x):
        if not self.started:
            # State of a filter that has seen x forever (output = x).
            self.z1 = x * (1.0 - self.b0)
            self.z2 = x * (self.b2 - self.a2)
            self.started = True
        y = self.b0 * x + self.z1
        self.z1 = self.b1 * x - self.a1 * y + self.z2
        self.z2 = self.b2 * x - self.a2 * y
        return y


def kalman_steady_p(q=KF_Q, r=KF_R, dt=DT_S, iters=300):
    """Steady-state predicted covariance (P00, P01, P11) after the update, by iterating the Riccati equation.
    Used as the starting covariance so the filter has its final bandwidth from the first sample."""
    p00, p01, p11 = r, 0.0, r / (dt * dt)
    q00, q01, q11 = q * dt ** 3 / 3.0, q * dt * dt / 2.0, q * dt
    for _ in range(iters):
        # predict
        a00 = p00 + 2.0 * dt * p01 + dt * dt * p11 + q00
        a01 = p01 + dt * p11 + q01
        a11 = p11 + q11
        # update
        s = a00 + r
        k0, k1 = a00 / s, a01 / s
        p00, p01, p11 = (1.0 - k0) * a00, (1.0 - k0) * a01, a11 - k1 * a01
    return p00, p01, p11


class KalmanCV:
    """Constant-velocity Kalman filter (Finger Piano report 2.4.4, without the spike gate: the
    complementary-filter angle has no spikes). Output = position estimate."""
    name = "kf"

    def __init__(self, q=KF_Q, r=KF_R, dt=DT_S, **_):
        self.q, self.r, self.dt = q, r, dt
        self.q00, self.q01, self.q11 = q * dt ** 3 / 3.0, q * dt * dt / 2.0, q * dt
        self.p_init = kalman_steady_p(q, r, dt)
        self.reset()

    def reset(self):
        self.started = False
        self.p = self.v = 0.0
        self.p00, self.p01, self.p11 = self.p_init

    def step(self, z):
        if not self.started:
            self.p, self.v = z, 0.0
            self.started = True
            return z
        dt = self.dt
        # predict: x = F x, P = F P F' + Q
        pp = self.p + dt * self.v
        a00 = self.p00 + 2.0 * dt * self.p01 + dt * dt * self.p11 + self.q00
        a01 = self.p01 + dt * self.p11 + self.q01
        a11 = self.p11 + self.q11
        # correct
        innov = z - pp
        s = a00 + self.r
        k0, k1 = a00 / s, a01 / s
        self.p = pp + k0 * innov
        self.v = self.v + k1 * innov
        self.p00, self.p01, self.p11 = (1.0 - k0) * a00, (1.0 - k0) * a01, a11 - k1 * a01
        return self.p


def make(method, **params):
    """Filter object by name: none, ma, bw, kf, wflc. params: n (ma), fc_hz (bw), q, r (kf), WFLC settings (wflc)."""
    if method == "wflc":
        import wflc   # tools/wflc.py (imports this module, so import here)
        return wflc.Cascade(wflc.WFLCCanceller(**params), KalmanCV(q=KF8_Q))
    return {"none": PassThrough, "ma": MovingAverage, "bw": Butterworth2, "kf": KalmanCV}[method](**params)


def run(method, xs, **params):
    """Filter a whole list/array; returns a list."""
    f = make(method, **params)
    return [f.step(float(x)) for x in xs]


# ---------------------------------------------------------------- analysis (numpy)
def freq_response(method, freqs_hz, fs_hz=FS_HZ, **params):
    """Complex steady-state response H(e^jw) at the given frequencies (exact, from the difference equation)."""
    import numpy as np
    f = np.asarray(freqs_hz, dtype=float)
    zinv = np.exp(-2j * np.pi * f / fs_hz)
    if method == "none":
        return np.ones_like(zinv)
    if method == "ma":
        n = int(params.get("n", MA_N))
        return sum(zinv ** k for k in range(n)) / n
    if method == "bw":
        b0, b1, b2, a1, a2 = butter2_coeffs(params.get("fc_hz", BW_FC_HZ), fs_hz)
        return (b0 + b1 * zinv + b2 * zinv ** 2) / (1 + a1 * zinv + a2 * zinv ** 2)
    if method == "kf":
        q, r = params.get("q", KF_Q), params.get("r", KF_R)
        dt = 1.0 / fs_hz
        p00, p01, p11 = kalman_steady_p(q, r, dt)
        a00 = p00 + 2 * dt * p01 + dt * dt * p11 + q * dt ** 3 / 3
        a01 = p01 + dt * p11 + q * dt * dt / 2
        k = np.array([a00, a01]) / (a00 + r)
        F = np.array([[1.0, dt], [0.0, 1.0]])
        A = (np.eye(2) - np.outer(k, [1.0, 0.0])) @ F        # x[n] = A x[n-1] + k z[n]
        out = []
        for zi in zinv:
            z = 1.0 / zi
            x = np.linalg.solve(z * np.eye(2) - A, k * z)
            out.append(x[0])
        return np.array(out)
    raise ValueError(method)


def group_delay_ms(method, f_hz, fs_hz=FS_HZ, **params):
    """Group delay at f_hz (ms), from the phase slope."""
    import numpy as np
    df = 0.01
    h = freq_response(method, [f_hz - df, f_hz + df], fs_hz, **params)
    ph = np.unwrap(np.angle(h))
    return -(ph[1] - ph[0]) / (2 * np.pi * 2 * df) * 1000.0


def gain_db(method, f_hz, fs_hz=FS_HZ, **params):
    import numpy as np
    return float(20 * np.log10(abs(freq_response(method, [f_hz], fs_hz, **params)[0])))


def cutoff_hz(method, fs_hz=FS_HZ, **params):
    """Lowest frequency above the pass band where the gain falls to -3 dB (after any peak)."""
    import numpy as np
    f = np.arange(0.05, fs_hz / 2, 0.01)
    g = 20 * np.log10(np.abs(freq_response(method, f, fs_hz, **params)))
    peak = int(np.argmax(g))
    below = np.nonzero(g[peak:] <= -3.0103)[0]
    return float(f[peak + below[0]]) if len(below) else float("nan")


def kalman_q_for_bandwidth(fc_hz, r=KF_R, fs_hz=FS_HZ):
    """q that gives the Kalman filter a -3 dB point at fc_hz for this r (bisection on log q)."""
    lo, hi = math.log(1e-6), math.log(1e9)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if cutoff_hz("kf", fs_hz, q=math.exp(mid), r=r) < fc_hz:
            lo = mid
        else:
            hi = mid
    return math.exp(0.5 * (lo + hi))
