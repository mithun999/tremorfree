"""Auto notch on PADS (Dec 16, docs/auto-notch.md). Needs the analysis/pads-eval folder (analysis branch) and the PADS
data (PADS_DIR; the PhysioNet open-data mirror https://physionet-open.s3.amazonaws.com/ serves the same files).
    PADS_DIR=... python3 tools/auto_notch_eval.py OUT_DIR          detector threshold grid -> OUT_DIR/detector_grid.md
    PADS_DIR=... python3 tools/auto_notch_eval.py OUT_DIR full     auto notch vs Kalman vs fixed notch -> auto_eval.md
Auto notch on PADS: tremor detector from the rehab-score window stats (gyro 3.5-7.5 Hz RMS, share, mean freq)
switches a notch (tuned to the measured frequency) in front of the 4 Hz Kalman. Grid-search thresholds, then report."""
import os, sys, math, itertools, numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi
PE = os.environ.get("PE_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "analysis", "pads-eval"))
sys.path.insert(0, PE)
import pads_eval as pe
tf = pe.tf
import wflc
FS = 100; HOP = 100; WIN = 200
SOS_LP = butter(2, 15.0, btype="lowpass", fs=FS, output="sos")
SOS_BP = butter(2, (3.5, 7.5), btype="bandpass", fs=FS, output="sos")

def window_stats(gyro_dps):
    """-> list of (end_sample, tremor_rms_dps, share, freq_hz) exactly like ml_score.c (block sums, 2 blocks)."""
    zi = sosfilt_zi(SOS_LP)
    g = np.stack([sosfilt(SOS_LP, gyro_dps[:, i], zi=zi * gyro_dps[0, i])[0] for i in range(3)], 1)
    gb = sosfilt(SOS_BP, g, axis=0)
    dgb = np.diff(gb, axis=0, prepend=gb[:1])
    q = np.stack([(g * g).sum(1), (gb * gb).sum(1), (dgb * dgb).sum(1)], 1)
    nb = len(q) // HOP
    B = q[:nb * HOP].reshape(nb, HOP, 3).sum(1)
    out = []
    for b in range(1, nb):
        S = B[b - 1] + B[b]
        trms = math.sqrt(S[1] / WIN); share = S[1] / (S[0] + 1e-12)
        f = FS / math.pi * math.asin(min(1.0, 0.5 * math.sqrt(S[2] / (S[1] + 1e-12))))
        out.append(((b + 1) * HOP, trms, share, f))
    return out

class Detector:
    def __init__(self, t_on, s_on, t_off_ratio=0.6, s_off_drop=0.1, n_off=2, track=True, f_fixed=4.8):
        self.t_on, self.s_on = t_on, s_on
        self.t_off, self.s_off = t_on * t_off_ratio, s_on - s_off_drop
        self.n_off, self.track, self.f_fixed = n_off, track, f_fixed
        self.on, self.cnt, self.f = False, 0, f_fixed
    def window(self, trms, share, f):
        if not self.on:
            if trms >= self.t_on and share >= self.s_on:
                self.on, self.cnt = True, 0
        else:
            if trms < self.t_off or share < self.s_off:
                self.cnt += 1
                if self.cnt >= self.n_off: self.on = False
            else:
                self.cnt = 0
        if self.on and self.track:
            self.f = min(7.5, max(3.5, f))
        return self.on, self.f

def schedule(stats, n, det):
    """per-sample (on, f) arrays from window decisions (applied from the window's end sample)."""
    on = np.zeros(n, bool); fr = np.full(n, det.f_fixed)
    cur_on, cur_f = False, det.f_fixed
    ends = {e: (t, s, f) for e, t, s, f in stats}
    for i in range(n):
        if i in ends:
            cur_on, cur_f = det.window(*ends[i])
        on[i], fr[i] = cur_on, cur_f
    return on, fr

class AutoNotchKF:
    """y = KF4( x + w (notch(x) - x) ), w ramps 0<->1 in 0.5 s; notch retuned when f changes by > 0.1 Hz."""
    def __init__(self, on, fr, q=1.0, ramp=0.02):
        self.on, self.fr, self.q, self.ramp = on, fr, q, ramp
        self.kf = tf.KalmanCV(q=tf.KF_Q); self.n = wflc.Notch(fr[0], q); self.f = fr[0]; self.w = 0.0; self.i = 0
    def step(self, x):
        i = self.i; self.i += 1
        if abs(self.fr[i] - self.f) > 0.1:
            (self.n.b0, self.n.b1, self.n.b2), (self.n.a1, self.n.a2) = wflc.notch_coeffs(self.fr[i], self.q)
            self.f = self.fr[i]
        nx = self.n.step(x)
        tgt = 1.0 if self.on[i] else 0.0
        self.w = min(tgt, self.w + self.ramp) if tgt > self.w else max(tgt, self.w - self.ramp)
        return self.kf.step(x + self.w * (nx - x))

def det_gyro(rec_path):
    """PADS raw gyro in deg/s (the synthetic movement's rate is added by the caller on the tremor axis)."""
    return np.degrees(pe.load_record(rec_path)[1])

def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    stats = pe.record_stats(); sel = pe.select_records(stats)
    path = lambda r: os.path.join(pe.TIMESERIES, f"{r['id']}_{r['task']}_{r['wrist']}.txt")
    # window stats for every record, with the synthetic movement's rate added (k = 2, the friend's middle speed)
    K = 2
    W = {}
    for i, r in enumerate(stats):
        g = det_gyro(path(r))
        xc, _ = pe.make_test_signal(r["tremor_deg"], seed=pe.SEED0 + i, k=K)
        g = g.copy(); g[:, r["axis"]] += np.gradient(xc) * FS
        W[(r["id"], r["task"], r["wrist"])] = window_stats(g)
    key = lambda r: (r["id"], r["task"], r["wrist"])
    trem = [r for r in stats if pe.passes_rule(r)]
    calm = [r for r in stats if not pe.passes_rule(r)]
    healthy_calm = [r for r in calm if r["condition"] == "Healthy"]
    print(len(trem), "tremor,", len(calm), "no-tremor records,", len(healthy_calm), "healthy", file=sys.stderr)
    # 1) detector grid: share of time ON in tremor records vs in no-tremor records
    lines = ["| T_on dps | share_on | time ON, tremor records | time ON, no-tremor records | time ON, healthy |", "|---|---|---|---|---|"]
    grid = []
    for t_on, s_on in itertools.product((3, 5, 8, 10, 15, 20), (0.2, 0.3, 0.4, 0.5, 0.6)):
        def frac(recs):
            tot = on = 0
            for r in recs:
                n = len(r["tremor_deg"]); o, _ = schedule(W[key(r)], n, Detector(t_on, s_on))
                tot += n - WIN; on += o[WIN:].sum()
            return on / tot
        a, b, c = frac(trem), frac(calm), frac(healthy_calm)
        grid.append((t_on, s_on, a, b, c))
        lines.append(f"| {t_on} | {s_on} | {a:.0%} | {b:.0%} | {c:.0%} |")
    open(os.path.join(out, "detector_grid.md"), "w").write("\n".join(lines) + "\n"); print("\n".join(lines))

if __name__ == "__main__" and len(sys.argv) == 2:
    main()

def full_eval(out, t_on=8.0, s_on=0.3, n_ctrl=60):
    stats = pe.record_stats(); sel = pe.select_records(stats)
    path = lambda r: os.path.join(pe.TIMESERIES, f"{r['id']}_{r['task']}_{r['wrist']}.txt")
    rng = np.random.default_rng(0)
    healthy = [r for r in stats if r["condition"] == "Healthy" and not pe.passes_rule(r)]
    ctrl = [healthy[j] for j in sorted(rng.choice(len(healthy), n_ctrl, replace=False))]
    orig = tf.make
    cur = {}
    def make(m, **p):
        if m == "auto": return AutoNotchKF(*cur["sched"])
        if m == "auto_fixed": return AutoNotchKF(*cur["sched_fixed"])
        if m == "kf+notch": return wflc.Cascade(wflc.Notch(4.8, 1.0), tf.KalmanCV(q=tf.KF_Q))
        return orig(m, **p)
    tf.make = make
    methods = ("none", "kf", "kf+notch", "auto", "auto_fixed")
    rows = []
    for set_name, recs, seed0 in (("tremor", sel, pe.SEED0), ("control", ctrl, pe.SEED0 + 5000)):
        for i, r in enumerate(recs):
            for k in pe.SPEEDS:
                xc, _ = pe.make_test_signal(r["tremor_deg"], seed=seed0 + i, k=k)
                g = np.degrees(pe.load_record(path(r))[1]); g[:, r["axis"]] += np.gradient(xc) * FS
                ws = window_stats(g); n = len(xc)
                cur["sched"] = schedule(ws, n, Detector(t_on, s_on))
                cur["sched_fixed"] = schedule(ws, n, Detector(t_on, s_on, track=False))
                on_frac = cur["sched"][0][WIN:].mean()
                for m in methods:
                    row = dict(set=set_name, k=k, method=m, on=on_frac, **pe.evaluate(m, xc, r["tremor_deg"]))
                    rows.append(row)
    def med(set_name, m, k, f):
        v = [r[f] for r in rows if r["set"] == set_name and r["method"] == m and r["k"] == k and r[f] is not None]
        return float(np.median(v))
    L = [f"Detector: tremor-band gyro RMS >= {t_on} deg/s and share >= {s_on} (off below 60 % / share - 0.1 for 2 windows)", "",
         "| filter | tremor left (dB) | cursor err k=1/2/4 (deg) | worse than none (of 219, k=2) | healthy added err k=1/2 (deg) | notch on, tremor / healthy |",
         "|---|---|---|---|---|---|"]
    for m in methods:
        worse = sum(r["worse_than_none"] for r in rows if r["set"] == "tremor" and r["method"] == m and r["k"] == 2)
        L.append(f"| {m} | {med('tremor', m, 2, 'tremor_left_db'):.1f} | "
                 f"{med('tremor', m, 1, 'cursor_err_deg'):.2f} / {med('tremor', m, 2, 'cursor_err_deg'):.2f} / {med('tremor', m, 4, 'cursor_err_deg'):.2f} | "
                 f"{worse} | {med('control', m, 1, 'cursor_err_deg'):.2f} / {med('control', m, 2, 'cursor_err_deg'):.2f} | "
                 f"{(np.mean([r['on'] for r in rows if r['set']=='tremor' and r['method']==m and r['k']==2])):.0%} / "
                 f"{(np.mean([r['on'] for r in rows if r['set']=='control' and r['method']==m and r['k']==2])):.0%} |")
    t = "\n".join(L); open(os.path.join(out, "auto_eval.md"), "w").write(t + "\n"); print(t)

if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[2] == "full":
    full_eval(sys.argv[1])
