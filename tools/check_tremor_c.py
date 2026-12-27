#!/usr/bin/env python3
"""Dec 13: check that the C tremor filters (firmware/src/tremor_filter.c, what the board runs) give the same output as the
Python reference (tools/tremor_filters.py), on a PC. Needs a C compiler (cc / gcc / clang) on the PATH;
on Windows without one, use tools/check_tremor_board.py on the board's own output instead.

    python tools/check_tremor_c.py                 # data/dataset/**/*.csv + 6 Hz tremor + steps + WFLC drift/chirp
    python tools/check_tremor_c.py run.csv         # other pitch/roll CSVs

Runs the C unit tests first (tests/test_tremor_filter.c), then feeds the same pitch/roll through
"--filter <method>" and through Python. PASS = max difference < 0.001 deg (float32 vs float64).
"""

import csv
import glob
import math
import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tremor_filters as tf  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOL_DEG = 1e-3


def build():
    cc = next((c for c in ("cc", "gcc", "clang") if shutil.which(c)), None)
    if cc is None:
        sys.exit("No C compiler found (cc/gcc/clang). Use tools/check_tremor_board.py with the board instead.")
    exe = os.path.join(tempfile.gettempdir(), "tremor_c_test" + (".exe" if os.name == "nt" else ""))
    src = [os.path.join(REPO, "tests", "test_tremor_filter.c")] + \
          [os.path.join(REPO, "firmware", "src", f) for f in ("tremor_filter.c", "cursor_stub.c", "tf_packet.c")]
    cmd = [cc, "-O2", "-Wall", "-I", os.path.join(REPO, "firmware", "src"), *src, "-lm", "-o", exe]
    subprocess.run(cmd, check=True)
    return exe


def inputs(paths):
    pitch, roll = [], []
    for p in paths:
        with open(p, newline="") as f:
            for r in csv.DictReader(f):
                if "pitch_deg" in r:
                    pitch.append(float(r["pitch_deg"]))
                    roll.append(float(r["roll_deg"]))
    # synthetic part: steps, a 6 Hz tremor on a slow tilt, a ramp
    for i in range(3000):
        t = i / 100.0
        pitch.append((20.0 if (i // 150) % 2 else -10.0) + 2.0 * math.sin(2 * math.pi * 6 * t))
        roll.append(30.0 * math.sin(2 * math.pi * 0.3 * t) + 0.01 * i)
    # WFLC test (Dec 10): 60 s simulated tilts + drifting 6 +-1.5 Hz tremor on pitch, 3-12 Hz chirp on roll
    try:
        import tremor_eval as te
        import wflc_eval as we
        sim = te.synthetic_movement(60)
        n = len(sim["pitch"])
        pitch += [float(v) for v in sim["pitch"] + we.tremor_drift(n)[0]]
        roll += [float(v) for v in sim["roll"] + we.tremor_chirp(n)[0]]
    except ImportError as e:            # numpy missing: skip this part
        print(f"(skipping WFLC drift/chirp input: {e})")
    return pitch, roll


def main():
    paths = sys.argv[1:] or [p for p in glob.glob(os.path.join(REPO, "data", "dataset", "**", "*.csv"), recursive=True)
                             if os.path.basename(p) != "all_segments.csv"]
    exe = build()
    unit = subprocess.run([exe], capture_output=True, text=True)
    print(unit.stdout.strip())
    ok = unit.returncode == 0
    pitch, roll = inputs(paths)
    text = "".join(f"{p!r},{r!r}\n" for p, r in zip(pitch, roll))
    print(f"\nC vs Python on {len(pitch)} samples ({len(paths)} file(s) + synthetic steps/tremor/drift):")
    for m in tf.METHODS:
        res = subprocess.run([exe, "--filter", m], input=text, capture_output=True, text=True, check=True)
        c = [tuple(map(float, ln.split(","))) for ln in res.stdout.split()]
        # Python on the float32 value the C program actually read
        py_p = tf.run(m, [float(f"{v:.9g}") for v in pitch])
        py_r = tf.run(m, [float(f"{v:.9g}") for v in roll])
        dmax = max(max(abs(a[0] - b) for a, b in zip(c, py_p)), max(abs(a[1] - b) for a, b in zip(c, py_r)))
        good = len(c) == len(pitch) and dmax < TOL_DEG
        ok &= good
        print(f"  {m:4s} max |C - Python| = {dmax:.2e} deg  {'PASS' if good else 'FAIL'}")
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
