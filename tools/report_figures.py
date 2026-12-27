#!/usr/bin/env python3
"""Dec 16: the last report numbers and figures that no other tool makes.

    measure  results table: CPU load, RAM / flash from the .map, plus latency and attenuation if given
    latency  histogram of Bluetooth mouse latency (ble_control.py latency --csv)
    cursor   cursor path drawn from the board's mouse reports (imu_live.py --out-csv), one panel per file
    shake    real hand shake: raw vs filtered pitch/roll and their spectrum (imu_live.py --out-csv)
    pinch    pinch-key test: right / wrong / missed / false clicks from the '# PINCH' lines

Examples (Windows, from the repo folder):
    python tools\\report_figures.py measure --out-csv cpu_wflc.csv --text-log cpu_wflc.txt ^
        --map build\\Debug\\new.map --latency lat.csv --attenuation results\\attenuation\\attenuation.csv
    python tools\\report_figures.py latency lat.csv
    python tools\\report_figures.py cursor trace_none.csv trace_wflc.csv
    python tools\\report_figures.py shake shake_wflc.csv

Everything is written to results/report/ (change with --out). No board needed.
"""

import argparse
import csv
import glob
import math
import os
import re
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tfpacket as tp  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CPU_HZ = 200e6
PERIOD_S = 0.01
RAM_START, RAM_LEN = 0x20000000, 0xA000          # memory_regions.lld
FLASH_START, FLASH_LEN = 0x00000000, 0x40000
METHOD_LABEL = {"none": "No filter", "ma": "Moving average", "bw": "Butterworth 4 Hz", "kf": "Kalman",
                "wflc": "WFLC + Kalman 8 Hz"}


def plt_():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"figure.dpi": 150, "font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.alpha": 0.3})
    return plt


def method_name(m):
    try:
        return tp.METHOD_NAMES[int(m)]
    except (ValueError, IndexError):
        return str(m)


def load_out(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) if v not in ("", None) else 0.0 for k, v in r.items()})
    if not rows or "dx" not in rows[0]:
        sys.exit(f"{path}: not an imu_live.py --out-csv file (needs columns {tp.OUT_CSV_HEADER})")
    return rows


def pct(xs, q):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(q * (len(xs) - 1))))]


def save(fig, out, name):
    os.makedirs(out, exist_ok=True)
    p = os.path.join(out, name)
    fig.savefig(p, bbox_inches="tight")
    print(f"Saved {p}")
    return p


# ---------------------------------------------------------------- measure

def parse_map(path):
    """Output sections of an LLVM lld map: sum RAM (VMA in RAM) and flash (LMA in code flash)."""
    pat = re.compile(r"^\s*([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+(\d+) (\S+)\s*$")
    ram = flash = 0
    parts = {}
    with open(path, errors="replace") as f:
        for line in f:
            m = pat.match(line)
            if not m:
                continue
            vma, lma, size = (int(m.group(i), 16) for i in (1, 2, 3))
            name = m.group(5)
            if size == 0 or "=" in line or name.startswith("."):
                continue                       # skip markers and .debug_* / .ARM.* (not on the chip)
            if RAM_START <= vma < RAM_START + RAM_LEN:
                ram += size
                parts[name] = size
            if FLASH_START <= lma < FLASH_START + FLASH_LEN:
                flash += size
    return ram, flash, parts


def map_symbols(path, names):
    """Sizes of a few big RAM users (heap, stack, RTT buffers) for the table's note."""
    out = {}
    lines = open(path, errors="replace").read().splitlines()
    for i, line in enumerate(lines):
        s = line.strip().split()
        if len(s) == 5 and s[4] in names:
            try:
                out[s[4]] = int(s[2], 16)
            except ValueError:
                pass
    return out


def loop_times(text_log):
    now, mx = [], 0
    pat = re.compile(r"loop now=(\d+) max=(\d+) us \| i2c now=(\d+)")
    i2c = []
    with open(text_log, errors="replace") as f:
        for line in f:
            m = pat.search(line)
            if m:
                now.append(int(m.group(1)))
                mx = max(mx, int(m.group(2)))
                i2c.append(int(m.group(3)))
    return now, mx, i2c


ML_RE = re.compile(r"# ml p=\S+ idx=\d+ n=\d+ step_max=(\d+) us trem=([\d.]+) dps ([\d.]+) Hz notch=(\S+) (ON|off) ([\d.]+) Hz")
MEM_RE = re.compile(r"# MEM peak use: stack (\d+) of (\d+) B \| heap (\d+) of (\d+) B \| Bluetooth message pool (\d+) of 4")
PINCH_RE = re.compile(r"# PINCH \d+: thumb \+ (index|middle|ring|little|no finger bent) \(.*?\) -> (.+?)\s*$")


def text_lines(path):
    with open(path, errors="replace") as f:
        for line in f:
            yield line.rstrip()


def notch_summary(text_log):
    """Share of '# ml' seconds with the notch ON, its centre, the tremor RMS/frequency, ML step time."""
    ml = [m for m in (ML_RE.search(x) for x in text_lines(text_log)) if m]
    if not ml:
        return None
    on = [m for m in ml if m.group(5) == "ON"]
    return {"n": len(ml), "on": len(on), "mode": ml[-1].group(4),
            "centre": statistics.median(float(m.group(6)) for m in on) if on else None,
            "trem_dps": max(float(m.group(2)) for m in ml),
            "freq": statistics.median(float(m.group(3)) for m in on) if on else None,
            "step_max": max(int(m.group(1)) for m in ml)}


def cmd_measure(a):
    rows = [("Item", "Value", "How it was measured")]
    if a.out_csv:
        d = load_out(a.out_csv)
        groups = [("filt_cyc", f"Tremor filter {METHOD_LABEL.get(m, m)} (pitch + roll)", m)
                  for m in tp.METHOD_NAMES if m != "none"] + [("cursor_cyc", "Cursor mapping", None)]
        for col, what, m in groups:
            c = [r[col] for r in d if r[col] > 0 and (m is None or method_name(r["method"]) == m)]
            if not c:
                continue
            mean, mx = statistics.mean(c), max(c)
            rows.append((f"CPU: {what}",
                         f"mean {mean / CPU_HZ * 1e6:.1f} us = {mean / CPU_HZ / PERIOD_S * 100:.2f} % "
                         f"(max {mx / CPU_HZ * 1e6:.1f} us = {mx / CPU_HZ / PERIOD_S * 100:.2f} %)",
                         f"DWT cycle counter on the board, {len(c)} samples, 200 MHz, 10 ms period"))
    if a.text_log:
        now, mx, i2c = loop_times(a.text_log)
        if now:
            rows.append(("CPU: whole 100 Hz pass (worst of each 0.25 s)",
                         f"median {statistics.median(now):.0f} us = {statistics.median(now) / 100:.1f} %, "
                         f"max {mx} us = {mx / 100:.1f} %",
                         f"'# live' loop now/max, {len(now)} lines; includes I2C read "
                         f"(median {statistics.median(i2c):.0f} us) and RTT printing"))
    logs = [x for x in [a.text_log] + (a.text_log_extra or []) if x]
    mem = None
    ml_step = 0
    for tl in logs:
        for line in text_lines(tl):
            m = MEM_RE.search(line)
            if m:
                mem = m
        ns = notch_summary(tl)
        if ns:
            ml_step = max(ml_step, ns["step_max"])
    if mem:
        rows.append(("RAM actually used at peak (key x)",
                     f"stack {mem.group(1)} of {mem.group(2)} B, heap {mem.group(3)} of {mem.group(4)} B, "
                     f"Bluetooth message pool {mem.group(5)} of 4 buffers",
                     "board '# MEM' line (stack fill pattern, sbrk, GTL pool counter), last one in the text logs"))
    if ml_step:
        rows.append(("CPU: rehab score / tremor detector (once a second)",
                     f"max {ml_step} us per step", "board '# ml ... step_max' line"))
    if a.rest_out:
        d = load_out(a.rest_out)
        x = y = 0.0
        xs, ys = [], []
        for r in d:
            x += r["dx"]
            y += r["dy"]
            xs.append(x)
            ys.append(y)
        win = 1000
        rms = []
        for i in range(0, max(1, len(xs) - win + 1), win):
            wx, wy = xs[i:i + win], ys[i:i + win]
            mx, my = statistics.fmean(wx), statistics.fmean(wy)
            rms.append(math.sqrt(statistics.fmean([(u - mx) ** 2 + (v - my) ** 2 for u, v in zip(wx, wy)])))
        moved = sum(abs(r["dx"]) + abs(r["dy"]) for r in d)
        mins = len(d) / 6000
        rows.append(("Cursor jitter at rest", f"{statistics.median(rms):.2f} px rms (median of 10 s windows); "
                     f"{moved:.0f} counts moved in {mins:.1f} min",
                     f"{os.path.basename(a.rest_out)}: board mouse reports, hand held still; target < 3 px rms"))
    if a.packets:
        pk = list(csv.DictReader(open(a.packets, newline="")))
        seq = [int(r["seq"]) for r in pk]
        lost = restarts = 0
        for a_, b in zip(seq, seq[1:]):                 # seq is u16: wraps; a big jump = board restart
            d = (b - a_) % 65536
            if 0 < d < 32768:
                lost += d - 1                            # includes long gaps (PC stopped reading)
            else:
                restarts += 1                            # seq went back: board restarted
        pit = [int(r["pitch_cdeg"]) / 100 for r in pk]
        rol = [int(r["roll_cdeg"]) / 100 for r in pk]
        win = 1000                                       # 10 s windows: noise = std inside each, median over windows
        def noise(v):
            sd = [statistics.pstdev(v[i:i + win]) for i in range(0, len(v) - win + 1, win)]
            return statistics.median(sd) if sd else statistics.pstdev(v)
        def spread(v):                                   # range of the 10 s means = slow drift over the run
            mu = [statistics.fmean(v[i:i + win]) for i in range(0, len(v) - win + 1, win)] or [v[0]]
            return max(mu) - min(mu)
        rows.append(("Angle jitter at rest (pitch / roll)",
                     f"{noise(pit) * 1000:.0f} / {noise(rol) * 1000:.0f} mdeg rms; slow drift (range of 10 s means) "
                     f"{spread(pit):.2f} / {spread(rol):.2f} deg over {len(pk) / 6000:.1f} min",
                     f"{os.path.basename(a.packets)}: median of 10 s windows, glove still"))
        rows.append(("Samples lost on the RTT stream", f"{lost} of {len(pk) + lost} ({lost / (len(pk) + lost) * 100:.2f} %)"
                     + (f"; board restarted {restarts} time(s)" if restarts else ""),
                     f"{os.path.basename(a.packets)} sequence numbers"))
    if a.map:
        ram, flash, parts = parse_map(a.map)
        big = map_symbols(a.map, {"g_heap", "g_main_stack", "_acUpBuffer", "g_rtt_pkt_buf", "g_gtl_msg_buf_pool"})
        note = ", ".join(f"{k} {v / 1024:.1f} KB" for k, v in sorted(big.items(), key=lambda kv: -kv[1]))
        rows.append(("RAM (SRAM)", f"{ram:,} B of {RAM_LEN:,} B ({ram / RAM_LEN * 100:.1f} %)",
                     f"{os.path.basename(a.map)}; biggest: {note}"))
        rows.append(("Flash (code + constants)", f"{flash:,} B of {FLASH_LEN:,} B ({flash / FLASH_LEN * 100:.1f} %)",
                     os.path.basename(a.map)))
    if a.latency:
        lat = [float(r["latency_ms"]) for r in csv.DictReader(open(a.latency, newline="")) if r.get("latency_ms")]
        if lat:
            rows.append(("Bluetooth: board sample -> PC",
                         f"median {statistics.median(lat):.1f} ms, p95 {pct(lat, 0.95):.1f}, p99 {pct(lat, 0.99):.1f}, "
                         f"max {max(lat):.1f}", f"ble_control.py latency, {len(lat)} mouse reports"))
            rows.append(("End to end (filter + Bluetooth)",
                         f"about {a.filter_delay + statistics.median(lat):.0f} ms median "
                         f"({a.filter_delay:g} ms filter + {statistics.median(lat):.1f} ms link)",
                         "target from proposal Table 1: <= 30 ms; PC display/OS adds a frame on top"))
    if a.attenuation:
        seen = set()
        for r in csv.DictReader(open(a.attenuation, newline="")):
            name = r.get("filter") or r.get("method") or "?"
            db = r.get("board_db") or ""
            hz = r.get("f_hz") or ""
            kind = r.get("kind") or ""
            if db and (kind != "test sine" or abs(float(hz or 0) - 6.0) < 0.05):   # 6 Hz rows + hand shakes
                if (name, kind) in seen:      # 6 Hz from both the 6 Hz test and the sweep: keep the first
                    continue
                seen.add((name, kind))
                rows.append((f"Attenuation: {METHOD_LABEL.get(name, name)}", f"{float(db):.1f} dB at {float(hz or 0):g} Hz",
                             f"tremor_attenuation.py ({kind})"))
    for item in a.add or []:
        k, _, v = item.partition("=")
        rows.append((k.strip(), v.strip(), "entered by hand"))
    if len(rows) == 1:
        sys.exit("nothing to measure: give --out-csv, --text-log, --map, --latency or --attenuation")
    md = ["# TremorFree measurements", "", "| " + " | ".join(rows[0]) + " |", "|---|---|---|"]
    md += ["| " + " | ".join(r) + " |" for r in rows[1:]]
    os.makedirs(a.out, exist_ok=True)
    p = os.path.join(a.out, "measurements.md")
    open(p, "w", encoding="utf-8").write("\n".join(md) + "\n")
    with open(os.path.join(a.out, "measurements.csv"), "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows(rows)
    print("\n".join(md))
    print(f"\nSaved {p} and measurements.csv")


# ---------------------------------------------------------------- latency

def cmd_latency(a):
    plt = plt_()
    lat = [float(r["latency_ms"]) for r in csv.DictReader(open(a.csv, newline="")) if r.get("latency_ms")]
    if not lat:
        sys.exit(f"{a.csv}: no latency_ms values (was the clock offset found? run ble_control.py latency longer)")
    med, p95 = statistics.median(lat), pct(lat, 0.95)
    fig, ax = plt.subplots(figsize=(6, 3.2))
    ax.hist(lat, bins=40, color="#3b6ea5")
    for v, lab, ls in ((med, f"median {med:.1f} ms", "-"), (p95, f"p95 {p95:.1f} ms", "--")):
        ax.axvline(v, color="k", ls=ls, lw=1)
        ax.text(v, ax.get_ylim()[1] * 0.95, " " + lab, va="top", fontsize=8)
    ax.axvline(30, color="#b03a2e", lw=1, ls=":")
    ax.text(30, ax.get_ylim()[1] * 0.75, " 30 ms target", color="#b03a2e", va="top", fontsize=8)
    ax.set_xlabel("board sample -> PC, ms")
    ax.set_ylabel("mouse reports")
    ax.set_title(f"Bluetooth mouse latency ({len(lat)} reports)")
    save(fig, a.out, a.name or "latency_hist.png")


# ---------------------------------------------------------------- cursor trace

def cmd_cursor(a):
    plt = plt_()
    n = len(a.csv)
    fig, axes = plt.subplots(1, n, figsize=(4.2 * n, 4), squeeze=False)
    for ax, path in zip(axes[0], a.csv):
        d = load_out(path)
        t0 = d[0]["t_ms"]
        x = y = 0.0
        xs, ys, ts, clicks = [0.0], [0.0], [0.0], []
        prev_b = 0
        for r in d:
            x += r["dx"]
            y += r["dy"]
            xs.append(x)
            ys.append(y)
            ts.append((r["t_ms"] - t0) / 1000)
            b = int(r["buttons"])
            if b & ~prev_b & 3:
                clicks.append((x, y))
            prev_b = b
        sc = ax.scatter(xs, ys, c=ts, s=2, cmap="viridis")
        ax.plot(xs, ys, lw=0.4, color="0.6", zorder=0)
        if clicks:
            ax.scatter(*zip(*clicks), marker="x", color="#b03a2e", s=30, label="click")
            ax.legend(loc="best", fontsize=8)
        ax.invert_yaxis()          # screen coordinates: +dy is down
        ax.set_aspect("equal", "datalim")
        meth = sorted({method_name(r["method"]) for r in d})
        ax.set_title(f"{os.path.basename(path)}\nfilter: {', '.join(METHOD_LABEL.get(m, m) for m in meth)}", fontsize=9)
        ax.set_xlabel("x, mouse counts")
        ax.set_ylabel("y, mouse counts (down)")
        fig.colorbar(sc, ax=ax, label="time, s", shrink=0.8)
    fig.suptitle("Cursor path from the board's mouse reports")
    fig.tight_layout()
    save(fig, a.out, a.name or "cursor_trace.png")


# ---------------------------------------------------------------- hand shake

def cmd_shake(a):
    plt = plt_()
    import numpy as np
    d = load_out(a.csv)
    d = [r for r in d if int(r["inject"]) == 0] or d
    t = np.array([(r["t_ms"] - d[0]["t_ms"]) / 1000 for r in d])
    fig, axes = plt.subplots(2, 2, figsize=(9, 5))
    meth = METHOD_LABEL.get(method_name(d[len(d) // 2]["method"]), "?")
    for col, axis in enumerate(("pitch", "roll")):
        x = np.array([r[f"{axis}_in"] for r in d])
        y = np.array([r[f"{axis}_out"] for r in d])
        ax = axes[0][col]
        k = np.ones(len(t), bool)
        if a.seconds:
            mid = t[-1] / 2
            k = (t >= mid - a.seconds / 2) & (t <= mid + a.seconds / 2)
        ax.plot(t[k], x[k], lw=0.7, color="0.55", label="raw (sensor angle)")
        ax.plot(t[k], y[k], lw=1.1, color="#3b6ea5", label=f"filtered ({meth})")
        ax.set_title(f"{axis}")
        ax.set_xlabel("time, s")
        ax.set_ylabel("deg")
        ax.legend(fontsize=7, loc="upper right")
        ax = axes[1][col]
        n = len(x)
        w = np.hanning(n)
        f = np.fft.rfftfreq(n, PERIOD_S)
        X = np.abs(np.fft.rfft((x - x.mean()) * w)) * 2 / w.sum()
        Y = np.abs(np.fft.rfft((y - y.mean()) * w)) * 2 / w.sum()
        band = (f >= 3) & (f <= 12)
        fx = f[band][np.argmax(X[band])]
        db = 20 * math.log10(max(Y[band][np.argmax(X[band])], 1e-9) / X[band].max())
        ax.semilogy(f, X, lw=0.8, color="0.55", label="raw")
        ax.semilogy(f, Y, lw=1.0, color="#3b6ea5", label="filtered")
        ax.axvspan(3, 12, color="#f5cba7", alpha=0.3, lw=0)
        ax.set_xlim(0, 20)
        ax.set_title(f"{axis} spectrum: peak {fx:.1f} Hz, {db:.1f} dB", fontsize=9)
        ax.set_xlabel("frequency, Hz")
        ax.set_ylabel("amplitude, deg")
        ax.legend(fontsize=7)
    title = f"Real hand shake, {os.path.basename(a.csv)} (shaded: 3-12 Hz tremor band)"
    if a.text_log:
        ns = notch_summary(a.text_log)
        if ns:
            title += (f"\nnotch {ns['mode']}: ON {ns['on']} of {ns['n']} s"
                      + (f", centre {ns['centre']:.1f} Hz" if ns["centre"] else "")
                      + f", tremor up to {ns['trem_dps']:.0f} deg/s")
    fig.suptitle(title)
    fig.tight_layout()
    save(fig, a.out, a.name or f"shake_{os.path.splitext(os.path.basename(a.csv))[0]}.png")


# ---------------------------------------------------------------- pinch keys

def cmd_pinch(a):
    """Pinch test: one text log per target finger (FILE=finger, finger = index/middle/ring/little/thumb/none)."""
    names = {"thumb": "no finger bent", "none": None}
    rows = [("Target", "Pinches done", "Right key", "Wrong key", "Missed", "Extra / false")]
    tot = [0, 0, 0, 0, 0]
    for spec in a.logs:
        path, _, target = spec.partition("=")
        target = target or "none"
        want = names.get(target, target)
        got = [m.group(1) for m in (PINCH_RE.search(x) for x in text_lines(path)) if m]
        done = 0 if want is None else a.expected
        right = sum(1 for g in got if g == want)
        wrong = 0 if want is None else len(got) - right
        right = min(right, done)
        extra = len(got) if want is None else max(0, len(got) - done)
        wrong = min(wrong, done - right)
        missed = max(0, done - right - wrong)
        rows.append((target, str(done), str(right), str(wrong), str(missed), str(extra)))
        for i, v in enumerate((done, right, wrong, missed, extra)):
            tot[i] += v
    rows.append(("total", *map(str, tot)))
    md = ["# Pinch key test", "", "| " + " | ".join(rows[0]) + " |", "|---|---|---|---|---|---|"]
    md += ["| " + " | ".join(r) + " |" for r in rows[1:]]
    if tot[0]:
        md += ["", f"Correct {tot[1]} of {tot[0]} ({tot[1] / tot[0] * 100:.0f} %), wrong key {tot[2]}, "
                   f"missed {tot[3]}, extra/false {tot[4]}."]
    md += ["", "Missed = pinches done without any '# PINCH' line; 'none' rows are normal cursor use with no pinch,"
               " so every line there is a false click."]
    os.makedirs(a.out, exist_ok=True)
    p = os.path.join(a.out, "pinch_test.md")
    open(p, "w", encoding="utf-8").write("\n".join(md) + "\n")
    print("\n".join(md))
    print(f"\nSaved {p}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(REPO, "results", "report"), help="output folder")
    ap.add_argument("--name", help="output file name (figures)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("measure")
    p.add_argument("--out-csv", help="imu_live.py --out-csv file (CPU cycles)")
    p.add_argument("--text-log", help="imu_live.py --text-log file (whole-pass time from '# live')")
    p.add_argument("--map", help="linker map, e.g. build\\Debug\\new.map (default: newest build/**/*.map)",
                   nargs="?", const="auto")
    p.add_argument("--latency", help="ble_control.py latency --csv file")
    p.add_argument("--filter-delay", type=float, default=6.0,
                   help="filter movement delay in ms to add for end-to-end (WFLC + Kalman 8 Hz: ~4-6)")
    p.add_argument("--attenuation", help="results/attenuation/attenuation.csv")
    p.add_argument("--text-log-extra", action="append", metavar="TXT",
                   help="more text logs to search for the '# MEM' and '# ml' lines (repeatable)")
    p.add_argument("--rest-out", help="imu_live.py --out-csv of the hand held still with the glove on (cursor jitter)")
    p.add_argument("--packets", help="imu_live.py --csv file of a still run (angle jitter, lost samples)")
    p.add_argument("--add", action="append", metavar="ITEM=VALUE", help="extra row typed by hand (repeatable)")
    p = sub.add_parser("latency")
    p.add_argument("csv")
    p = sub.add_parser("cursor")
    p.add_argument("csv", nargs="+")
    p = sub.add_parser("shake")
    p.add_argument("csv")
    p.add_argument("--text-log", help="imu_live.py --text-log of the same run: notch ON share and centre in the title")
    p.add_argument("--seconds", type=float, default=4.0, help="length of the time window shown (0 = all)")
    p = sub.add_parser("pinch", help="count '# PINCH' lines: right / wrong / missed / false clicks")
    p.add_argument("logs", nargs="+", metavar="TXT=FINGER",
                   help="text log per target: index, middle, ring, little, thumb (no finger bent) or none (no pinching)")
    p.add_argument("--expected", type=int, default=10, help="pinches done per target file (default 10)")
    a = ap.parse_args()
    if a.cmd == "measure" and a.map == "auto":
        maps = sorted(glob.glob(os.path.join(REPO, "firmware", "build", "**", "*.map"), recursive=True), key=os.path.getmtime)
        a.map = maps[-1] if maps else sys.exit("no build/**/*.map found: give --map PATH")
    {"measure": cmd_measure, "latency": cmd_latency, "cursor": cmd_cursor, "shake": cmd_shake, "pinch": cmd_pinch}[a.cmd](a)


if __name__ == "__main__":
    main()
