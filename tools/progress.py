#!/usr/bin/env python3
"""Rehab progress from the glove's session history (firmware/src/session_log.h): table, trend, CSV and an HTML page.

The proposal's trend: each person's recent rounds are compared with their first three rounds, and the result is
rising / flat / falling per measure. Only rounds of the same game level are compared, so a harder level doesn't
look like getting worse.

    python tools/ble_control.py history --csv h.csv --html progress.html   read the glove, then this
    python tools/progress.py h.csv --html progress.html                    the same from a saved CSV
    python tools/progress.py --demo --html demo.html                       made-up rounds, to see the page
    python tools/progress.py --selftest
"""
import argparse
import csv
import datetime as dt
import html
import random
import sys

FIELDS = ("round patient unix_s board_ms duration_s level game_round popped missed reaction_ms jitter_px rehab_index "
          "rehab_windows pitch_range_deg roll_range_deg tremor_dps tremor_hz ang_acc_dps2 gyro_dps game_s complete "
          "has_ml has_clock piano manual").split()

# (field, label, unit, better: +1 higher is better / -1 lower is better, band for "flat")
MEASURES = [
    ("rehab_index", "Rehab index", "0-100", +1, 3.0),
    ("hit_rate", "Balloons popped", "%", +1, 5.0),
    ("reaction_ms", "Reaction time", "ms", -1, 40.0),
    ("tremor_dps", "Tremor (3.5-7.5 Hz)", "deg/s", -1, 0.3),
    ("jitter_px", "Hold-still jitter", "px", -1, 0.3),
    ("tilt_range_deg", "Tilt range", "deg", +1, 3.0),
]


def to_rows(records):
    """HistoryRecord namedtuples (tfpacket) or CSV dicts -> list of dicts with numbers / None."""
    rows = []
    for r in records:
        d = r._asdict() if hasattr(r, "_asdict") else dict(r)
        out = {}
        for k in FIELDS:
            v = d.get(k)
            if isinstance(v, str):
                v = v.strip()
                v = None if v in ("", "None") else (v == "True" if v in ("True", "False") else float(v))
            out[k] = v
        rows.append(out)
    for r in rows:
        p, m = r["popped"] or 0, r["missed"] or 0
        r["hit_rate"] = 100.0 * p / (p + m) if (p + m) else None
        pr, rr = r["pitch_range_deg"], r["roll_range_deg"]
        r["tilt_range_deg"] = max(pr, rr) if pr is not None and rr is not None and (pr or rr) else None
    rows.sort(key=lambda r: r["round"])
    return rows


def write_csv(path, records):
    rows = to_rows(records)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({k: ("" if r[k] is None else (int(r[k]) if isinstance(r[k], float) and r[k].is_integer() and
                                                     k not in ("tremor_dps", "tremor_hz", "jitter_px") else r[k]))
                        for k in FIELDS})


def read_csv(path):
    with open(path, newline="") as f:
        return to_rows(list(csv.DictReader(f)))


def mean(v):
    v = [x for x in v if x is not None]
    return sum(v) / len(v) if v else None


def trend(values, better, band):
    """values in round order -> (first3 mean, last3 mean, change, 'rising'/'flat'/'falling'/'too few', improving?).
    'rising' / 'falling' is the measure's own direction; improving says whether that's good."""
    v = [x for x in values if x is not None]
    if len(v) < 4:
        return None, None, None, "too few rounds", None
    first, last = mean(v[:3]), mean(v[-3:])
    ch = last - first
    if abs(ch) <= band:
        return first, last, ch, "flat", None
    return first, last, ch, "rising" if ch > 0 else "falling", (ch > 0) == (better > 0)


def groups(rows):
    """(patient, level) -> rows, only complete game rounds."""
    g = {}
    for r in rows:
        if r["complete"] is False:
            continue
        g.setdefault((int(r["patient"] or 0), int(r["level"] or 0)), []).append(r)
    return g


def report(rows):
    lines = []
    if not rows:
        return "No rounds stored on the glove yet."
    lines.append(f"{len(rows)} rounds stored (round {int(rows[0]['round'])} .. {int(rows[-1]['round'])}).")
    lines.append("")
    lines.append(" round patient level  popped missed  react ms  rehab  tremor dps @ Hz   tilt deg  jitter px  date")
    for r in rows:
        when = dt.datetime.fromtimestamp(r["unix_s"]).strftime("%d %b %H:%M") if r["unix_s"] else "-"
        f = (lambda v, fmt: "-" if v is None else format(v, fmt))
        lines.append(f"{int(r['round']):6d} {int(r['patient'] or 0):7d} {int(r['level'] or 0):5d}  {int(r['popped'] or 0):6d} "
                     f"{int(r['missed'] or 0):6d}  {f(r['reaction_ms'], '8.0f')}  {f(r['rehab_index'], '5.0f')}  "
                     f"{f(r['tremor_dps'], '6.2f')} @ {f(r['tremor_hz'], '4.1f')}   {f(r['tilt_range_deg'], '8.1f')}  "
                     f"{f(r['jitter_px'], '9.2f')}  {when}{'' if r['complete'] is not False else '  (cut short)'}")
    lines.append("")
    for (pat, lvl), rs in sorted(groups(rows).items()):
        lines.append(f"Trend, patient {pat}, level {lvl} ({len(rs)} rounds): last 3 vs first 3")
        for key, label, unit, better, band in MEASURES:
            a, b, ch, word, good = trend([r[key] for r in rs], better, band)
            if a is None:
                lines.append(f"  {label:22s} {word}")
            else:
                tag = "" if good is None else ("  (better)" if good else "  (worse)")
                lines.append(f"  {label:22s} {a:8.2f} -> {b:8.2f} {unit:6s} {word}{tag}")
    lines.append("")
    lines.append("Indicative only: healthy-volunteer testing; the rehab index is trained on PADS (Parkinson's, wrist).")
    return "\n".join(lines)


def _svg(xs, ys, w=420, h=150, color="#2563eb"):
    pts = [(x, y) for x, y in zip(xs, ys) if y is not None]
    if not pts:
        return '<svg width="%d" height="%d"><text x="10" y="20" fill="#888">no data</text></svg>' % (w, h)
    x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
    y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
    if x1 == x0:
        x1 = x0 + 1
    if y1 == y0:
        y0, y1 = y0 - 1, y1 + 1
    pad = 28
    sx = lambda x: pad + (x - x0) / (x1 - x0) * (w - 2 * pad)
    sy = lambda y: h - pad + (y0 - y) / (y1 - y0) * (h - 2 * pad)
    path = " ".join(f"{'M' if i == 0 else 'L'}{sx(x):.1f},{sy(y):.1f}" for i, (x, y) in enumerate(pts))
    dots = "".join(f'<circle cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="3" fill="{color}"><title>round {int(x)}: {y:.2f}</title></circle>'
                   for x, y in pts)
    base = ""
    if len(pts) >= 4:
        b = mean([p[1] for p in pts[:3]])
        base = (f'<line x1="{pad}" x2="{w - pad}" y1="{sy(b):.1f}" y2="{sy(b):.1f}" stroke="#999" stroke-dasharray="4 3"/>'
                f'<text x="{w - pad}" y="{sy(b) - 4:.1f}" font-size="10" fill="#777" text-anchor="end">first 3 rounds</text>')
    axis = (f'<text x="{pad}" y="{h - 8}" font-size="10" fill="#777">round {int(x0)}</text>'
            f'<text x="{w - pad}" y="{h - 8}" font-size="10" fill="#777" text-anchor="end">round {int(x1)}</text>'
            f'<text x="4" y="{sy(y1) + 4:.1f}" font-size="10" fill="#777">{y1:.4g}</text>'
            f'<text x="4" y="{sy(y0) + 4:.1f}" font-size="10" fill="#777">{y0:.4g}</text>')
    return (f'<svg width="{w}" height="{h}" role="img">{base}<path d="{path}" fill="none" stroke="{color}" '
            f'stroke-width="2"/>{dots}{axis}</svg>')


def write_html(path, rows):
    parts = ["<!DOCTYPE html><html><head><meta charset='utf-8'><title>TremorFree progress</title><style>"
             "body{font-family:system-ui,sans-serif;margin:24px;color:#222;max-width:1000px}"
             "h2{margin-top:28px}.grid{display:flex;flex-wrap:wrap;gap:16px}.card{border:1px solid #ddd;"
             "border-radius:8px;padding:10px}.good{color:#15803d}.bad{color:#b91c1c}.flat{color:#666}"
             "table{border-collapse:collapse;font-size:13px}td,th{border-bottom:1px solid #eee;padding:3px 8px;"
             "text-align:right}pre{background:#f6f6f6;padding:10px}</style></head><body>",
             "<h1>TremorFree: rehab progress</h1>",
             "<p>From the session history saved on the glove (one record per Balloon Reach round). Each measure is "
             "compared with the person's first three rounds at the same level. Indicative only.</p>"]
    for (pat, lvl), rs in sorted(groups(rows).items()):
        parts.append(f"<h2>Patient {pat}, level {lvl} &middot; {len(rs)} rounds</h2><div class='grid'>")
        for key, label, unit, better, band in MEASURES:
            a, b, ch, word, good = trend([r[key] for r in rs], better, band)
            cls = "flat" if good is None else ("good" if good else "bad")
            verdict = word if a is None else f"{a:.2f} &rarr; {b:.2f} {unit}: {word}"
            parts.append(f"<div class='card'><b>{html.escape(label)}</b> <span class='{cls}'>{verdict}</span><br>"
                         f"{_svg([r['round'] for r in rs], [r[key] for r in rs])}</div>")
        parts.append("</div>")
    parts.append("<h2>All rounds</h2><pre>" + html.escape(report(rows)) + "</pre></body></html>")
    with open(path, "w", encoding="utf-8") as f:
        f.write("".join(parts))


def demo_rows(n=12, seed=1):
    rnd = random.Random(seed)
    rows = []
    t0 = 1797000000
    for i in range(n):
        k = i / (n - 1)
        rows.append(dict(round=i, patient=1, unix_s=t0 + i * 86400, board_ms=0, duration_s=60, level=2, game_round=1,
                         popped=int(10 + 6 * k + rnd.randint(-1, 1)), missed=int(6 - 4 * k + rnd.randint(0, 1)),
                         reaction_ms=900 - 250 * k + rnd.uniform(-40, 40), jitter_px=3.0 - 1.2 * k + rnd.uniform(-.2, .2),
                         rehab_index=48 + 15 * k + rnd.uniform(-3, 3), rehab_windows=58, pitch_range_deg=25 + 8 * k,
                         roll_range_deg=20 + 6 * k, tremor_dps=4.0 - 2.0 * k + rnd.uniform(-.3, .3),
                         tremor_hz=5.2 + rnd.uniform(-.3, .3), ang_acc_dps2=400 - 80 * k, gyro_dps=30.0, game_s=60,
                         complete=True, has_ml=True, has_clock=True, piano=False, manual=False))
    return to_rows(rows)


def selftest():
    a, b, ch, word, good = trend([50, 52, 51, 60, 62, 61], +1, 3.0)
    assert word == "rising" and good is True and abs(ch - 10) < 1e-9
    assert trend([900, 880, 910, 700, 690, 650], -1, 40.0)[3:] == ("falling", True)
    assert trend([1, 2, 3], +1, 1.0)[3] == "too few rounds"
    assert trend([50, 51, 50, 51, 52], +1, 3.0)[3:] == ("flat", None)
    rows = demo_rows()
    g = groups(rows)
    assert list(g) == [(1, 2)] and len(g[(1, 2)]) == 12
    import os
    import tempfile
    d = tempfile.mkdtemp()
    write_csv(os.path.join(d, "h.csv"), rows)
    back = read_csv(os.path.join(d, "h.csv"))
    assert [r["round"] for r in back] == [r["round"] for r in rows]
    assert abs(back[5]["tremor_dps"] - rows[5]["tremor_dps"]) < 1e-6 and back[0]["complete"] is True
    write_html(os.path.join(d, "p.html"), back)
    assert "Patient 1, level 2" in open(os.path.join(d, "p.html"), encoding="utf-8").read()
    assert "better" in report(back)
    print("progress selftest OK")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", help="history CSV from 'ble_control.py history --csv'")
    ap.add_argument("--html", help="write the progress page here")
    ap.add_argument("--demo", action="store_true", help="made-up rounds instead of a CSV")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.csv and not a.demo:
        ap.error("give a CSV or --demo")
    rows = demo_rows() if a.demo else read_csv(a.csv)
    print(report(rows))
    if a.html:
        write_html(a.html, rows)
        print(f"\nSaved {a.html}")


if __name__ == "__main__":
    sys.exit(main() or 0)
