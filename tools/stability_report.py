#!/usr/bin/env python3
"""Dec 12 check 2: 10-minute stability run report.

Record 10 minutes (600 s), ideally RTT and Bluetooth at the same time (two terminals), so one run gives
both the board's own counters (RTT text) and the Bluetooth loss:
    terminal 1:  python tools/imu_live.py --no-plot -d 600 --csv stab_rtt.csv --text-log stab_text.txt
    terminal 2:  python tools/ble_receiver.py --seconds 600 --csv stab_ble.csv
Glove: first ~1 min lying still on the table, then worn and used normally, last ~1 min still again
(the still parts give the drift numbers). Then:
    python tools/stability_report.py stab_rtt.csv --text-log stab_text.txt --plot stab_rtt.png
    python tools/stability_report.py stab_ble.csv --plot stab_ble.png

Checks (PASS / WARN / FAIL):
  lost packets (seq gaps)    RTT: 0 expected.  Bluetooth: < 1 % PASS (Fri Dec 11 target), < 5 % WARN
  board resets               0 (board time went backwards = watchdog / crash / power)
  sensor dropouts            packets flagged "no IMU" after the sensor had started (I2C failures)
  board timing               t_ms must advance 10 ms per seq step (else ticks were merged/missed)
  drift at rest              change of pitch/roll between the still start and the still end (< 1 deg)
                             and gyro bias change (deg/s) - informative
  board counters (text log)  overruns, RTT drops, I2C errors / retries / held samples / sensor restarts,
                             BLE sent / dropped / errors / stuck / slow, from the last "# live"/"# proc" line
"""

import argparse
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import packet_csv as pc  # noqa: E402

GYRO_LSB_PER_DPS = 65.5
STILL_S = 30.0


def mean(v):
    return sum(v) / len(v) if v else float("nan")


def parse_text_log(path):
    """Last value of every key=value counter in '# live' and '# proc' lines, plus counts of notable lines."""
    last = {}
    counts = {"error_lines": 0, "sensor_restarted": 0, "cal_lines": 0, "hello": 0, "filter_changes": 0}
    examples = []
    kv = re.compile(r"([a-z_0-9]+)=(-?[0-9.]+)")
    with open(path, errors="replace") as f:
        for line in f:
            text = line.split(" ", 1)[1] if line[:1].isdigit() else line
            if text.startswith("# live") or text.startswith("# proc"):
                tag = text[2:6]
                # "loop now=.. max=.." and "i2c now=.. max=..": keep them apart
                text2 = re.sub(r"loop now=(\d+) max=(\d+)", r"loop_now=\1 loop_max=\2", text)
                text2 = re.sub(r"i2c now=(\d+) max=(\d+)", r"i2c_now=\1 i2c_max=\2", text2)
                text2 = re.sub(r"(filt_cyc|cursor_cyc) max=", r"\1=", text2)
                for k, v in kv.findall(text2):
                    last[f"{tag}.{k}"] = float(v)
            elif "ERROR" in text:
                counts["error_lines"] += 1
                if len(examples) < 5:
                    examples.append(text.strip())
            elif "SENSOR RESTARTED" in text:
                counts["sensor_restarted"] += 1
            elif text.startswith("# CAL gyro_bias"):
                counts["cal_lines"] += 1
            elif text.startswith("# Hello"):
                counts["hello"] += 1
            elif text.startswith("# FILTER"):
                counts["filter_changes"] += 1
    return last, counts, examples


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", help="packet CSV from imu_live.py --csv or ble_receiver.py --csv")
    ap.add_argument("--text-log", help="RTT channel 0 text from imu_live.py --text-log")
    ap.add_argument("--link", choices=("auto", "rtt", "ble"), default="auto",
                    help="loss limits: rtt expects 0 lost (default: ble if the CSV has pc_time_s)")
    ap.add_argument("--plot", help="save an overview plot (PNG)")
    args = ap.parse_args()

    rows = pc.load(args.csv)
    if not rows:
        sys.exit("empty CSV")
    link = args.link if args.link != "auto" else ("ble" if "pc_time_s" in rows[0] else "rtt")
    results = []   # (verdict, name, detail)

    def add(verdict, name, detail):
        results.append((verdict, name, detail))

    # ---- duration, loss, resets
    runs = pc.split_resets(rows)
    lost, gaps, longest = 0, 0, 0
    bad_dt = 0
    for run in runs:
        for a, b in zip(run, run[1:]):
            g = pc.seq_gap(a, b)
            if g:
                gaps += 1
                lost += g
                longest = max(longest, g)
            if b["t_ms"] - a["t_ms"] != 10 * (g + 1):
                bad_dt += 1
    dur_s = sum((r[-1]["t_ms"] - r[0]["t_ms"]) / 1000.0 for r in runs)
    total = len(rows) + lost
    loss_pct = 100.0 * lost / max(1, total)
    print(f"{args.csv}: {len(rows)} packets over {dur_s:.0f} s of board time ({dur_s / 60:.1f} min), link {link}")
    if dur_s < 540:
        add("WARN", "duration", f"{dur_s:.0f} s (< 9 min; the Dec 12 test is 10 min)")
    if link == "rtt":
        add("PASS" if lost == 0 else "FAIL", "lost packets", f"{lost} ({loss_pct:.3f} %), {gaps} gaps, longest {longest}")
    else:
        v = "PASS" if loss_pct < 1.0 else "WARN" if loss_pct < 5.0 else "FAIL"
        add(v, "lost packets", f"{lost} of {total} ({loss_pct:.2f} %), {gaps} gaps, longest {longest} "
                               f"({longest * 10} ms); received {len(rows) / max(dur_s, 1e-9):.1f} /s")
    add("PASS" if len(runs) == 1 else "FAIL", "board resets", f"{len(runs) - 1}")
    add("PASS" if bad_dt == 0 else "FAIL", "board timing", f"{bad_dt} steps where t_ms != 10 ms x seq step")

    # ---- PC arrival stalls (Bluetooth)
    if "pc_time_s" in rows[0]:
        pt = [r["pc_time_s"] for r in rows]
        stalls = sorted((b - a for a, b in zip(pt, pt[1:])), reverse=True)
        n_stall = sum(1 for s in stalls if s > 0.2)
        add("PASS" if (stalls and stalls[0] < 0.5) else "WARN", "Bluetooth stalls",
            f"longest pause between notifications {stalls[0] * 1000:.0f} ms, {n_stall} pauses > 200 ms")

    # ---- sensor dropouts
    started = False
    dropouts, drop_samples = 0, 0
    prev_no = False
    for r in rows:
        no = bool(r["flags"] & pc.FLAG_NO_IMU)
        if not no:
            started = True
        if started and no:
            drop_samples += 1
            if not prev_no:
                dropouts += 1
        prev_no = no
    add("PASS" if dropouts == 0 else "FAIL", "sensor dropouts",
        f"{dropouts} (sensor missing for {drop_samples * 10} ms in total)")

    # ---- drift at rest: first and last STILL_S of calibrated data
    cal = [r for r in rows if r["flags"] & pc.FLAG_CALIBRATED and not r["flags"] & pc.FLAG_NO_IMU]
    n_still = int(STILL_S * 100)
    if len(cal) > 3 * n_still:
        first, last = cal[:n_still], cal[-n_still:]
        gyro_sd = []
        for part in (first, last):
            gyro_sd.append(max(math.sqrt(mean([(r[k] - mean([q[k] for q in part])) ** 2 for r in part]))
                               for k in ("gx", "gy", "gz")) / GYRO_LSB_PER_DPS)
        still = max(gyro_sd) < 1.0
        dp = mean([r["pitch_cdeg"] for r in last]) / 100 - mean([r["pitch_cdeg"] for r in first]) / 100
        dr = mean([r["roll_cdeg"] for r in last]) / 100 - mean([r["roll_cdeg"] for r in first]) / 100
        dg = [(mean([r[k] for r in last]) - mean([r[k] for r in first])) / GYRO_LSB_PER_DPS for k in ("gx", "gy", "gz")]
        detail = (f"pitch {dp:+.2f} deg, roll {dr:+.2f} deg between first and last {STILL_S:.0f} s; "
                  f"gyro bias change {dg[0]:+.2f},{dg[1]:+.2f},{dg[2]:+.2f} deg/s")
        if still and max(abs(dp), abs(dr)) > 5.0:
            add("INFO", "drift at rest", "glove was still at the start and end but lying differently "
                "(> 5 deg apart), so this is a position change, not drift. " + detail)
        elif still:
            add("PASS" if max(abs(dp), abs(dr)) < 1.0 else "WARN", "drift at rest", detail)
        else:
            add("INFO", "drift at rest", "glove was not still at the start/end (gyro noise "
                f"{gyro_sd[0]:.1f}/{gyro_sd[1]:.1f} deg/s), so drift can't be judged. " + detail)

    # ---- board counters
    if args.text_log:
        last, counts, examples = parse_text_log(args.text_log)
        g = lambda k: int(last.get(k, -1))  # noqa: E731
        if not last:
            add("WARN", "board counters", "no '# live' lines in the text log (board not in READY state?)")
        else:
            add("PASS" if g("live.overruns") == 0 else "FAIL", "100 Hz overruns",
                f"{g('live.overruns')}; worst pass {g('live.loop_max')} us, worst I2C read {g('live.i2c_max')} us")
            add("PASS" if g("live.rtt_drop") <= 0 else "WARN", "RTT text drops", f"{g('live.rtt_drop')}")
            if "proc.i2c_err" in last:
                errs, held, rst = g("proc.i2c_err"), g("proc.held"), g("proc.restarts")
                add("PASS" if errs == 0 else "WARN" if rst == 0 else "FAIL", "I2C errors",
                    f"{errs} failed reads, {g('proc.retry_ok')} fixed by retry, {held} samples held, "
                    f"{rst} sensor restarts")
                add("INFO", "CPU per sample", f"tremor filter max {g('proc.filt_cyc')} cycles, "
                    f"cursor max {g('proc.cursor_cyc')} cycles (200 cycles = 1 us)")
            if "live.ble" in last:
                add("INFO", "board BLE counters",
                    f"state {g('live.ble')}, sent {g('live.sent')}, dropped {g('live.drop')}, errors {g('live.err')}, "
                    f"stuck {g('live.stuck')}, slow {g('live.slow')}")
        add("PASS" if counts["error_lines"] == 0 else "WARN", "ERROR lines",
            f"{counts['error_lines']}" + (": " + " / ".join(examples) if examples else ""))
        if counts["hello"] > 1:
            add("FAIL", "board restarts in text log", f"{counts['hello'] - 1}")

    print()
    for v, name, detail in results:
        print(f"  {v:4s}  {name:22s} {detail}")
    worst = "FAIL" if any(v == "FAIL" for v, _, _ in results) else \
        "WARN" if any(v == "WARN" for v, _, _ in results) else "PASS"
    print(f"\nRESULT: {worst}")

    if args.plot:
        plot(rows, args.plot, f"{os.path.basename(args.csv)}: {len(rows)} packets, {lost} lost ({loss_pct:.2f} %)")
    return 1 if worst == "FAIL" else 0


def plot(rows, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t0 = rows[0]["t_ms"]
    t = [(r["t_ms"] - t0) / 60000.0 for r in rows]
    fig, axs = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    axs[0].plot(t, [r["pitch_cdeg"] / 100 for r in rows], color="#257de0", lw=1, label="pitch")
    axs[0].plot(t, [r["roll_cdeg"] / 100 for r in rows], color="#f47230", lw=1, label="roll")
    axs[0].set_ylabel("angle (deg)")
    axs[0].legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=2, fontsize=8, frameon=False)
    gt, gv = [], []
    for a, b in zip(rows, rows[1:]):
        g = pc.seq_gap(a, b)
        if g and b["t_ms"] >= a["t_ms"]:
            gt.append((b["t_ms"] - t0) / 60000.0)
            gv.append(g)
    axs[1].vlines(gt, 0, gv, color="#257de0", lw=1)
    axs[1].set_ylabel("lost packets per gap")
    axs[1].set_xlabel("board time (min)")
    axs[1].set_ylim(bottom=0)
    for ax in axs:
        ax.grid(True, alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"Plot saved: {path}")


if __name__ == "__main__":
    sys.exit(main())
