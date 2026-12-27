#!/usr/bin/env python3
"""Turn a TremorFree RTT log into labelled CSV files for the ML model.

Record a log with J-Link RTT Logger (or RTT Viewer's "Log terminal output"), then run:

    python tools/rtt_to_csv.py rtt_log.txt
    python tools/rtt_to_csv.py rtt_log.txt more_log.txt --out dataset

Rehab-score protocol (fw dec15-rehab-v1 or later, docs/rehab-recording.md), one log per person:

    python tools/rtt_to_csv.py p1.txt --person p1 --hand right --out data/dataset/rehab

    -> data/dataset/rehab/rest_table_normal_p1_right_rep1.csv, voluntary_heavy_p1_right_rep2.csv, ... (18 files)
       data/dataset/rehab/all_segments_p1.csv
    Columns: t_s, ax_g..gz_dps, pitch_deg, roll_deg, seq, ax_raw..gz_raw, task, condition, person, hand, rep
    (raw sensor data: no tremor filter; gyro bias from calibration removed in the dps columns only).
    If a segment was recorded twice, the last finished take gets the normal name and earlier takes go to
    the "superseded" sub-folder.

Older logs (Dec 8 labels rest/tilt_*/press), output (folder "dataset" by default):
    data/dataset/rest/rest_rep1.csv, data/dataset/tilt_up/tilt_up_rep1.csv, ...   one file per segment
    data/dataset/all_segments.csv                                        everything, with label and rep columns

CSV columns:
    t_s        time from the segment start, seconds (device clock, 10 ms steps)
    ax_g..az_g acceleration in g (8192 counts per g)
    gx_dps..   angular rate in deg/s (65.5 counts per deg/s), gyro bias from calibration removed
    pitch_deg, roll_deg   complementary-filter angles from the board
    label, rep

Only the Python standard library is used. Aborted segments are skipped.
"""

import argparse
import csv
import os
import re
import sys
from collections import OrderedDict

ACCEL_LSB_PER_G = 8192.0
GYRO_LSB_PER_DPS = 65.5
SAMPLE_HZ = 100

RE_CAL = re.compile(r"# CAL gyro_bias_raw=(-?\d+),(-?\d+),(-?\d+)")
RE_START = re.compile(r"# SEG START idx=(\d+) label=(\w+) rep=(\d+) dur_s=(\d+)")
RE_START_BIAS = re.compile(r"gyro_bias_raw=(-?\d+),(-?\d+),(-?\d+)")
RE_END = re.compile(r"# SEG END idx=(\d+) label=(\w+) rep=(\d+) samples=(\d+) rtt_dropped=(\d+) overruns=(\d+)")
RE_TASK = re.compile(r"task=(\w+) cond=(\w+) person=p(\d+)")
RE_LSB = re.compile(r"accel_lsb_per_g=(\d+)")
RE_ABORT = re.compile(r"# SEG ABORT idx=(\d+) label=(\w+) rep=(\d+)")


def checksum_ok(body, hh):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    try:
        return cs == int(hh, 16)
    except ValueError:
        return False


def parse_d_line(text):
    """'D,seq,t_ms,ax,ay,az,gx,gy,gz,pitch_cdeg,roll_cdeg,seg*HH' -> list of ints, or None if damaged."""
    if "*" not in text:
        return None
    body, hh = text.rsplit("*", 1)
    if not checksum_ok(body, hh.strip()[:2]):
        return None
    parts = body.split(",")
    if len(parts) != 12:
        return None
    try:
        return [int(p) for p in parts[1:]]
    except ValueError:
        return None


def read_segments(paths, default_bias=None):
    """Yield finished segments as dicts from one or more log files, in order."""
    stats = {"bad_lines": 0}
    segments = []
    for path in paths:
        bias = default_bias
        cur = None
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            for raw_line in fh:
                line = raw_line.strip("\r\n")
                # RTT Viewer can put a time stamp in front: find where our text starts.
                d_pos = line.find("D,")
                h_pos = line.find("# ")
                if d_pos >= 0 and (h_pos < 0 or d_pos < h_pos):
                    if cur is None:
                        continue
                    vals = parse_d_line(line[d_pos:].strip())
                    if vals is None:
                        stats["bad_lines"] += 1
                        continue
                    cur["rows"].append(vals)
                    continue
                if h_pos < 0:
                    continue
                text = line[h_pos:]
                m = RE_CAL.search(text)
                if m:
                    bias = tuple(int(v) for v in m.groups())
                    continue
                m = RE_START.search(text)
                if m:
                    mb = RE_START_BIAS.search(text)
                    seg_bias = tuple(int(v) for v in mb.groups()) if mb else bias
                    if seg_bias is None:
                        print(f"WARNING: {m.group(2)} rep {m.group(3)} in {path}: no gyro calibration in the log "
                              "before it (logging started after '# CAL'?). Gyro columns keep the bias; "
                              "pass --bias x,y,z from the RTT window to fix.")
                    cur = {
                        "idx": int(m.group(1)),
                        "label": m.group(2),
                        "rep": int(m.group(3)),
                        "dur_s": int(m.group(4)),
                        "bias": seg_bias,
                        "rows": [],
                        "file": path,
                        "accel_lsb": ACCEL_LSB_PER_G,
                    }
                    mt = RE_TASK.search(text)
                    if mt:
                        cur["task"], cur["cond"], cur["person"] = mt.group(1), mt.group(2), int(mt.group(3))
                    ml = RE_LSB.search(text)
                    if ml:
                        cur["accel_lsb"] = float(ml.group(1))
                    continue
                m = RE_ABORT.search(text)
                if m:
                    cur = None
                    continue
                m = RE_END.search(text)
                if m and cur is not None:
                    cur["fw_samples"] = int(m.group(4))
                    cur["fw_rtt_dropped"] = int(m.group(5))
                    cur["fw_overruns"] = int(m.group(6))
                    segments.append(cur)
                    cur = None
        if cur is not None:
            print(f"note: {path} ends in the middle of {cur['label']} rep {cur['rep']}; that segment is skipped")
    return segments, stats


def convert(seg, raw_columns, person=None, hand=None):
    rows = []
    lsb = seg.get("accel_lsb", ACCEL_LSB_PER_G)
    bx, by, bz = seg["bias"] or (0, 0, 0)
    t0 = seg["rows"][0][1] if seg["rows"] else 0
    for seq, t_ms, ax, ay, az, gx, gy, gz, pitch_c, roll_c, _seg in seg["rows"]:
        row = OrderedDict()
        row["t_s"] = f"{(t_ms - t0) / 1000.0:.3f}"
        row["ax_g"] = f"{ax / lsb:.5f}"
        row["ay_g"] = f"{ay / lsb:.5f}"
        row["az_g"] = f"{az / lsb:.5f}"
        row["gx_dps"] = f"{(gx - bx) / GYRO_LSB_PER_DPS:.4f}"
        row["gy_dps"] = f"{(gy - by) / GYRO_LSB_PER_DPS:.4f}"
        row["gz_dps"] = f"{(gz - bz) / GYRO_LSB_PER_DPS:.4f}"
        row["pitch_deg"] = f"{pitch_c / 100.0:.2f}"
        row["roll_deg"] = f"{roll_c / 100.0:.2f}"
        if raw_columns:
            for name, v in zip(("seq", "ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw"),
                               (seq, ax, ay, az, gx, gy, gz)):
                row[name] = v
        if "task" in seg:
            row["task"] = seg["task"]
            row["condition"] = seg["cond"]
            row["person"] = person
            row["hand"] = hand
        else:
            row["label"] = seg["label"]
        row["rep"] = seg["rep"]
        rows.append(row)
    return rows


def seq_gaps(seg):
    gaps = 0
    for a, b in zip(seg["rows"], seg["rows"][1:]):
        if b[0] != a[0] + 1:
            gaps += b[0] - a[0] - 1
    return gaps


REHAB_TASKS = [("rest_table", ("normal",))] + [(t, ("normal", "light", "heavy", "shake"))
                                               for t in ("rest_hold", "voluntary")]
REHAB_REPS = 2


def write_rehab(segments, stats, args):
    """Rehab-score protocol: task_condition_person_hand_repN.csv, flat in --out."""
    if not args.hand:
        print("ERROR: rehab log: give the gloved hand, --hand left or --hand right")
        return 2
    segs = [seg for seg in segments if "task" in seg]
    log_people = sorted({seg["person"] for seg in segs})
    if args.person:
        m = re.fullmatch(r"[pP]?(\d+)", args.person.strip())
        if not m:
            print("ERROR: --person must look like p1, p2, ...")
            return 2
        person = f"p{int(m.group(1))}"
        if log_people != [int(m.group(1))]:
            print(f"WARNING: the board was set to person(s) {', '.join('p%d' % p for p in log_people)} in this log, "
                  f"but --person is {person}. Files are named {person}; the condition order on the board followed "
                  "the board's person number.")
    else:
        if len(log_people) != 1:
            print(f"ERROR: this log holds several people ({', '.join('p%d' % p for p in log_people)}): "
                  "split it per person or pass --person")
            return 2
        person = f"p{log_people[0]}"
    hand = args.hand

    os.makedirs(args.out, exist_ok=True)
    # Last finished take of each (task, cond, rep) wins the normal name.
    last = {}
    for i, seg in enumerate(segs):
        last[(seg["task"], seg["cond"], seg["rep"])] = i
    all_rows = []
    old_count = {}
    clipped_total = 0
    print(f"{'segment':<26}{'samples':>8}{'expected':>9}{'gaps':>6}{'fw drop':>8}{'clip':>6}  file")
    for i, seg in enumerate(segs):
        key = (seg["task"], seg["cond"], seg["rep"])
        base = f"{seg['task']}_{seg['cond']}_{person}_{hand}_rep{seg['rep']}"
        if last[key] == i:
            name = os.path.join(args.out, base + ".csv")
        else:
            old_count[key] = old_count.get(key, 0) + 1
            folder = os.path.join(args.out, "superseded")
            os.makedirs(folder, exist_ok=True)
            name = os.path.join(folder, f"{base}_take{old_count[key]}.csv")
        rows = convert(seg, True, person, hand)
        if not rows:
            continue
        with open(name, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        if last[key] == i:
            all_rows.extend(rows)
        # Samples at the accelerometer's full scale (+-32767/-32768 counts): clipped.
        clip = sum(1 for r in seg["rows"] if any(abs(v) >= 32767 for v in r[2:5]))
        clipped_total += clip if last[key] == i else 0
        expected = seg["dur_s"] * SAMPLE_HZ
        print(f"{seg['task'] + ' ' + seg['cond'] + ' rep ' + str(seg['rep']):<26}{len(rows):>8}{expected:>9}"
              f"{seq_gaps(seg):>6}{seg.get('fw_rtt_dropped', 0):>8}{clip:>6}  {name}")

    if all_rows:
        with open(os.path.join(args.out, f"all_segments_{person}.csv"), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
            w.writeheader()
            w.writerows(all_rows)

    missing = [f"{t}_{c} rep {r}" for t, conds in REHAB_TASKS for c in conds for r in range(1, REHAB_REPS + 1)
               if (t, c, r) not in last]
    print(f"\n{len(last)} of 18 segments for {person} ({hand} hand) written to {args.out}/")
    if stats["bad_lines"]:
        print(f"{stats['bad_lines']} damaged data lines were skipped (bad checksum)")
    if clipped_total:
        print(f"note: {clipped_total} samples hit the accelerometer's full scale (clipped); see docs/rehab-recording.md")
    if missing:
        print(f"missing: {', '.join(missing)}")
    else:
        print("all 18 segments present")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", help="RTT log file(s), in recording order")
    ap.add_argument("--out", default="data/dataset", help="output folder (default: data/dataset)")
    ap.add_argument("--labels", default="rest,tilt_up,tilt_down,tilt_left,tilt_right,press",
                    help="expected labels (default: rest,tilt_up,tilt_down,tilt_left,tilt_right,press)")
    ap.add_argument("--repeats", type=int, default=5, help="expected repeats per label (default: 5)")
    ap.add_argument("--seconds", type=int, default=30, help="expected seconds per segment (default: 30)")
    ap.add_argument("--raw", action="store_true", help="also write raw sensor counts and seq")
    ap.add_argument("--bias", help="gyro bias x,y,z in raw counts, for logs started after the '# CAL' line")
    ap.add_argument("--person", help="rehab protocol: person id, p1, p2, ... (default: the person in the log)")
    ap.add_argument("--hand", choices=("left", "right"), help="rehab protocol: gloved hand (required)")
    args = ap.parse_args(argv)

    default_bias = tuple(int(v) for v in args.bias.split(",")) if args.bias else None
    segments, stats = read_segments(args.logs, default_bias)
    if not segments:
        print("No finished segments found. Check that the log has '# SEG START' and '# SEG END' lines.")
        return 1

    if any("task" in seg for seg in segments):
        return write_rehab(segments, stats, args)

    os.makedirs(args.out, exist_ok=True)
    all_rows = []
    seen = {}
    print(f"{'segment':<16}{'samples':>8}{'expected':>9}{'gaps':>6}{'fw drop':>8}{'overrun':>8}  file")
    for seg in segments:
        key = (seg["label"], seg["rep"])
        seen[key] = seen.get(key, 0) + 1
        suffix = "" if seen[key] == 1 else f"_take{seen[key]}"
        rows = convert(seg, args.raw)
        if not rows:
            continue
        folder = os.path.join(args.out, seg["label"])
        os.makedirs(folder, exist_ok=True)
        name = os.path.join(folder, f"{seg['label']}_rep{seg['rep']}{suffix}.csv")
        with open(name, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        all_rows.extend(rows)
        expected = seg["dur_s"] * SAMPLE_HZ
        print(f"{seg['label'] + ' rep ' + str(seg['rep']) + suffix:<16}{len(rows):>8}{expected:>9}{seq_gaps(seg):>6}"
              f"{seg.get('fw_rtt_dropped', 0):>8}{seg.get('fw_overruns', 0):>8}  {name}")
        if seg["dur_s"] != args.seconds:
            print(f"  note: this segment was {seg['dur_s']} s, not {args.seconds} s")

    with open(os.path.join(args.out, "all_segments.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)

    missing = [f"{lab} rep {r}" for r in range(1, args.repeats + 1) for lab in args.labels.split(",")
               if (lab, r) not in seen]
    print(f"\n{len(segments)} segments, {len(all_rows)} samples written to {args.out}/")
    if stats["bad_lines"]:
        print(f"{stats['bad_lines']} damaged data lines were skipped (bad checksum)")
    if missing:
        print(f"missing: {', '.join(missing)}")
    else:
        print("every label and repeat is present")
    return 0


if __name__ == "__main__":
    sys.exit(main())
