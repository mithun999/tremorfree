"""Load packet CSVs written by tools/imu_live.py --csv (RTT) or tools/ble_receiver.py --csv (Bluetooth),
and split them into runs. Standard library only."""

import csv

FLAG_CALIBRATED = 0x01
FLAG_NO_IMU = 0x10

INT_COLS = ("seq", "t_ms", "flags", "ax", "ay", "az", "gx", "gy", "gz", "pitch_cdeg", "roll_cdeg",
            "flex1", "flex2", "flex3", "flex4", "fsr_l", "fsr_r", "batt_mv")


def fix_order(r):
    """ble_receiver.py before 2026-12-10 wrote flags, seq, t_ms under the header seq, t_ms, flags.
    Such a row has 'flags' > 255 (it holds the board time); swap the three values back. Works on str or int dicts."""
    if "flags" in r and int(r["flags"]) > 255:
        r = dict(r)
        r["seq"], r["t_ms"], r["flags"] = r["t_ms"], r["flags"], r["seq"]
    return r


def load(path):
    """List of dicts with int fields (and pc_time_s as float when the BLE receiver wrote it)."""
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            r = fix_order(r)
            d = {k: int(r[k]) for k in INT_COLS if k in r and r[k] != ""}
            if "pc_time_s" in r and r["pc_time_s"]:
                d["pc_time_s"] = float(r["pc_time_s"])
            rows.append(d)
    if rows and "seq" not in rows[0]:
        raise SystemExit(f"{path}: not a packet CSV (needs the columns of imu_live.py --csv / ble_receiver.py --csv)")
    return rows


def seq_gap(prev, cur):
    """Packets missing between two rows (0 = consecutive)."""
    return (cur["seq"] - prev["seq"] - 1) & 0xFFFF


def split_resets(rows):
    """Split where the board restarted (board time went backwards)."""
    runs, cur = [], []
    for r in rows:
        if cur and r["t_ms"] < cur[-1]["t_ms"]:
            runs.append(cur)
            cur = []
        cur.append(r)
    if cur:
        runs.append(cur)
    return runs
