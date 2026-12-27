#!/usr/bin/env python3
"""Live plot of TremorFree IMU packets (Dec 9) read over J-Link RTT through the board's USB.

The firmware (fw dec10-v1 or newer) sends a 42-byte binary packet per 100 Hz sample on RTT channel 1
(format: tools/tfpacket.py). This script connects to the on-board J-Link itself, so no RTT Viewer and
no USB-serial adapter are needed. Close J-Link RTT Viewer first: two programs reading RTT at once
steal each other's data.

Install once (Windows, in a terminal):
    pip install pylink-square matplotlib

Run from the repo folder:
    python tools/imu_live.py                     # live plot; text from RTT channel 0 is printed here too
    python tools/imu_live.py --csv run1.csv      # also save every packet
    python tools/imu_live.py --no-plot -d 60     # 60 s check without a window: prints stats each second
    python tools/imu_live.py --demo              # fake data, no board needed (tests the plot)
    python tools/imu_live.py --file ch1.bin      # read a binary file, e.g. from
                                                 #   JLinkRTTLogger -Device R7FA6E2BB -If SWD -Speed 4000 -RTTChannel 1 ch1.bin

fw dec13-v1 and newer (tremor filter + cursor):
    python tools/imu_live.py --csv run.csv --out-csv run_out.csv --text-log run.txt --method kf
        --out-csv   also save RTT channel 2 (tremor filter in/out, mouse report, CPU cycles) for
                    tools/check_tremor_board.py
        --text-log  save the text of RTT channel 0 (# live / # proc lines) for tools/stability_report.py
        --method    switch the board's tremor filter first: none, ma, bw or kf
        --tremor-test  start the board's tremor attenuation test (needs the Dec 15 firmware, key j / J / n):
                    6hz (~40 s, all filters), sweep (3-12 Hz, ~5.5 min) or manual (6 Hz on the current filter).
                    Stops by itself after the test unless -d is given. Then: python tools/tremor_attenuation.py
                    run_out.csv  (docs/tremor-attenuation-test.md)

Yaw (turning the hand flat, left/right) is plotted with pitch and roll and saved as the last CSV columns
(yaw_deg, yaw_raw_deg). The MPU-6050 has no compass, so yaw is the gyro added up (turning right = +). yaw_deg is
corrected the same way as on the board (firmware/src/imu.c imu_yaw_rate): turn rate about the vertical, and the leftover
gyro bias re-learned whenever the hand is still; yaw_raw_deg is the plain gz sum, to compare. Bias from the board's
"# CAL gyro_bias_raw" line (or the first 1 s after calibration, hand at rest); 0 while the board calibrates.
The uncorrected line is plotted only with --yaw-raw (it creeps by design, a few deg per minute). Press z in the
plot window to zero both. The board's cursor yaw (yaw= in the "# live" line, J-Link only) is drawn
as black dots. It starts at 0 at the neutral pose (start-up, c, recentre) and is smoothed (3 Hz); otherwise it
follows yaw_deg. Only with the board's yaw recentre switched on (key e, off by default since Dec 14) does it ease
back to 0 at rest inside the left/right dead zone.

The bottom chart is the sideways blend, worked out like the board's left/right mode 2 (firmware/src/cursor.c):
a x roll + (1 - a) x quick part of the yaw (a held turn fades out over --blend-fade s), from the neutral pose (first
0.3 s after calibration or z). Its roll part, yaw part and sum are drawn; black dots are the board's own side=
(the left/right input the cursor used, whichever mode is on). --blend-a / --blend-fade set a and the fade; once the
board prints its "# CURSOR blend" line (key g in blend mode) its values are used.

Mouse view (key m in the plot window switches; --view mouse starts there; J-Link, PR 14 firmware): what the board
sends as the mouse (RTT channel 2): an arrow and words for the direction of the last 0.1 s (LEFT, RIGHT+UP, ...),
still = 1 / 0 (hand at rest), CLUTCH held or MOUSE STOPPED, and dx / dy over time.

Sensor view (key a in the plot window switches; --view analog starts there; works over J-Link, a file or --demo):
the 4 flex sensors and 2 FSRs, raw ADC 0..4095, with their latest values in the legend. The FSR chart shows the
board's click thresholds (press above 500, release below 300).
    python tools/imu_live.py --view analog

Raw vs filtered (live plot of pitch and roll only):
    python tools/imu_live.py --filter all            # raw + moving average + Butterworth + Kalman, computed here
    python tools/imu_live.py --filter kf,bw          # just some of them
    python tools/imu_live.py --filter all --board-filter   # + the board's own C-filtered output (fw dec13-v1+)
    python tools/imu_live.py --demo --filter all     # try it without a board (demo has a 6 Hz wobble)
    For a saved CSV use tools/plot_filters.py.

The RTT block is found from the newest build/**/*.map (symbol _SEGGER_RTT); if that fails, J-Link
searches RAM 0x20000000..0x2000A000. At the end it prints packets, CRC errors and lost packets.
"""

import argparse
import csv
import glob
import math
import os
import re
import signal
import sys
import threading
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tfpacket as tp  # noqa: E402
import tremor_filters as tf  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEVICE = "R7FA6E2BB"
RAM_START, RAM_SIZE = 0x20000000, 0xA000


# ---------------------------------------------------------------- byte sources
def find_rtt_address(map_path=None):
    paths = [map_path] if map_path else glob.glob(os.path.join(REPO, "firmware", "build", "**", "*.map"), recursive=True)
    paths = [p for p in paths if p and os.path.isfile(p)]
    if not paths:
        return None, None
    path = max(paths, key=os.path.getmtime)
    with open(path, errors="replace") as f:
        for line in f:
            m = re.match(r"\s*([0-9a-fA-F]{8})\s+[0-9a-fA-F]{8}\s+[0-9a-fA-F]+\s+\d+\s+_SEGGER_RTT\s*$", line)
            if m:
                return int(m.group(1), 16), path
            m = re.match(r"\s*0x([0-9a-fA-F]{8})\s+_SEGGER_RTT\s*$", line)      # GNU ld style
            if m:
                return int(m.group(1), 16), path
    return None, path


# --tremor-test: key sent to the board, seconds to record (test length + margin; 0 = until Ctrl+C)
TREMOR_TEST_KEYS = {"6hz": ("j", 46), "sweep": ("J", 330), "manual": ("n", 0)}

class JLinkSource:
    """Reads RTT channel 1 (binary) and, optionally, channel 0 (text) via the J-Link DLL."""

    def __init__(self, args):
        try:
            import pylink
        except ImportError:
            sys.exit("pylink is missing. Run:  pip install pylink-square")
        self.pylink = pylink
        self.text = not args.no_text          # print channel 0 here
        self.ble_rate = None       # (packets/s, state, dropped) from the board's "# live" lines, or None
        self._line = bytearray()
        self.board_yaw = []                            # (yaw=, side=) from "# live" lines not yet plotted
        self.blend_cfg = None                          # (fade s, a) from the board's "# CURSOR blend" line
        self.x_mode = None                             # ROLL / YAW / BLEND from the board's "# CURSOR" line
        self.text_log = open(args.text_log, "w", encoding="ascii", errors="replace") if args.text_log else None
        self.want_out = bool(args.out_csv or args.board_filter)
        jl = pylink.JLink()
        jl.open(serial_no=args.serial) if args.serial else jl.open()
        jl.set_tif(pylink.enums.JLinkInterfaces.SWD)
        jl.connect(args.device, speed=args.speed)
        if jl.halted():
            jl.restart()                        # never leave the board stopped
        self.jl = jl

        addr, mp = find_rtt_address(args.map)
        if addr is not None:
            print(f"RTT block at 0x{addr:08X} (from {os.path.relpath(mp, REPO)})")
            jl.rtt_start(addr)
            if not self._wait_found(2.0):
                print("Not found there (old .map?), searching RAM instead...")
                jl.rtt_stop()
                addr = None
        if addr is None:
            jl.exec_command(f"SetRTTSearchRanges 0x{RAM_START:08X} 0x{RAM_SIZE:X}")
            jl.rtt_start(None)
            if not self._wait_found(6.0):
                sys.exit("RTT block not found. Is the board running fw dec9-v1 or newer?")
        n = jl.rtt_get_num_up_buffers()
        name = jl.rtt_get_buf_descriptor(1, True).name if n > 1 else ""
        if n < 2:
            sys.exit(f"The board has {n} RTT up channel(s); channel 1 needs fw dec9-v1 or newer.")
        print(f"RTT up channels: {n}, channel 1 = '{name}'")
        if not self.want_out and n >= 3:
            self.want_out = True                   # channel 2 is there: read it for the mouse view (key m)
        elif self.want_out and n < 3:
            sys.exit(f"The board has {n} RTT up channels; --out-csv / --board-filter need channel 2 "
                     "(fw dec13-v1 or newer).")
        # Throw away what is already waiting in the RTT buffers (the J-Link DLL can hold minutes of packets from an
        # earlier session: Dec 17 runs started with ~18,000 old samples and a false "lost" gap).
        t_end = time.time() + 1.0
        while time.time() < t_end:
            got = len(jl.rtt_read(1, 65536)) + (len(jl.rtt_read(2, 65536)) if n >= 3 else 0)
            if not got:
                break
        if args.method:
            key = str(tp.METHOD_NAMES.index(args.method)).encode()
            jl.rtt_write(0, list(key))
            print(f"Sent key '{key.decode()}' -> tremor filter {args.method}")
        for ch in (getattr(args, "keys", None) or ""):
            time.sleep(0.1)                         # the board reads one key per 10 ms tick
            jl.rtt_write(0, list(ch.encode()))
            print(f"Sent key '{ch}'")
        if getattr(args, "tremor_test", None):
            if args.method:
                time.sleep(0.1)                     # the board reads one key per 10 ms tick
            key = TREMOR_TEST_KEYS[args.tremor_test][0].encode()
            jl.rtt_write(0, list(key))
            print(f"Sent key '{key.decode()}' -> tremor test {args.tremor_test}: keep the hand still on the table")

    def _wait_found(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            try:
                if self.jl.rtt_get_num_up_buffers() > 0:
                    return True
            except self.pylink.errors.JLinkRTTException:
                pass
            time.sleep(0.1)
        return False

    def read(self):
        txt = bytes(self.jl.rtt_read(0, 4096))     # always read channel 0: the "# live" line has the BLE counters
        if txt:
            self._line += txt
            *lines, rest = self._line.split(b"\n")
            self._line = bytearray(rest)
            for ln in lines:
                line = ln.decode("ascii", "replace").rstrip()
                self._ble_from_live(line)
                m = self._CAL_RE.search(line)
                if m:                                  # the board's gyro bias, for the yaw plot
                    self.bias_dps = [int(v) / tp.GYRO_LSB_PER_DPS for v in m.groups()]
                m = self._YAW_RE.search(line)
                if m:                                  # the board's own cursor yaw and side= (4 per second), as dots
                    self.board_yaw.append((float(m.group(1)), float(m.group(2)) if m.group(2) else float("nan")))
                m = self._NOTCH_RE.search(line)
                if m:                                  # auto-notch mode, from '# NOTCH mode=' or the '# ml' line
                    self.notch_mode = m.group(1)
                m = self._MODE_RE.search(line)
                if m:                                  # which left/right source the board's cursor uses (side=)
                    self.x_mode = m.group(1)
                m = self._FLEXCAL_RE.search(line)
                if m:                                  # per-finger flex thresholds: drawn in the sensor view
                    f = ("index", "middle", "ring", "little").index(m.group(1))
                    self.flex_cal = dict(self.flex_cal)
                    self.flex_cal[f] = ({"on": int(m.group(5)), "off": int(m.group(6)), "below": m.group(4) == "below",
                                         "enabled": True} if m.group(4) else {"enabled": False})
                m = self._BLEND_RE.search(line)
                if m:                                  # the board's blend settings: use the same on the PC
                    self.blend_cfg = (float(m.group(1)), float(m.group(2)))
                if self.text:
                    print("[ch0] " + line)
                if self.text_log:
                    self.text_log.write(f"{time.time():.3f} {line}\n")
        return bytes(self.jl.rtt_read(1, 8192))

    notch_mode = None

    def send_key(self, key):
        self.jl.rtt_write(0, list(key.encode()))

    def read_out(self):
        return bytes(self.jl.rtt_read(2, 8192)) if self.want_out else b""

    _CAL_RE = re.compile(r"^# CAL gyro_bias_raw=(-?\d+),(-?\d+),(-?\d+)")
    _YAW_RE = re.compile(r"^# live .*?\byaw=(-?\d+(?:\.\d+)?)(?: side=(-?\d+(?:\.\d+)?))? deg")
    _NOTCH_RE = re.compile(r"^# (?:NOTCH mode=|ml .*? notch=)(off|auto|on)\b")
    _MODE_RE = re.compile(r"^# CURSOR left/right from (ROLL|YAW|BLEND)")
    _BLEND_RE = re.compile(r"^# CURSOR blend: held turn fades in (-?[\d.]+) s.*?roll share a=(-?[\d.]+)")
    _BLE_RE = re.compile(r"ble=(-?\d+) sent=\d+ drop=(\d+).*?bpkt=(\d+)")
    # Flex calibration result (key b): "# FLEX index (scroll up): straight 900, bent 2400 -> bent when above 1800,
    # straight again below 1500 (...)" or "... -> OFF (...)". Raw ADC counts, as the board uses them.
    _FLEXCAL_RE = re.compile(r"^# FLEX (index|middle|ring|little)\b[^:]*: straight (\d+), bent (\d+)"
                             r"(?: -> bent when (above|below) (\d+), straight again (?:below|above) (\d+))?")
    flex_cal = {}                              # finger index 0..3 -> dict(on, off, below, enabled), from '# FLEX'

    def _ble_from_live(self, line):
        """Bluetooth packets/s from the bpkt= counter of two "# live" lines (4 per second)."""
        m = self._BLE_RE.search(line) if line.startswith("# live") else None
        if not m:
            return
        now = time.time()
        state, drop, bpkt = int(m.group(1)), int(m.group(2)), int(m.group(3))
        prev = getattr(self, "_ble_prev", None)
        if prev and now > prev[0] and bpkt >= prev[1]:
            self.ble_rate = ((bpkt - prev[1]) / (now - prev[0]), state, drop, now)
        self._ble_prev = (now, bpkt)

    def close(self):
        if self.text_log:
            self.text_log.close()
        try:
            self.jl.rtt_stop()
            self.jl.close()
        except Exception:
            pass


class FileSource:
    """Reads a binary file and keeps following it as it grows (like tail -f)."""

    def __init__(self, path):
        self.f = open(path, "rb")

    def read(self):
        return self.f.read(8192)

    def close(self):
        self.f.close()


class DemoSource:
    """Fake 100 Hz packets (tremor-like wobble) cut into 20-byte chunks, as BLE would deliver them."""

    def __init__(self):
        self.t0 = time.time()
        self.seq = 0
        self.pending = b""

    def read(self):
        due = int((time.time() - self.t0) * 100)
        data = bytearray()
        while self.seq < due:
            t = self.seq / 100.0
            pitch = 20 * math.sin(2 * math.pi * 0.2 * t) + 3 * math.sin(2 * math.pi * 6 * t)
            roll = 10 * math.cos(2 * math.pi * 0.15 * t)
            ax = int(-math.sin(math.radians(pitch)) * 8192)
            az = int(math.cos(math.radians(pitch)) * 8192)
            gy = int(3 * 2 * math.pi * 6 * math.cos(2 * math.pi * 6 * t) * 65.5)
            bend = int(2000 + 1500 * math.sin(2 * math.pi * 0.5 * t))
            p = tp.ImuPacket(tp.FLAG_CALIBRATED | tp.FLAG_ANALOG, self.seq & 0xFFFF, 5000 + 10 * self.seq,
                             ax, 0, az, 0, gy, 0, int(pitch * 100), int(roll * 100),
                             bend, bend, 2000, 2000, 4095 if (int(t) % 4) == 0 else 0, 0, 3900)
            data += tp.pack(p)
            self.seq += 1
        self.pending += bytes(data)
        out, self.pending = self.pending[:20 * 40], self.pending[20 * 40:]
        return out

    def close(self):
        pass


# ---------------------------------------------------------------- reader thread
class Yaw:
    """Yaw like the board's (firmware/src/imu.c imu_yaw_rate): turn rate about the vertical (tilt-compensated), and while the
    hand is still (all gyro axes under 6 dps and 1 g for 0.5 s) the leftover gyro bias is re-learned and yaw holds.
    Turning right = + (CURSOR_YAW_SIGN in firmware/src/cursor.c). Also keeps the plain gz sum (no correction) to compare."""
    BIAS_SAMPLES = 100
    STILL_DPS, STILL_G, STILL_N, TAU_S, MAX_DPS = 6.0, 0.06, 50, 4.0, 2.0
    AVG_S, LEARN_DPS = 0.5, 1.5
    SPIKE_DPS, SPIKE_STEP_DPS = 450.0, 250.0
    UP_TAU_S, UP_TAU_STILL_S = 5.0, 0.5               # IMU_UP_TAU_S, IMU_UP_TAU_STILL_S

    def _att_update(self, u, w, kp):
        """Attitude quaternion (sensor -> world, Z up): turned by the gyro, pulled towards the accelerometer with gain
        kp per second (firmware/src/imu.c att_update)."""
        acc = (u["ax_g"], u["ay_g"], u["az_g"])
        a = math.sqrt(sum(v * v for v in acc))
        if self.q is None:
            if a < 0.2:
                return
            roll = math.atan2(acc[1], acc[2])
            pitch = math.atan2(-acc[0], math.hypot(acc[1], acc[2]))
            cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
            self.q, self.psi = [cr * cp, sr * cp, cr * sp, -sr * sp], 0.0
            return
        q0, q1, q2, q3 = self.q
        w = [math.radians(v) for v in w]
        if a > 0.2:
            m = [v / a for v in acc]
            up = self._up()
            w[0] += kp * (m[1] * up[2] - m[2] * up[1])
            w[1] += kp * (m[2] * up[0] - m[0] * up[2])
            w[2] += kp * (m[0] * up[1] - m[1] * up[0])
        d = (-q1 * w[0] - q2 * w[1] - q3 * w[2], q0 * w[0] + q2 * w[2] - q3 * w[1],
             q0 * w[1] - q1 * w[2] + q3 * w[0], q0 * w[2] + q1 * w[1] - q2 * w[0])
        q = [qi + 0.005 * di for qi, di in zip(self.q, d)]
        n = math.sqrt(sum(v * v for v in q))
        self.q = [v / n for v in q]

    def _up(self):
        q0, q1, q2, q3 = self.q
        return (2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3)

    def _heading(self):
        q0, q1, q2, q3 = self.q
        return math.degrees(math.atan2(2 * (q1 * q2 + q0 * q3), 1 - 2 * (q2 * q2 + q3 * q3)))

    def __init__(self):
        self.reset()

    def reset(self):
        self.deg = 0.0
        self.raw_deg = 0.0
        self.bias = None                           # calibration bias, dps (x, y, z)
        self.zb = [0.0, 0.0, 0.0]                  # still-hand correction on top
        self.still_n = 0
        self.prev_w, self.prev_rate, self.spikes = [0.0, 0.0, 0.0], 0.0, 0
        self.w_avg = [0.0, 0.0, 0.0]
        self.q, self.psi = None, 0.0                # attitude quaternion, heading of sensor X (deg)
        self._sum, self._n, self._t = [0.0, 0.0, 0.0], 0, None

    def zero(self):
        self.deg = self.raw_deg = 0.0

    def step(self, u, ok, src):
        if not ok:                                 # calibrating / no sensor: start again afterwards
            self.reset()
            return float("nan"), float("nan")
        g = (u["gx_dps"], u["gy_dps"], u["gz_dps"])
        nb = getattr(src, "bias_dps", None)
        if nb is not None:                         # the board finished a calibration: use its bias, zero yaw
            src.bias_dps = None
            self.reset()
            self.bias = nb
        if self.bias is None:                      # no "# CAL" line seen: average the first 1 s at rest
            self._sum = [s + v for s, v in zip(self._sum, g)]
            self._n += 1
            if self._n >= self.BIAS_SAMPLES:
                self.bias = [s / self._n for s in self._sum]
            return 0.0, 0.0
        w0 = [v - b for v, b in zip(g, self.bias)]
        w = [v - z for v, z in zip(w0, self.zb)]
        a = math.sqrt(u["ax_g"] ** 2 + u["ay_g"] ** 2 + u["az_g"] ** 2)
        calm = abs(a - 1.0) < self.STILL_G and all(abs(v) < self.STILL_DPS for v in w)
        self.w_avg = [m + 0.01 / self.AVG_S * (v - m) for m, v in zip(self.w_avg, w)]
        steady = all(abs(m) < self.LEARN_DPS for m in self.w_avg)
        # still = calm AND averaged rate ~0, 0.5 s in a row; slow steady moves are integrated, not held
        self.still_n = min(self.still_n + 1, self.STILL_N) if (calm and steady) else 0
        dt = 0.0 if self._t is None else u["t_s"] - self._t
        self._t = u["t_s"]
        dt = dt if 0.0 < dt < 0.2 else 0.0
        self.raw_deg -= w0[2] * dt
        if self.still_n >= self.STILL_N:
            self._att_update(u, w, 1.0 / self.UP_TAU_STILL_S)
            if self.q:
                self.psi = self._heading()             # at rest: heading held, no yaw
            k = 0.01 / self.TAU_S
            self.zb = [max(-self.MAX_DPS, min(self.MAX_DPS, z + k * (v - z))) for z, v in zip(self.zb, w0)]
            self.prev_w, self.prev_rate = list(w), 0.0
        else:
            spike = any(abs(v) > self.SPIKE_DPS or abs(v - p) > self.SPIKE_STEP_DPS for v, p in zip(w, self.prev_w))
            self.prev_w = list(w)
            if spike:                              # I2C glitch / knock: use the last good rate
                self.spikes += 1
                rate = self.prev_rate
            else:                                  # rate about the vertical: gyro . "up" (no 1/cos blow-up)
                # rate = change of heading (path-independent: wrist circles/sways leave no yaw); hand pointing near
                # straight up/down: gyro . up instead (firmware/src/imu.c imu_yaw_rate)
                self._att_update(u, w, 1.0 / self.UP_TAU_S)
                rate = 0.0
                if self.q:
                    up = self._up()
                    psi = self._heading()
                    if abs(up[0]) < 0.87:
                        d = psi - self.psi
                        d = d - 360 if d > 180 else d + 360 if d < -180 else d
                        rate = d / 0.01
                    else:
                        rate = sum(wi * ui for wi, ui in zip(w, up))
                    self.psi = psi
                self.prev_rate = rate
            self.deg -= rate * dt
        return self.deg, self.raw_deg


class Blend:
    """Sideways blend like the board's (firmware/src/cursor.c, left/right mode 2): a x roll + (1 - a) x quick part of the yaw.
    Both from the neutral pose (average of the first 0.3 s after calibration or z, as the board after start-up / c).
    Yaw is low-passed at 3 Hz as on the board; its quick part = yaw minus a follower with time constant `fade`
    (0 = no fade), kept between 0 and the yaw. Settings follow the board's "# CURSOR blend" line when it is seen."""
    NEUTRAL_N = 30

    def __init__(self, a=0.85, fade=2.0):
        self.a, self.fade = a, fade
        self.reset()

    def reset(self):
        self.n, self.sum_roll, self.sum_yaw = 0, 0.0, 0.0
        self.roll0 = self.yaw0 = None
        self.yaw_f = self.slow = 0.0

    def step(self, roll_deg, yaw_deg, ok):
        nan = float("nan")
        if not ok or yaw_deg != yaw_deg:
            self.reset()
            return nan, nan, nan
        if self.roll0 is None:
            self.n += 1
            self.sum_roll += roll_deg
            self.sum_yaw += yaw_deg
            if self.n < self.NEUTRAL_N:
                return nan, nan, nan
            self.roll0, self.yaw0 = self.sum_roll / self.n, self.sum_yaw / self.n
        k = 0.01 / ((1.0 / (2 * math.pi * 3.0)) + 0.01)
        self.yaw_f += k * ((yaw_deg - self.yaw0) - self.yaw_f)
        q = self.yaw_f
        if self.fade > 0:
            self.slow += (self.yaw_f - self.slow) * (0.01 / self.fade)
            q = self.yaw_f - self.slow
            q = min(max(q, 0.0), self.yaw_f) if self.yaw_f >= 0 else max(min(q, 0.0), self.yaw_f)
            self.slow = self.yaw_f - q
        r = self.a * (roll_deg - self.roll0)
        y = (1.0 - self.a) * q
        return r, y, r + y


ANALOG_KEYS = ("flex1", "flex2", "flex3", "flex4", "fsr_l", "fsr_r")
ANALOG_NAMES = {"flex1": "flex index A0 (scroll up)", "flex2": "flex middle A1 (scroll down)",
                "flex3": "flex ring A2 (back)", "flex4": "flex little A3", "fsr_l": "FSR thumb A4", "fsr_r": "unused (A5 = battery)"}
FLEX_KF_R, FLEX_KF_Q = 225.0, 60.0    # firmware/src/cursor.c CURSOR_FLEX_KF_R / _Q (flex Kalman after the median)
FSR_PRESS, FSR_RELEASE = 150, 80        # firmware/src/cursor.c CURSOR_FSR_PRESS / RELEASE


class Receiver:
    def __init__(self, source, window_s, csv_path, out_csv_path=None, filters=(), board=False, blend=(0.85, 2.0)):
        self.src = source
        self.filters = {m: (tf.make(m), tf.make(m)) for m in filters}   # Python filters for pitch, roll
        self.board = board
        self.read_out = hasattr(source, "read_out")    # channel 2 (mouse reports) whenever the source has it
        self.parser = tp.StreamParser()
        self.out_parser = tp.OutStreamParser()
        self.out_file = None
        if out_csv_path:
            self.out_file = open(out_csv_path, "w", newline="")
            self.out_csv = csv.writer(self.out_file)
            self.out_csv.writerow(tp.OUT_CSV_HEADER)
        n = int(window_s * 100)
        self.t = deque(maxlen=n)
        self.cols = {k: deque(maxlen=n) for k in
                     ("pitch_deg", "roll_deg", "yaw_deg", "yaw_raw_deg", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps",
                      "blend_roll", "blend_yaw", "blend")}
        for m in self.filters:
            self.cols[m + "_pitch"] = deque(maxlen=n)
            self.cols[m + "_roll"] = deque(maxlen=n)
        self.bt = deque(maxlen=n)                       # board's filtered output (RTT channel 2)
        self.bcols = {"pitch": deque(maxlen=n), "roll": deque(maxlen=n)}
        self.board_method = None
        self.yaw = Yaw()
        self.byt = deque(maxlen=n // 10)               # board's cursor yaw from "# live" (RTT only), 4 per second
        self.byaw = deque(maxlen=n // 10)
        self.bside = deque(maxlen=n // 10)             # board's side= (the cursor's left/right input)
        self.mt = deque(maxlen=n)                      # mouse reports the board sends (RTT channel 2, 100 Hz)
        self.mdx = deque(maxlen=n)
        self.mdy = deque(maxlen=n)
        self.mflags = deque(maxlen=n)
        self.acols = {k: deque(maxlen=n) for k in ANALOG_KEYS}   # flex1..4, fsr_l, fsr_r (raw ADC)
        for k in ANALOG_KEYS[:4]:
            self.acols[k + "_med"] = deque(maxlen=n)              # flex after the board's median of 5
            self.acols[k + "_kf"] = deque(maxlen=n)               # ... then the board's Kalman (firmware/src/cursor.c)
        self.flex_hist = [deque(maxlen=5) for _ in range(4)]
        self.flex_kf = [[0.0, 0.0] for _ in range(4)]             # Kalman estimate, variance (0 = not started)
        self.blend = Blend(*blend)
        self.flags = 0
        self.last = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.rate_hz = 0.0
        self.error = None
        # --method: the board has sometimes taken the filter key only after many seconds (Dec 16: whole runs on the
        # previous filter). So check the method in every OUT packet, resend the key every 0.5 s until it matches,
        # and keep the OUT CSV rows only from then on.
        self.want_notch = None                          # --notch: press N until the '# ml' / '# NOTCH' line agrees
        self.notch_sent = 0.0
        self.notch_tries = 0
        self.want_method = None
        self.method_ok = True
        self.method_sent = 0.0
        self.csv_file = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["seq", "t_ms", "flags", "ax", "ay", "az", "gx", "gy", "gz", "pitch_cdeg", "roll_cdeg",
                               "flex1", "flex2", "flex3", "flex4", "fsr_l", "fsr_r", "batt_mv", "yaw_deg", "yaw_raw_deg"])

    def run(self):
        last_n, last_t = 0, time.time()
        try:
            while not self.stop.is_set():
                data = self.src.read()
                if self.read_out:
                    out = self.src.read_out()
                    opk = self.out_parser.feed(out) if out else []
                    if opk and not self.method_ok:
                        hit = [i for i, o in enumerate(opk) if o.method == self.want_method]
                        if hit:
                            self.method_ok = True
                            self.t_start = time.time()          # -d counts from here
                            opk = opk[hit[0]:]
                            print(f"Board filter is now {tp.METHOD_NAMES[self.want_method]}: recording OUT packets")
                        else:
                            if time.time() - self.method_sent > 0.5 and hasattr(self.src, "send_key"):
                                self.src.send_key(str(self.want_method))
                                self.method_sent = time.time()
                            opk = []
                    if opk and self.out_file:
                        self.out_csv.writerows(opk)
                    if opk:
                        with self.lock:
                            for o in opk:
                                self.mt.append(o.t_ms / 1000.0)
                                self.mdx.append(o.dx)
                                self.mdy.append(o.dy)
                                self.mflags.append(o.flags)
                    if opk and self.board:
                        with self.lock:
                            for o in opk:
                                if o.flags & tp.OUT_FLAG_IMU:
                                    self.bt.append(o.t_ms / 1000.0)
                                    self.bcols["pitch"].append(o.pitch_out)
                                    self.bcols["roll"].append(o.roll_out)
                                    self.board_method = tp.METHOD_NAMES[o.method] if o.method < len(tp.METHOD_NAMES) else "?"
                pkts = self.parser.feed(data) if data else []
                yaws = []
                if pkts:
                    with self.lock:
                        for p in pkts:
                            u = tp.to_units(p)
                            self.t.append(u["t_s"])
                            for k in ANALOG_KEYS:
                                self.acols[k].append(getattr(p, k))
                            for i, k in enumerate(ANALOG_KEYS[:4]):    # the board's median of 5 (firmware/src/cursor.c)
                                h = self.flex_hist[i]
                                h.append(getattr(p, k))
                                z = sorted(h)[len(h) // 2]
                                self.acols[k + "_med"].append(z)
                                kx = self.flex_kf[i]                 # same maths as cursor.c CURSOR_FLEX_KF_*
                                if kx[1] == 0.0:
                                    kx[0], kx[1] = float(z), FLEX_KF_R
                                else:
                                    pp = kx[1] + FLEX_KF_Q
                                    kg = pp / (pp + FLEX_KF_R)
                                    kx[0] += kg * (z - kx[0])
                                    kx[1] = (1.0 - kg) * pp
                                self.acols[k + "_kf"].append(int(round(min(4095.0, max(0.0, kx[0])))))
                            ok = (p.flags & tp.FLAG_CALIBRATED) and not (p.flags & tp.FLAG_NO_IMU)
                            u["yaw_deg"], u["yaw_raw_deg"] = self.yaw.step(u, ok, self.src)
                            yaws.append((u["yaw_deg"], u["yaw_raw_deg"]))
                            cfg = getattr(self.src, "blend_cfg", None)
                            if cfg:
                                self.blend.fade, self.blend.a = cfg
                            u["blend_roll"], u["blend_yaw"], u["blend"] = self.blend.step(u["roll_deg"], u["yaw_deg"], ok)
                            for m, (fp, fr) in self.filters.items():
                                if ok:
                                    u[m + "_pitch"] = fp.step(u["pitch_deg"])
                                    u[m + "_roll"] = fr.step(u["roll_deg"])
                                else:                  # not calibrated: start settled again later
                                    fp.reset()
                                    fr.reset()
                                    u[m + "_pitch"] = u[m + "_roll"] = float("nan")
                            for k, d in self.cols.items():
                                d.append(u[k])
                            self.flags = p.flags
                            self.last = p
                    if self.csv_file:
                        self.csv.writerows([p.seq, p.t_ms, p.flags, *p[3:], *("" if v != v else f"{v:.2f}" for v in y)]
                                          for p, y in zip(pkts, yaws))
                by = getattr(self.src, "board_yaw", None)
                if by and self.t:
                    with self.lock:
                        for v, side in by:             # time = the newest sample's board time (~0.1 s off at most)
                            self.byt.append(self.t[-1])
                            self.byaw.append(v)
                            self.bside.append(side)
                    by.clear()
                now = time.time()
                if self.want_notch and hasattr(self.src, "send_key"):
                    cur = getattr(self.src, "notch_mode", None)
                    if cur == self.want_notch:
                        print(f"Board notch mode is {cur}")
                        self.want_notch = None
                    elif now - self.notch_sent > 1.2 and self.notch_tries < 6:
                        # mode unknown (quiet view hides '# ml') or different: N makes the board print '# NOTCH mode='
                        self.src.send_key("N")             # cycles off -> auto -> on; the board answers '# NOTCH mode='
                        self.notch_sent, self.notch_tries = now, self.notch_tries + 1
                        self.src.notch_mode = None
                    elif self.notch_tries >= 6:
                        print(f"Could not set the notch to {self.want_notch} (board says {cur}); use key N by hand")
                        self.want_notch = None
                if now - last_t >= 1.0:
                    self.rate_hz = (self.parser.packets - last_n) / (now - last_t)
                    last_n, last_t = self.parser.packets, now
                if not data:
                    time.sleep(0.005)
        except Exception as e:  # shown in the plot title / console instead of a silent dead thread
            self.error = e
            self.stop.set()

    def status(self):
        sp = self.parser
        f = self.flags
        state = "no sensor" if f & tp.FLAG_NO_IMU else "REC" if f & tp.FLAG_RECORDING else \
            "countdown" if f & tp.FLAG_COUNTDOWN else "ready" if f & tp.FLAG_CALIBRATED else "calibrating"
        p = self.last
        analog = ""
        if p is not None and p.flags & tp.FLAG_ANALOG:
            analog = (f" | flex {p.flex1},{p.flex2},{p.flex3},{p.flex4} fsr {p.fsr_l}"
                      f" batt {p.batt_mv / 1000:.2f} V")
        ble = ""
        info = getattr(self.src, "ble_rate", None)
        if info is not None:
            rate, bstate, bdrop, t_info = info
            names = {0: "off", 1: "advertising", 2: "connected", 3: "streaming"}
            if time.time() - t_info > 2.0:
                ble = " | BLE ? (no # live line: board not in ready state)"
            else:
                ble = f" | BLE {rate:5.1f} pkt/s {names.get(bstate, bstate)} drop {bdrop}"
        out = ""
        if self.out_file:
            op = self.out_parser
            out = f" | out {op.packets} lost {op.lost} CRC {op.crc_errors}"
        y = self.yaw
        yaw = (f" | yaw {y.deg:+.1f} deg (uncorrected {y.raw_deg:+.1f}){' still' if y.still_n >= y.STILL_N else ''}"
               if y.bias is not None else "")
        return (f"{self.rate_hz:5.1f} Hz{yaw} | packets {sp.packets} | CRC errors {sp.crc_errors} | lost {sp.lost} | "
                f"junk bytes {sp.junk_bytes} | board {state}{analog}{ble}{out}")

    def summary(self):
        sp = self.parser
        verdict = "PASS" if sp.packets > 0 and sp.crc_errors == 0 else "FAIL"
        return (f"{verdict}: {sp.packets} packets, {sp.crc_errors} CRC errors, {sp.lost} lost "
                f"({100.0 * sp.lost / max(1, sp.packets + sp.lost):.2f} %), {sp.junk_bytes} junk bytes, "
                f"{sp.resets} board resets")


# ---------------------------------------------------------------- plot
def run_plot(rx, args):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    compare = bool(rx.filters) or rx.board
    # The uncorrected gz sum grows by design (no rest correction); shown only with --yaw-raw (always in the CSV).
    raw_yaw = [("yaw_raw_deg", "yaw UNCORRECTED (gz sum, grows by design)", "#c9b8f0", 1.0)] if args.yaw_raw else []
    # Sideways blend (left/right mode 2 on the board): its roll and yaw parts and their sum, from the neutral pose.
    blend_group = ("sideways blend (deg, right +)",
                   [("blend_roll", "roll part a x roll", "#2e9e5b", 1.0), ("blend_yaw", "yaw part (1-a) x quick yaw", "#7a4fd6", 1.0),
                    ("blend", "blend = sum (cursor left/right input)", "#d63b3b", 1.8)])
    if compare:
        # Raw vs filtered: one chart for pitch, one for roll.
        colors = {"ma": "#257de0", "bw": "#f47230", "kf": "#00b894", "wflc": "#f2a600", "none": "#9c9c9c"}
        names = {"ma": "moving average", "bw": "Butterworth", "kf": "Kalman", "wflc": "WFLC + Kalman 8 Hz",
                 "none": "no filter"}
        fig, axs = plt.subplots(4, 1, sharex=True, figsize=(10, 10))
        groups = []
        for axis in ("pitch", "roll"):
            keys = [(axis + "_deg", "raw (complementary filter)", "#b0b0b0", 1.0)]
            keys += [(f"{m}_{axis}", names[m] + " (Python)", colors[m], 1.8) for m in rx.filters]
            groups.append((f"{axis} (deg)", keys))
        groups.append(("yaw (deg, z = zero)", [("yaw_deg", "yaw (drift-corrected, right +)", "#7a4fd6", 1.6)]
                       + raw_yaw))
        groups.append(blend_group)
    else:
        fig, axs = plt.subplots(4, 1, sharex=True, figsize=(10, 9))
        groups = [blend_group, ("Angle (deg, z = zero yaw)", [("pitch_deg", "pitch", None, 1.2), ("roll_deg", "roll", None, 1.2),
                                  ("yaw_deg", "yaw (right +)", None, 1.2)] + raw_yaw),
                  ("Accel (g)", [("ax_g", "ax", None, 1.2), ("ay_g", "ay", None, 1.2), ("az_g", "az", None, 1.2)]),
                  ("Gyro (deg/s, bias not removed)",
                   [("gx_dps", "gx", None, 1.2), ("gy_dps", "gy", None, 1.2), ("gz_dps", "gz", None, 1.2)])]
        groups = groups[1:] + groups[:1]                # blend chart last
    lines = []
    board_lines = []
    yaw_ax = axs[2] if compare else axs[0]
    (board_yaw_ln,) = yaw_ax.plot([], [], ls="none", marker="o", ms=3, color="#222222",
                                  label="board yaw= (# live)")
    (board_side_ln,) = axs[3].plot([], [], ls="none", marker="o", ms=3, color="#222222",
                                   label="board side= (# live; the blend only in blend mode)")
    for i, (ax, (ylabel, keys)) in enumerate(zip(axs, groups)):
        for k, lab, col, lw in keys:
            (ln,) = ax.plot([], [], lw=lw, label=lab, color=col)
            lines.append((ln, k))
        if compare and rx.board and i < 2:
            (ln,) = ax.plot([], [], lw=1.2, ls="--", color="#222222", label="board output (C)")
            board_lines.append((ln, ("pitch", "roll")[i]))
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper left", fontsize=8, ncol=5 if compare else 3, framealpha=0.8)
    axs[-1].set_xlabel("board time (s)")

    fig.tight_layout()                                 # before the mouse-view axes (placed by hand)

    # Mouse view (key m, or --view mouse): what the board sends as the mouse, from RTT channel 2. Left: direction of
    # the last 0.1 s of reports as an arrow + words, and still / clutch / stopped. Right: dx and dy over time.
    m_dir = fig.add_axes([0.06, 0.12, 0.38, 0.72])
    m_dir.set_xlim(-1.2, 1.2)
    m_dir.set_ylim(-1.2, 1.2)
    m_dir.set_aspect("equal")
    m_dir.set_xticks([])
    m_dir.set_yticks([])
    m_dir.add_patch(plt.Circle((0, 0), 1.0, fill=False, color="#cccccc"))
    for xy, word in (((1.08, 0), "R"), ((-1.08, 0), "L"), ((0, 1.08), "U"), ((0, -1.08), "D")):
        m_dir.text(*xy, word, ha="center", va="center", color="#999999")
    m_arrow = m_dir.quiver([0], [0], [0], [0], angles="xy", scale_units="xy", scale=1, color="#d63b3b", width=0.025)
    m_word = m_dir.text(0, 1.45, "", ha="center", va="center", fontsize=22, weight="bold")
    m_still = m_dir.text(0, -1.45, "", ha="center", va="center", fontsize=16, weight="bold")
    m_time = fig.add_axes([0.52, 0.12, 0.44, 0.72])
    (m_dx_ln,) = m_time.plot([], [], lw=1.2, color="#257de0", label="dx (+ = right)")
    (m_dy_ln,) = m_time.plot([], [], lw=1.2, color="#f47230", label="-dy (+ = up)")
    (m_st_ln,) = m_time.plot([], [], lw=1.0, color="#2e9e5b", drawstyle="steps-post", label="still (1/0, x10)")
    m_time.set_xlabel("board time (s)")
    m_time.set_ylabel("mouse counts per report (10 ms)")
    m_time.grid(True, alpha=0.3)
    m_time.legend(loc="upper left", fontsize=8)
    mouse_axes = (m_dir, m_time)

    # Sensor view (key a, or --view analog): flex sensors and FSRs, raw ADC.
    a_flex = fig.add_axes([0.08, 0.53, 0.88, 0.37])
    a_fsr = fig.add_axes([0.08, 0.08, 0.88, 0.37], sharex=a_flex)
    a_lines = {}
    flex_cols = ("#257de0", "#f47230", "#2e9e5b", "#7a4fd6")
    flex_mode = getattr(args, "flex", "both")
    a_thr = {}                                         # finger -> (on line, off line), from the board's '# FLEX'
    for i, (k, c) in enumerate(zip(ANALOG_KEYS[:4], flex_cols)):
        if flex_mode in ("raw", "both", "all"):
            (a_lines[k],) = a_flex.plot([], [], lw=0.8 if flex_mode != "raw" else 1.4, color=c,
                                        alpha=0.3 if flex_mode != "raw" else 1.0, label=ANALOG_NAMES[k] + " raw")
        if flex_mode in ("median", "all"):
            (a_lines[k + "_med"],) = a_flex.plot([], [], lw=1.0 if flex_mode == "all" else 1.8, color=c,
                                                 ls="--" if flex_mode == "all" else "-", label=ANALOG_NAMES[k] + " median")
        if flex_mode in ("filtered", "both", "all"):
            (a_lines[k + "_kf"],) = a_flex.plot([], [], lw=1.8, color=c, label=ANALOG_NAMES[k] + " Kalman")
        a_thr[i] = (a_flex.axhline(-999, color=c, ls="--", lw=0.9, alpha=0.8),
                    a_flex.axhline(-999, color=c, ls=":", lw=0.9, alpha=0.8))
    (a_lines["fsr_l"],) = a_fsr.plot([], [], lw=1.4, color="#d63b3b", label=ANALOG_NAMES["fsr_l"])   # one FSR
    for ax in (a_flex, a_fsr):
        ax.set_ylim(-50, 4145)
        ax.grid(True, alpha=0.3)
    bent_state = [False] * 4                           # board-style hysteresis on the filtered value
    a_fsr.axhline(FSR_PRESS, color="#d63b3b", ls="--", lw=0.8, alpha=0.6)
    a_fsr.axhline(FSR_RELEASE, color="#d63b3b", ls=":", lw=0.8, alpha=0.6)
    a_fsr.text(0.995, FSR_PRESS, f" press > {FSR_PRESS}", transform=a_fsr.get_yaxis_transform(), ha="right",
               va="bottom", fontsize=8, color="#d63b3b")
    a_fsr.text(0.995, FSR_RELEASE, f" release < {FSR_RELEASE}", transform=a_fsr.get_yaxis_transform(), ha="right",
               va="top", fontsize=8, color="#d63b3b")
    a_flex.set_ylabel("flex, ADC (0..4095); -- bent / .. straight (key b)" if flex_mode != "raw" else "flex, raw ADC (0..4095)")
    a_fsr.set_ylabel("thumb FSR, raw ADC (0..4095)")
    a_fsr.set_xlabel("board time (s)")
    analog_axes = (a_flex, a_fsr)
    view = {"mode": getattr(args, "view", "angles")}

    def show_view():
        for ax in axs:
            ax.set_visible(view["mode"] == "angles")
        for ax in mouse_axes:
            ax.set_visible(view["mode"] == "mouse")
        for ax in analog_axes:
            ax.set_visible(view["mode"] == "analog")

    show_view()

    def direction_words(sx, sy):
        """'LEFT+UP' etc. from the summed counts (HID: dy > 0 = down)."""
        h = "RIGHT" if sx > 0 else "LEFT" if sx < 0 else ""
        v = "DOWN" if sy > 0 else "UP" if sy < 0 else ""
        return "+".join(w for w in (h, v) if w) or "no movement"

    def update_analog(t):
        with rx.lock:
            data = {k: list(d) for k, d in rx.acols.items()}
        n = min(len(t), *(len(v) for v in data.values()))
        if not n:
            return
        tt = t[-n:]
        cal = getattr(rx.src, "flex_cal", {}) or {}
        for i, (on_ln, off_ln) in a_thr.items():
            c = cal.get(i)
            on_ln.set_ydata([c["on"]] * 2 if c and c.get("enabled") else [-999] * 2)
            off_ln.set_ydata([c["off"]] * 2 if c and c.get("enabled") else [-999] * 2)
        for k, ln in a_lines.items():
            v = data[k][-n:]
            ln.set_data(tt, v)
            base, _, kind = k.partition("_")
            base = k if base == "fsr" else base
            kind = {"med": " median", "kf": " Kalman"}.get(kind, " raw" if base != "fsr_l" else "")
            lab = f"{ANALOG_NAMES[base]}{kind}: {v[-1]}"
            shown = {"raw": "", "median": "_med"}.get(flex_mode, "_kf")      # the bold line: what the board uses
            if base != "fsr_l" and k == base + shown:
                i = ANALOG_KEYS.index(base)
                c = cal.get(i)
                if c is None:
                    lab += " (not calibrated: press b)"
                elif not c.get("enabled"):
                    lab += " OFF"
                else:
                    x = v[-1]
                    if c["below"]:
                        bent_state[i] = (x < c["off"]) if bent_state[i] else (x < c["on"])
                    else:
                        bent_state[i] = (x >= c["off"]) if bent_state[i] else (x > c["on"])
                    lab += " BENT" if bent_state[i] else " straight"
            ln.set_label(lab)
        for ax in analog_axes:
            ax.legend(loc="upper left", fontsize=9, ncol=2, framealpha=0.8)
        a_flex.set_xlim(max(tt[0], tt[-1] - args.window), max(tt[-1], tt[0] + 0.1))

    def update_mouse():
        with rx.lock:
            mt, mdx, mdy, mf = list(rx.mt), list(rx.mdx), list(rx.mdy), list(rx.mflags)
        if not mt:
            m_word.set_text("no mouse data (RTT channel 2)")
            return
        sx, sy = sum(mdx[-10:]), sum(mdy[-10:])        # last 0.1 s
        n = math.hypot(sx, sy)
        k = 1.0 / max(n, 1e-9) * min(1.0, n / 30.0)     # arrow length grows to full at 30 counts / 0.1 s
        m_arrow.set_UVC([sx * k], [-sy * k])
        m_word.set_text(direction_words(sx, sy))
        f = mf[-1]
        if f & tp.OUT_FLAG_STOPPED:
            m_still.set_text("MOUSE STOPPED")
            m_still.set_color("#d63b3b")
        elif f & tp.OUT_FLAG_CLUTCH:
            m_still.set_text("CLUTCH held")
            m_still.set_color("#f2a600")
        elif f & tp.OUT_FLAG_STILL:
            m_still.set_text("still = 1")
            m_still.set_color("#2e9e5b")
        else:
            m_still.set_text("still = 0 (moving)")
            m_still.set_color("#555555")
        m_dx_ln.set_data(mt, mdx)
        m_dy_ln.set_data(mt, [-v for v in mdy])
        m_st_ln.set_data(mt, [10 if (v & tp.OUT_FLAG_STILL) else 0 for v in mf])
        m_time.set_xlim(max(mt[0], mt[-1] - args.window), max(mt[-1], mt[0] + 0.1))
        m_time.relim()
        m_time.autoscale_view(scalex=False)

    fixed = {} if compare else {0: (-90, 90), 1: (-2, 2)}
    title = fig.suptitle("waiting for packets...")

    def update(_):
        if QUIT.is_set():              # Ctrl+C in the terminal: close the window, main() then cleans up
            plt.close(fig)
            return
        with rx.lock:
            t = list(rx.t)
            data = {k: list(d) for k, d in rx.cols.items()}
            bt = list(rx.bt)
            bdata = {k: list(d) for k, d in rx.bcols.items()}
            board_yaw_ln.set_data(list(rx.byt), list(rx.byaw))
            board_side_ln.set_data(list(rx.byt), list(rx.bside))
        status = rx.status()
        mode = getattr(rx.src, "x_mode", None)
        if mode:                                       # side= dots are this source, so say which
            status += f" | board left/right: {mode}" + (f" a={rx.blend.a:.2f}" if mode == "BLEND" else " (side= is not the blend)")
        if rx.board:
            status += f" | board filter {rx.board_method or '(no channel 2 data yet)'}"
        title.set_text(("ERROR: %s" % rx.error) if rx.error else status)
        if view["mode"] == "mouse":
            update_mouse()
            return
        if view["mode"] == "analog":
            with rx.lock:
                ta = list(rx.t)
            update_analog(ta)
            if args.duration and rx.parser.packets and time.time() - rx.t_start > args.duration:
                plt.close(fig)
            return
        for ln, k in board_lines:
            ln.set_data(bt, bdata[k])
        if not t:
            return
        for ln, k in lines:
            ln.set_data(t, data[k])
        for i, ax in enumerate(axs):
            ax.set_xlim(max(t[0], t[-1] - args.window), max(t[-1], t[0] + 0.1))
            if i in fixed and not args.autoscale:
                ax.set_ylim(*fixed[i])
            else:
                ax.relim()
                ax.autoscale_view(scalex=False)
        if args.duration and rx.parser.packets and time.time() - rx.t_start > args.duration:
            plt.close(fig)

    def on_key(ev):
        if ev.key in ("m", "a"):                       # m: mouse view, a: flex/FSR view (again = angle charts)
            want = {"m": "mouse", "a": "analog"}[ev.key]
            view["mode"] = "angles" if view["mode"] == want else want
            show_view()
            fig.canvas.draw_idle()
        if ev.key == "z":
            with rx.lock:
                rx.yaw.zero()
                rx.blend.reset()                       # new neutral pose for the blend, as c on the board

    fig.canvas.mpl_connect("key_press_event", on_key)
    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841 (keep a reference)
    plt.show()


# Ctrl+C: on Windows a KeyboardInterrupt raised inside the plot window's timer only prints a Tk traceback and
# the window stays open. So Ctrl+C just sets this flag; the plot timer / the stats loop see it and stop cleanly.
# A second Ctrl+C quits at once.
QUIT = threading.Event()


def _on_sigint(_sig, _frame):
    if QUIT.is_set():
        print("\nSecond Ctrl+C: quitting now.", flush=True)
        os._exit(130)
    QUIT.set()
    print("\nCtrl+C: stopping (press again to quit at once)...", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--demo", action="store_true", help="fake data, no board needed")
    src.add_argument("--file", help="read packets from a binary file (follows it as it grows)")
    ap.add_argument("--device", default=DEVICE)
    ap.add_argument("--speed", type=int, default=4000, help="SWD speed in kHz (default 4000)")
    ap.add_argument("--serial", type=int, help="J-Link serial number, if more than one is plugged in")
    ap.add_argument("--map", help="linker .map file to take the _SEGGER_RTT address from")
    ap.add_argument("--no-text", action="store_true", help="don't read RTT channel 0 (text)")
    ap.add_argument("--csv", help="save every packet to this CSV file")
    ap.add_argument("--window", type=float, default=5.0, help="seconds shown (default 5)")
    ap.add_argument("--autoscale", action="store_true", help="autoscale angle and accel axes too")
    ap.add_argument("--blend-a", type=float, default=0.85,
                    help="sideways blend chart: roll share a (board default 0.85; the board's '# CURSOR blend' line overrides)")
    ap.add_argument("--blend-fade", type=float, default=2.0, help="sideways blend chart: yaw fade time, s (0 = never)")
    ap.add_argument("--flex", choices=["both", "filtered", "median", "raw", "all"], default="both",
                    help="sensor view: flex as filtered (the board's median of 5 + Kalman), median only, raw, both "
                         "(raw + filtered, default) or all three")
    ap.add_argument("--view", choices=["angles", "mouse", "analog"], default="angles",
                    help="start with the angle charts, the mouse view (key m) or the flex/FSR view (key a)")
    ap.add_argument("--yaw-raw", action="store_true",
                    help="also plot the uncorrected yaw (plain gz sum, no rest correction: it creeps by design)")
    ap.add_argument("--no-plot", action="store_true", help="no window, print stats once a second")
    ap.add_argument("-d", "--duration", type=float, help="stop after this many seconds")
    ap.add_argument("--out-csv", help="also save RTT channel 2 output packets (fw dec13-v1+) to this CSV file")
    ap.add_argument("--text-log", help="save RTT channel 0 text lines (with PC time) to this file")
    ap.add_argument("--method", choices=tp.METHOD_NAMES, help="switch the board's tremor filter first")
    ap.add_argument("--keys", help="RTT keys to send once at the start, e.g. x (memory line) or a (FSR/flex actions)")
    ap.add_argument("--notch", choices=["off", "auto", "on"],
                    help="set the board's tremor notch (Kalman only; presses N until the '# ml' line agrees, ~1-5 s)")
    ap.add_argument("--tremor-test", choices=sorted(TREMOR_TEST_KEYS),
                    help="start the board's tremor attenuation test (6hz ~40 s, sweep ~5.5 min, manual = until n)")
    ap.add_argument("--filter", help="plot raw vs filtered pitch/roll: all, or a list like kf,bw (ma, bw, kf, wflc)")
    ap.add_argument("--board-filter", action="store_true",
                    help="also plot the board's own filtered output from RTT channel 2 (fw dec13-v1+)")
    args = ap.parse_args()
    filters = ()
    if args.filter:
        filters = ("ma", "bw", "kf", "wflc") if args.filter == "all" else tuple(m.strip() for m in args.filter.split(","))
        bad = [m for m in filters if m not in ("ma", "bw", "kf", "wflc")]
        if bad:
            ap.error(f"--filter: unknown {bad}; use ma, bw, kf, wflc or all")
    if args.board_filter and (args.demo or args.file):
        ap.error("--board-filter needs the board (not --demo / --file)")
    if (args.out_csv or args.text_log or args.method or args.tremor_test or args.notch) and (args.demo or args.file):
        ap.error("--out-csv, --text-log, --method and --tremor-test need the board (not --demo / --file)")
    if args.tremor_test and not args.out_csv:
        ap.error("--tremor-test needs --out-csv FILE (the raw vs filtered angles are in it)")
    if args.tremor_test and args.duration is None and TREMOR_TEST_KEYS[args.tremor_test][1]:
        args.duration = TREMOR_TEST_KEYS[args.tremor_test][1]
        print(f"Recording {args.duration:.0f} s (the whole test). Ctrl+C stops early.")

    signal.signal(signal.SIGINT, _on_sigint)
    source = DemoSource() if args.demo else FileSource(args.file) if args.file else JLinkSource(args)
    rx = Receiver(source, args.window, args.csv, args.out_csv, filters, args.board_filter,
                  blend=(args.blend_a, args.blend_fade))
    rx.t_start = time.time()
    if args.method and not args.tremor_test and rx.read_out:
        rx.want_method = tp.METHOD_NAMES.index(args.method)
        rx.method_ok = False
        rx.method_sent = time.time()
    if args.notch:
        rx.want_notch = args.notch
    th = threading.Thread(target=rx.run, daemon=True)
    th.start()
    try:
        if args.no_plot:
            while not rx.stop.is_set() and not QUIT.is_set() and \
                    not (args.duration and time.time() - rx.t_start > args.duration):
                QUIT.wait(1.0)
                print(rx.status(), flush=True)
        else:
            run_plot(rx, args)
    except KeyboardInterrupt:
        pass
    finally:
        rx.stop.set()
        th.join(timeout=5.0)           # let the reader finish its last read before the J-Link and files close
        try:
            source.close()
        except Exception as e:         # never let cleanup hide the summary
            print("Closing the source:", e)
        if rx.csv_file:
            rx.csv_file.close()
        if rx.out_file:
            rx.out_file.close()
            op = rx.out_parser
            print(f"Output packets: {op.packets}, lost {op.lost}, CRC errors {op.crc_errors}")
        if rx.error:
            print("Reader stopped with an error:", rx.error)
        print(rx.summary())
    return 0 if rx.parser.crc_errors == 0 and rx.parser.packets > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
