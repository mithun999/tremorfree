#!/usr/bin/env python3
"""Two-way Bluetooth with the TremorFree glove: PC -> board commands, game events and latency measurement.

The board has a Control characteristic (write) next to IMU Data (notify). Commands, packet layouts: firmware/src/ble_app.h,
firmware/src/tf_packet.h. Works while Windows also uses the glove as its Bluetooth mouse (the PC shares the one link); the board then
does not advertise, so give --address (the "# BLE address" line on RTT at start-up).

Install once:  pip install bleak

    python tools/ble_control.py ping -n 20            round trip + clock offset, 20 pings
    python tools/ble_control.py latency -d 30         mouse latency, board sample -> PC, for 30 s (move the glove!)
                                    --csv lat.csv     ... and save every report
                                    --keep-raw        leave the 42-byte raw stream on (to see what it costs)
    python tools/ble_control.py method bw             tremor filter: none | ma | bw | kf | wflc
    python tools/ble_control.py recal                 gyro calibration (hand still for 2 s)
    python tools/ble_control.py recenter              current hand angle = cursor at rest
    python tools/ble_control.py cursor --dead-zone 3 --full-tilt 30 --speed 1200
    python tools/ble_control.py gains --left 1.4                per-direction speed (1.0 = symmetric; raise the
                                    --right --up --down        direction that is harder to tilt towards)
    python tools/ble_control.py setup                 on connecting: keep the defaults, or recalibrate (gyro +
                                                      your range of movement -> dead zones per direction)
    python tools/ble_control.py source roll           left/right from roll (default), yaw (turn the hand), or blend
                                                      (blend: quick moves from turning + steady push from rolling)
    python tools/ble_control.py blend --fade 2 -a 0.85   blend settings: left/right = a x roll + (1-a) x turn;
                                                      a held turn fades out over --fade s (0 = never)
    python tools/ble_control.py clutch hold           cursor stays still; 'clutch release' makes the pose the new rest
    python tools/ble_control.py rest-follow on        rest pose eases to the hand at rest inside the dead zone (off at start)
    python tools/ble_control.py yaw-recentre on       yaw eases back to 0 at rest inside the dead zone (off at start-up)
    python tools/ble_control.py curve squared         speed curve: linear, pow15 (default), squared, mix
    python tools/ble_control.py notch auto            tremor notch before the Kalman: off, auto (default), on
    python tools/ble_control.py invert-y off         hand up = cursor down (default on: hand up = cursor up)
    python tools/ble_control.py analog on            clicks/scroll/back from FSR + flex (on at start-up since Dec 18)
    python tools/ble_control.py flex-kalman off       flex: median of 5 only (default: median + Kalman)
    python tools/ble_control.py presses two-fsr       old 2 FSR clicks; 'presses pinch' = thumb FSR + bent finger
                                                      (index left, middle right, ring middle, little double click)
    python tools/ble_control.py range -d 10           range calibration only
    python tools/ble_control.py flexcal               flex calibration: 3 s fingers straight, 3 s bent -> each
                                                      finger's own thresholds (results on RTT)
    python tools/ble_control.py zones --left 12 --up 10   dead zone per direction, deg
    python tools/ble_control.py raw off               stop / start the 42-byte sample stream on Bluetooth
    python tools/ble_control.py game-demo             send one of each game event (watch RTT channel 0: "G," lines)
    python tools/ble_control.py bridge                game bridge (tools/game_bridge.py): serves the game on
                                                      http://127.0.0.1:8765, streams flex/FSR to it, its events
                                                      go to the board; --fake = simulated hand, no board
    python tools/ble_control.py --selftest            offline checks (no board)

Game bridge (keep it running while the game runs; details and the game's event codes: tools/game_bridge.py,
game/README.md). From the game, one HTTP POST per event, JSON body:
    {"type": "pop", "t_ms": 12345, "a0": 7, "a1": 640, "a2": 10}
type: click | pop | miss | spawn | start | end | mark (or 1..7). t_ms = game clock in ms (optional, default = the
bridge's clock); seq is added by the bridge unless given. a0..a3 are int16 (meaning per type in firmware/src/ble_app.h:
click a0 button, a1 x, a2 y; pop a0 target id, a1 reaction ms, a2 score; miss a0 target; spawn a0 target, a1 x,
a2 y; start a0 level; end a0 score). Browser: fetch("http://127.0.0.1:8765/event", {method: "POST",
body: JSON.stringify({...})}) works from a page (CORS allowed). Python: ble_control.post_event("pop", a0=7).
Events are written with response, so they are acknowledged and never silently lost; the board logs each one on
RTT channel 0 as  G,ver,type,name,flags,game_seq,game_t_ms,a0,a1,a2,a3,board_seq,board_t_ms  (board_seq = the
IMU sample it arrived at), which lines the game up with the IMU recording.
"""

import argparse
import asyncio
import bisect
import json
import os
import statistics
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tfpacket as tp  # noqa: E402

DEVICE_NAME = "TremorFree"
IMU_DATA_UUID = "6e7f0002-a5c4-4b8e-9c41-3f2d7a1b5c90"
CONTROL_UUID = "6e7f0004-a5c4-4b8e-9c41-3f2d7a1b5c90"

CMD_PING, CMD_SET, CMD_FAST, CMD_METHOD, CMD_RECAL, CMD_RECENTER, CMD_CURSOR, CMD_GAINS, CMD_GAME = (
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x10)
CMD_XSRC, CMD_RANGE, CMD_ZONES, CMD_ANALOG, CMD_INVERTY, CMD_BLEND = 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E
CMD_CURVE, CMD_YAW_RECENTRE, CMD_CLUTCH, CMD_REST_FOLLOW = 0x0F, 0x11, 0x12, 0x13
CMD_FLEXCAL = 0x14
CMD_NOTCH = 0x16              # auto notch: 0 off, 1 auto (default), 2 always on
NOTCH_MODES = {"off": 0, "auto": 1, "on": 2}
# One history packet as the firmware's tf_hist_pack() writes it (tests/test_session_log.c prints it).
HIST_SAMPLE_HEX = ("a55a0800534c010700000700400b1c6bbc2e01000100020105000100e001ffff460002002c01c8002c0144022c01d007"
                   "0c0000000000000000000000000000000000281ddd4c")
CMD_SESSION = 0x15            # session history (firmware/src/session_log.h): 00 send, 01 A5 erase, 02 patient, 03 clock, 04/05
CMD_PRESSMODE = 0x17          # 0 two FSR clicks, 1 pinch keys (default)
PRESSMODES = {"two-fsr": 0, "pinch": 1}
CMD_FLEXKF = 0x18             # flex Kalman after the median: 1 on (default), 0 off
CURVES = {"linear": 0, "pow15": 1, "squared": 2, "mix": 3}
XSRC = {"roll": 0, "yaw": 1, "blend": 2}


def cmd_blend(fade_s=None, roll_share=None):
    """0E fade share: fade in 0.1 s (0 = no fade, 5..100), roll share a in 0.01 (0..100); 0xFF keeps."""
    f = 0xFF if fade_s is None else max(0, min(254, round(fade_s * 10)))
    w = 0xFF if roll_share is None else max(0, min(100, round(roll_share * 100)))
    return bytes([CMD_BLEND, f, w])
KEEP = 0xFF
METHODS = {"none": 0, "ma": 1, "bw": 2, "kf": 3, "wflc": 4}
GAME_VERSION = 1
GAME_TYPES = {"click": 1, "pop": 2, "miss": 3, "spawn": 4, "start": 5, "end": 6, "mark": 7}
BRIDGE_PORT = 8765


def now_ms():
    return time.perf_counter() * 1000.0


# ---------------------------------------------------------------- command bytes (pure, tested offline)
def cmd_ping(ping_id):
    return struct.pack("<BH", CMD_PING, ping_id & 0xFFFF)


def cmd_session_clock(unix_s=None):
    """The board has no calendar clock: the PC tells it the time so saved rounds get a date."""
    return bytes([CMD_SESSION, 0x03]) + struct.pack("<I", int(time.time() if unix_s is None else unix_s) & 0xFFFFFFFF)


def cmd_session_patient(pid):
    return bytes([CMD_SESSION, 0x02]) + struct.pack("<H", int(pid) & 0xFFFF)


def cmd_set(raw=None, mouse_pkts=None, finger_hz=None):
    """finger_hz: finger packets (flex + FSR, type 0x07) per second, 0 = off; older firmware ignores the byte."""
    f = (lambda v: KEEP if v is None else (1 if v else 0))
    out = bytes([CMD_SET, f(raw), f(mouse_pkts)])
    return out if finger_hz is None else out + bytes([max(0, min(50, int(finger_hz)))])


def cmd_method(name):
    return bytes([CMD_METHOD, METHODS[name] if isinstance(name, str) else int(name)])


def cmd_cursor(dead_zone_deg=None, full_tilt_deg=None, max_speed=None):
    f = (lambda v, k: 0xFFFF if v is None else max(0, min(0xFFFE, int(round(v * k)))))
    return struct.pack("<BHHH", CMD_CURSOR, f(dead_zone_deg, 100), f(full_tilt_deg, 100), f(max_speed, 1))


def cmd_gains(left=None, right=None, up=None, down=None):
    """Per-direction cursor gain (1.0 = symmetric), None = leave as it is."""
    f = (lambda v: 0xFFFF if v is None else max(0, min(0xFFFE, int(round(v * 100)))))
    return struct.pack("<BHHHH", CMD_GAINS, f(left), f(right), f(up), f(down))


def cmd_zones(left=None, right=None, up=None, down=None):
    """Per-direction dead zone in deg, None = leave as it is."""
    f = (lambda v: 0xFFFF if v is None else max(0, min(0xFFFE, int(round(v * 100)))))
    return struct.pack("<BHHHH", CMD_ZONES, f(left), f(right), f(up), f(down))


def cmd_game(evt_type, seq, t_ms, a0=0, a1=0, a2=0, a3=0, flags=0):
    t = GAME_TYPES[evt_type] if isinstance(evt_type, str) else int(evt_type)
    clamp = (lambda v: max(-32768, min(32767, int(v))))
    return struct.pack("<BBBBHIhhhh", CMD_GAME, GAME_VERSION, t, flags & 0xFF, seq & 0xFFFF,
                       int(t_ms) & 0xFFFFFFFF, clamp(a0), clamp(a1), clamp(a2), clamp(a3))


# ---------------------------------------------------------------- latency from pings + mouse packets
class Latency:
    """Board -> PC latency of the mouse reports.

    Each pong gives the round trip and the board-PC clock offset, NTP style (T1 PC send, T2 board receive,
    T3 board send, T4 PC receive): offset = ((T2 - T1) + (T3 - T4)) / 2, error at most +-(round trip)/2.
    Only the pongs with the shortest round trips (within WINDOW_S of each report) are used, which also follows
    the slow drift between the two clocks. Latency of a report = PC arrival - board sample time (t_ms of its
    OLDEST sample) converted to PC time: sample -> filter/cursor -> DA14531 -> radio -> PC Bluetooth -> Python.
    """
    WINDOW_S = 5.0

    def __init__(self):
        self.pongs = []          # (pc_mid_ms, offset_ms, rtt_ms)
        self.reports = []        # (pc_arrival_ms, MousePacket)
        self.sent = {}           # ping_id -> T1
        self.last_pong = None

    def ping_sent(self, ping_id, t1):
        self.sent[ping_id & 0xFFFF] = t1

    def pong(self, p, t4):
        t1 = self.sent.pop(p.ping_id, None)
        if t1 is None:
            return None
        t2 = float(p.t_rx_ms)
        t3 = t2 + p.hold_ms
        rtt = (t4 - t1) - (t3 - t2)
        offset = ((t2 - t1) + (t3 - t4)) / 2.0     # board clock - PC clock, ms
        self.pongs.append(((t1 + t4) / 2.0, offset, rtt))
        self.last_pong = p
        return rtt, offset

    def mouse(self, p, arrival):
        self.reports.append((arrival, p))

    def _offset_at(self, t_pc):
        """Offset from the best pong (shortest round trip) within WINDOW_S of t_pc; None if none."""
        if not self.pongs:
            return None, None
        mids = [m for m, _, _ in self.pongs]
        lo = bisect.bisect_left(mids, t_pc - self.WINDOW_S * 1000)
        hi = bisect.bisect_right(mids, t_pc + self.WINDOW_S * 1000)
        cand = self.pongs[lo:hi] or [min(self.pongs, key=lambda x: abs(x[0] - t_pc))]
        _, off, rtt = min(cand, key=lambda x: x[2])
        return off, rtt

    def rows(self):
        out = []
        for arrival, p in self.reports:
            off, rtt = self._offset_at(arrival)
            lat = None if off is None else arrival - (p.t_ms - off)
            out.append((arrival, p, lat, rtt))
        return out

    def summary(self):
        lines = []
        if self.pongs:
            rtts = sorted(r for _, _, r in self.pongs)
            lines.append(f"Round trip (PC -> board -> PC, {len(rtts)} pings): min {rtts[0]:.1f}  "
                         f"median {statistics.median(rtts):.1f}  max {rtts[-1]:.1f} ms")
        if self.last_pong is not None:
            lp = self.last_pong
            lines.append(f"Connection interval {lp.conn_intv} x 1.25 = {lp.conn_intv * 1.25:.2f} ms, MTU {lp.mtu}, "
                         f"board: Bluetooth mouse {'ON' if lp.flags & tp.PONG_FLAG_HID else 'off'}, "
                         f"raw stream {'on' if lp.flags & tp.PONG_FLAG_RAW else 'OFF'}")
        rows = [r for r in self.rows() if r[2] is not None]
        if rows:
            lat = sorted(r[2] for r in rows)
            board = sorted(r[1].board_ms for r in rows)
            err = min(r for _, _, r in self.pongs) / 2.0

            def pct(v, q):
                return v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))]
            lines.append(f"Mouse latency, board sample -> PC ({len(lat)} reports): median {statistics.median(lat):.1f}  "
                         f"p95 {pct(lat, 0.95):.1f}  p99 {pct(lat, 0.99):.1f}  max {lat[-1]:.1f} ms  "
                         f"(clock offset uncertainty +-{err:.1f} ms)")
            lines.append(f"  of which on the board (sample -> handed to the DA14531): median {statistics.median(board):.0f}  "
                         f"max {board[-1]} ms")
            merged = sum(1 for r in rows if r[1].span_ms > 0)
            lines.append(f"  reports carrying more than one sample (Bluetooth was busy): {merged} "
                         f"({100.0 * merged / len(rows):.1f} %)")
            lines.append("  Add the tremor filter delay (docs/dec13-tremor-filters.md) and the PC's own mouse "
                         "handling (~1 frame) for the full end-to-end figure.")
        elif self.reports:
            lines.append(f"{len(self.reports)} mouse reports but no pong yet: no clock offset, no latency.")
        else:
            lines.append("No mouse reports: move the glove (tilt past the dead zone) while this runs.")
        return "\n".join(lines)

    def write_csv(self, path):
        import csv
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["pc_ms", "seq", "t_ms", "span_ms", "board_ms", "buttons", "dx", "dy", "wheel", "conn_intv",
                        "flags", "latency_ms", "pong_rtt_ms"])
            for arrival, p, lat, rtt in self.rows():
                w.writerow([f"{arrival:.2f}", p.seq, p.t_ms, p.span_ms, p.board_ms, p.buttons, p.dx, p.dy, p.wheel,
                            p.conn_intv, p.flags, "" if lat is None else f"{lat:.2f}",
                            "" if rtt is None else f"{rtt:.2f}"])


# ---------------------------------------------------------------- the Bluetooth link
class GloveLink:
    """One bleak connection: IMU Data notifications in, Control writes out. Use inside asyncio.

        async with GloveLink() as g:
            await g.set_streams(raw=False, mouse_pkts=True)
            ...
    on_mouse(MousePacket, pc_ms) / on_sample(ImuPacket, pc_ms) / on_finger(FingerPacket, pc_ms) are called for each
    packet. Finger packets (flex + FSR at a set rate, priority over raw samples) come only after
    set_streams(finger_hz=...); FingerPacket has the same flex1..4 / fsr_l / fsr_r / flags fields as ImuPacket.
    """

    def __init__(self, address=None, on_mouse=None, on_sample=None, quiet=False, on_finger=None):
        self.address = address
        self.on_mouse = on_mouse
        self.on_sample = on_sample
        self.on_finger = on_finger
        self.finger_count = self.finger_lost = 0
        self._last_finger_seq = None
        self.history = []                       # HistoryRecord, after read_history()
        self.history_done = asyncio.Event()
        self.quiet = quiet
        self.latency = Latency()
        self.gone = asyncio.Event()
        self.client = None
        self._ping_id = 0
        self._game_seq = 0
        self._lock = asyncio.Lock()
        self.mouse_count = self.sample_count = 0
        self.mouse_lost = 0
        self._last_mouse_seq = None

    def log(self, s):
        if not self.quiet:
            print(s, flush=True)

    async def __aenter__(self):
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            sys.exit("bleak is missing. Run:  pip install bleak")
        target = self.address
        if not target:
            self.log(f'Looking for "{DEVICE_NAME}" (up to 15 s) ...')
            target = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=15.0)
            if target is None:
                sys.exit("Not found. Is LED2 blinking slowly (advertising)? If Windows already uses the glove as a "
                         "mouse it stops advertising: pass --address with the '# BLE address' the board prints on "
                         "RTT at start-up.")
        if sys.platform == "win32" and isinstance(target, str):
            # Windows: a BleakClient made from an address string scans first, and a glove that Windows already
            # uses as a mouse doesn't advertise ("Device ... was not found"). A BLEDevice skips the scan and opens
            # the paired device by address. details.adv.bluetooth_address is what bleak < 1.0 reads; newer bleak
            # reads .address.
            from types import SimpleNamespace
            from bleak.backends.device import BLEDevice
            addr_int = int(target.replace(":", "").replace("-", ""), 16)
            target = BLEDevice(target, DEVICE_NAME,
                               details=SimpleNamespace(adv=SimpleNamespace(bluetooth_address=addr_int)))
        self.client = BleakClient(target, disconnected_callback=lambda _c: self.gone.set())
        try:
            await self.client.connect()
        except Exception as e:
            hint = ""
            if sys.platform.startswith("linux"):
                hint = ("\nLinux: bleak scans even with --address, and a board that Linux is already connected to "
                        "does not advertise. Run  bluetoothctl disconnect <address>  just before this command.")
            elif sys.platform == "win32":
                hint = ("\nWindows: check the address against the RTT '# BLE address' line. Fallback: turn Bluetooth "
                        "off and on in Windows settings and run this again at once WITHOUT --address.")
            sys.exit(f"Could not connect: {e}{hint}")
        self.log(f"Connected, MTU {self.client.mtu_size}.")
        await self.client.start_notify(IMU_DATA_UUID, self._on_notify)
        try:
            await self.write(cmd_session_clock())   # dates for the session history (older firmware ignores it)
        except Exception:
            pass
        return self

    async def __aexit__(self, *exc):
        try:
            if self.client is not None and self.client.is_connected:
                await self.write(cmd_set(raw=True, mouse_pkts=False, finger_hz=0))   # leave the defaults behind
                await self.client.disconnect()
        except Exception:
            pass

    def _on_notify(self, _c, data):
        t = now_ms()
        for p in tp.split_notification(bytes(data)):
            if isinstance(p, tp.MousePacket):
                if self._last_mouse_seq is not None:
                    gap = (p.seq - self._last_mouse_seq - 1) & 0xFFFF
                    if gap < 0x8000:
                        self.mouse_lost += gap
                self._last_mouse_seq = p.seq
                self.mouse_count += 1
                self.latency.mouse(p, t)
                if self.on_mouse:
                    self.on_mouse(p, t)
            elif isinstance(p, tp.PongPacket):
                self.latency.pong(p, t)
            elif isinstance(p, tp.HistoryRecord):
                self.history.append(p)
                if p.left == 0:
                    self.history_done.set()
            elif isinstance(p, tp.FingerPacket):
                if self._last_finger_seq is not None:
                    gap = (p.seq - self._last_finger_seq - 1) & 0xFFFF
                    if gap < 0x8000:
                        self.finger_lost += gap
                self._last_finger_seq = p.seq
                self.finger_count += 1
                if self.on_finger:
                    self.on_finger(p, t)
            elif isinstance(p, tp.ImuPacket):
                self.sample_count += 1
                if self.on_sample:
                    self.on_sample(p, t)

    async def write(self, payload, response=True):
        async with self._lock:
            await self.client.write_gatt_char(CONTROL_UUID, payload, response=response)

    async def set_streams(self, raw=None, mouse_pkts=None, finger_hz=None):
        await self.write(cmd_set(raw, mouse_pkts, finger_hz))

    async def ping(self):
        self._ping_id = (self._ping_id + 1) & 0xFFFF
        pid = self._ping_id
        async with self._lock:
            self.latency.ping_sent(pid, now_ms())
            await self.client.write_gatt_char(CONTROL_UUID, cmd_ping(pid), response=False)

    async def ping_loop(self, period_s=0.2):
        while not self.gone.is_set():
            try:
                await self.ping()
            except Exception as e:                         # a failed write must not end the run
                self.log(f"# ping failed: {e}")
            await asyncio.sleep(period_s)

    async def game_event(self, evt_type, t_ms=None, a0=0, a1=0, a2=0, a3=0, seq=None, flags=0):
        if seq is None:
            seq = self._game_seq
            self._game_seq = (self._game_seq + 1) & 0xFFFF
        if t_ms is None:
            t_ms = now_ms()
        await self.write(cmd_game(evt_type, seq, t_ms, a0, a1, a2, a3, flags))
        return seq


# ---------------------------------------------------------------- game bridge (HTTP on localhost)
def post_event(evt_type, t_ms=None, a0=0, a1=0, a2=0, a3=0, port=BRIDGE_PORT, timeout=0.5):
    """For a Python game: hand one event to a running `ble_control.py bridge`. Returns True if accepted."""
    import urllib.request
    body = {"type": evt_type, "a0": a0, "a1": a1, "a2": a2, "a3": a3}
    if t_ms is not None:
        body["t_ms"] = t_ms
    req = urllib.request.Request(f"http://127.0.0.1:{port}/event", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status == 200
    except Exception:
        return False


def parse_event(obj):
    """JSON dict from the game -> keyword arguments for GloveLink.game_event (raises ValueError if bad)."""
    t = obj.get("type")
    if isinstance(t, str):
        if t not in GAME_TYPES:
            raise ValueError(f"unknown type {t!r}; use one of {', '.join(GAME_TYPES)}")
    elif not isinstance(t, int) or not 1 <= t <= 255:
        raise ValueError("type must be a name or 1..255")
    kw = {"evt_type": t}
    for k in ("a0", "a1", "a2", "a3", "seq", "flags"):
        if k in obj and obj[k] is not None:
            kw[k] = int(obj[k])
    if obj.get("t_ms") is not None:
        kw["t_ms"] = float(obj["t_ms"])
    return kw


async def run_bridge(args):
    """Game bridge: HTTP on 127.0.0.1 (the game, flex/FSR stream, events and commands). See tools/game_bridge.py."""
    import game_bridge
    await game_bridge.run(args)


async def run_command_obj(g, obj):
    """{"cmd": "method", "value": "bw"} / {"cmd": "recal"} / {"cmd": "recenter"} / {"cmd": "raw", "value": false}."""
    c = obj.get("cmd")
    if c == "method":
        await g.write(cmd_method(obj["value"]))
    elif c == "recal":
        await g.write(bytes([CMD_RECAL]))
    elif c == "recenter":
        await g.write(bytes([CMD_RECENTER]))
    elif c == "raw":
        await g.set_streams(raw=bool(obj["value"]))
    elif c == "invert-y":
        await g.write(bytes([CMD_INVERTY, 1 if obj["value"] == "on" else 0]))
    elif c == "analog":
        await g.write(bytes([CMD_ANALOG, 1 if obj["value"] == "on" else 0]))
    elif c == "flex-kalman":
        await g.write(bytes([CMD_FLEXKF, 1 if obj["value"] == "on" else 0]))
    elif c == "presses":
        await g.write(bytes([CMD_PRESSMODE, PRESSMODES.get(obj["value"], 1)]))
    elif c == "source":
        await g.write(bytes([CMD_XSRC, XSRC.get(obj["value"], 1)]))
    elif c == "clutch":
        await g.write(bytes([CMD_CLUTCH, 1 if obj["value"] == "hold" else 0]))
    elif c == "rest-follow":
        await g.write(bytes([CMD_REST_FOLLOW, 1 if obj["value"] == "on" else 0]))
    elif c == "yaw-recentre":
        await g.write(bytes([CMD_YAW_RECENTRE, 1 if obj["value"] == "on" else 0]))
    elif c == "curve":
        await g.write(bytes([CMD_CURVE, CURVES.get(obj["value"], 1)]))
    elif c == "notch":
        await g.write(bytes([CMD_NOTCH, NOTCH_MODES.get(obj["value"], 1)]))
    elif c == "blend":
        await g.write(cmd_blend(obj.get("fade"), obj.get("a")))
    elif c == "range":
        await g.write(bytes([CMD_RANGE, int(obj.get("seconds", 14))]))
    elif c == "gains":
        await g.write(cmd_gains(obj.get("left"), obj.get("right"), obj.get("up"), obj.get("down")))
    elif c == "cursor":
        await g.write(cmd_cursor(obj.get("dead_zone"), obj.get("full_tilt"), obj.get("speed")))
    else:
        raise ValueError(f"unknown cmd {c!r}")


# ---------------------------------------------------------------- CLI actions
async def run_latency(args):
    async with GloveLink(args.address) as g:
        await g.set_streams(raw=args.keep_raw, mouse_pkts=True, finger_hz=args.fingers)
        await g.write(bytes([CMD_FAST]))
        if args.fingers:
            print(f"Finger packets on at {args.fingers}/s: mouse latency with the game's finger stream sharing the link.")
        print(f"Measuring for {args.seconds:.0f} s: move the glove (tilt past the dead zone). Ctrl+C stops early.")
        pinger = asyncio.create_task(g.ping_loop(0.2))
        t0 = time.monotonic()
        last = t0
        try:
            while not g.gone.is_set() and time.monotonic() - t0 < args.seconds:
                await asyncio.sleep(0.25)
                if time.monotonic() - last >= 1.0:
                    last = time.monotonic()
                    rows = [r for r in g.latency.rows()[-100:] if r[2] is not None]
                    med = f"{statistics.median(r[2] for r in rows):5.1f} ms" if rows else "  -  "
                    lp = g.latency.last_pong
                    fing = f" fingers={g.finger_count} lost={g.finger_lost}" if args.fingers else ""
                    print(f"reports={g.mouse_count} lost={g.mouse_lost} latency(last 100) median={med} "
                          f"interval={'?' if lp is None else f'{lp.conn_intv * 1.25:.2f} ms'}{fing}", flush=True)
        except asyncio.CancelledError:
            pass
        finally:
            pinger.cancel()
        print()
        print(g.latency.summary())
        if args.fingers:
            dur = max(time.monotonic() - t0, 1e-3)
            print(f"finger packets: {g.finger_count} in {dur:.0f} s = {g.finger_count / dur:.1f}/s "
                  f"(asked {args.fingers}/s), lost {g.finger_lost}")
        if args.csv:
            g.latency.write_csv(args.csv)
            print(f"Saved {args.csv}")


async def run_simple(args):
    async with GloveLink(args.address, quiet=args.action == "ping" and args.quiet) as g:
        a = args.action
        if a == "ping":
            for _ in range(args.count):
                await g.ping()
                await asyncio.sleep(0.1)
            await asyncio.sleep(0.3)
            for _, off, rtt in g.latency.pongs:
                print(f"rtt {rtt:6.1f} ms   offset {off:12.1f} ms")
            print(g.latency.summary().splitlines()[0] if g.latency.pongs else
                  "No pongs: is the board running firmware with the Control characteristic (fw dec11-ble or newer)?")
            if g.latency.last_pong:
                print(g.latency.summary().splitlines()[1])
        elif a == "method":
            await g.write(cmd_method(args.value))
            print(f"filter -> {args.value}")
        elif a == "recal":
            await g.write(bytes([CMD_RECAL]))
            print("recalibrating: keep the hand still for 2 s")
        elif a == "recenter":
            await g.write(bytes([CMD_RECENTER]))
            print("cursor recentred")
        elif a == "cursor":
            await g.write(cmd_cursor(args.dead_zone, args.full_tilt, args.speed))
            print("cursor settings sent (see the RTT log)")
        elif a == "gains":
            await g.write(cmd_gains(args.left, args.right, args.up, args.down))
            print("gains sent (the board prints '# CURSOR gain ...' on RTT)")
        elif a == "invert-y":
            await g.write(bytes([CMD_INVERTY, 1 if args.value == "on" else 0]))
        elif a == "analog":
            await g.write(bytes([CMD_ANALOG, 1 if args.value == "on" else 0]))
        elif a == "flex-kalman":
            await g.write(bytes([CMD_FLEXKF, 1 if args.value == "on" else 0]))
            print(f"flex Kalman {args.value} (the board prints '# CURSOR flex filter ...' on RTT)")
        elif a == "presses":
            await g.write(bytes([CMD_PRESSMODE, PRESSMODES[args.value]]))
            print(f"presses now {args.value} (the board prints '# CURSOR presses ...' on RTT)")
        elif a == "source":
            await g.write(bytes([CMD_XSRC, XSRC[args.value]]))
            print(f"left/right now from {args.value}; hold the hand at rest for a moment (recentring)")
        elif a == "clutch":
            await g.write(bytes([CMD_CLUTCH, 1 if args.value == "hold" else 0]))
            print("clutch held: cursor still" if args.value == "hold" else "clutch released: this pose is the new rest")
        elif a == "rest-follow":
            await g.write(bytes([CMD_REST_FOLLOW, 1 if args.value == "on" else 0]))
            print(f"rest follow {args.value}")
        elif a == "yaw-recentre":
            await g.write(bytes([CMD_YAW_RECENTRE, 1 if args.value == "on" else 0]))
            print(f"yaw recentre at rest {args.value}")
        elif a == "curve":
            await g.write(bytes([CMD_CURVE, CURVES[args.value]]))
            print(f"speed curve now {args.value}")
        elif a == "notch":
            await g.write(bytes([CMD_NOTCH, NOTCH_MODES[args.value]]))
            print(f"tremor notch {args.value} (the board prints '# NOTCH mode=...' on RTT; Kalman method only)")
        elif a == "blend":
            await g.write(cmd_blend(args.fade, args.a))
            print("blend settings sent (the board prints '# CURSOR blend ...' on RTT)")
        elif a == "range":
            await g.write(bytes([CMD_RANGE, int(args.seconds)]))
            await range_prompts(args.seconds)
        elif a == "flexcal":
            await g.write(bytes([CMD_FLEXCAL]))
            await flexcal_prompts()
        elif a == "zones":
            await g.write(cmd_zones(args.left, args.right, args.up, args.down))
            print("dead zones sent (the board prints '# CURSOR L/R/U/D ...' on RTT)")
        elif a == "setup":
            await run_setup(g, args)
        elif a == "raw":
            await g.set_streams(raw=(args.value == "on"))
            print(f"raw stream {args.value} (until the next connection)")
        elif a == "history":
            await run_history(g, args)
        elif a == "session":
            if args.what == "patient":
                await g.write(cmd_session_patient(args.value))
                print(f"patient id {args.value} for the next rounds (until the board restarts)")
            elif args.what == "start":
                await g.write(bytes([CMD_SESSION, 0x04, int(args.value or 0) & 0xFF]))
                print("round started without the game: 'session end' saves it")
            elif args.what == "end":
                await g.write(bytes([CMD_SESSION, 0x05]))
                print("round ended: the board prints '# round N saved' on RTT")
            elif args.what == "erase":
                if args.value != "yes":
                    sys.exit("This deletes every saved round on the glove. Run:  session erase yes")
                await g.write(bytes([CMD_SESSION, 0x01, 0xA5]))
                print("history erased (round numbers keep counting up)")
        elif a == "fingers":
            await g.set_streams(raw=False, finger_hz=args.hz)
            print(f"finger packets at {args.hz}/s, raw stream off, for {args.seconds:.0f} s (Ctrl+C stops):")
            t0 = time.monotonic()
            while not g.gone.is_set() and time.monotonic() - t0 < args.seconds:
                n0, l0 = g.finger_count, g.finger_lost
                await asyncio.sleep(1.0)
                print(f"  fingers {g.finger_count - n0}/s (lost {g.finger_lost - l0}), mouse reports {g.mouse_count}",
                      flush=True)
            if g.finger_count == 0:
                print("No finger packets: the board's firmware is older than ble-finger-priority.")
        elif a == "game-demo":
            for name in GAME_TYPES:
                seq = await g.game_event(name, a0=1, a1=2, a2=3)
                print(f"sent {name} seq={seq}")
                await asyncio.sleep(0.1)


async def run_history(g, args):
    import progress
    if g.client is not None and getattr(g.client, "mtu_size", 247) < tp.HIST_LEN + 3:
        print(f"Warning: MTU {g.client.mtu_size} is below {tp.HIST_LEN + 3}: the board can't send history packets.")
    g.history.clear()
    g.history_done.clear()
    await g.write(bytes([CMD_SESSION, 0x00]))
    while True:                                 # done at the last record, or 3 s without a new one
        n = len(g.history)
        try:
            await asyncio.wait_for(g.history_done.wait(), 3.0)
            break
        except asyncio.TimeoutError:
            if len(g.history) == n:
                break
    if not g.history:
        print("No rounds received: none stored yet, or the firmware has no session history (needs branch "
              "session-history).")
        return
    rows = progress.to_rows(g.history)
    print(progress.report(rows))
    if args.csv:
        progress.write_csv(args.csv, g.history)
        print(f"Saved {args.csv}")
    if args.html:
        progress.write_html(args.html, rows)
        print(f"Saved {args.html}")


async def flexcal_prompts():
    """Same timing as the board: 3 s straight, 3 s bent (a loose fist, FSRs not pressed)."""
    print("Flex calibration: the cursor stays still and nothing clicks meanwhile.")
    for what in ("fingers STRAIGHT", "fingers BENT (loose fist, don't press the FSRs)"):
        for left in range(3, 0, -1):
            print(f"\r  -> {what} ... {left} s ", end="", flush=True)
            await asyncio.sleep(1.0)
        print()
    await asyncio.sleep(0.3)
    print("Done. The board prints each finger's '# FLEX' result on RTT.")


async def range_prompts(seconds):
    """Same timing as the board (which also prints a countdown on RTT): 2 s at rest, then each direction."""
    steps = ["LEFT", "RIGHT", "UP", "DOWN"]
    per = max(1.0, (seconds - 2) / len(steps))
    print(f"Range calibration: move to each direction when asked, only as far as is COMFORTABLE, hold 1 s, "
          "then back to rest.")
    print("  get ready: hand at rest...", flush=True)
    await asyncio.sleep(2.0)
    for st in steps:
        for left in range(int(round(per)), 0, -1):
            print(f"\r  -> {st:5s} now ... {left} s ", end="", flush=True)
            await asyncio.sleep(per / round(per))
        print()
    await asyncio.sleep(0.5)
    print("Done. The board prints '# RANGE done' and the new dead zones on RTT.")


async def run_setup(g, args):
    """Choice on connecting: keep the defaults or recalibrate (gyro, then the person's range of movement)."""
    loop = asyncio.get_running_loop()
    ans = (await loop.run_in_executor(None, input, "Connected. Keep the default settings [Enter] or recalibrate "
                                      "for this person [r]? ")).strip().lower()
    if ans != "r":
        print("Keeping the defaults (dead zone 15 deg, up 12 deg).")
        return
    print("1/2 Gyro: rest the hand on the table or your lap for about 4 s. Small tremor is fine.")
    await g.write(bytes([CMD_RECAL]))
    await asyncio.sleep(5.0)
    print("    then keep it at rest a moment longer (the rest pose is being taken)...")
    await asyncio.sleep(1.0)
    print("2/2 Range of movement.")
    await g.write(bytes([CMD_RANGE, int(args.seconds)]))
    await range_prompts(args.seconds)


def selftest():
    assert cmd_ping(0x1234) == b"\x01\x34\x12"
    assert cmd_set(False, True) == b"\x02\x00\x01" and cmd_set() == b"\x02\xff\xff"
    assert cmd_method("kf") == b"\x04\x03"
    assert cmd_cursor(3.0, None, 1200) == b"\x07\x2c\x01\xff\xff\xb0\x04"
    assert cmd_gains(left=1.4) == b"\x08\x8c\x00\xff\xff\xff\xff\xff\xff"
    assert cmd_zones(up=10) == b"\x0b\xff\xff\xff\xff\xe8\x03\xff\xff"
    assert CURVES["squared"] == 2 and CMD_CURVE == 0x0F and CMD_YAW_RECENTRE == 0x11 and CMD_CLUTCH == 0x12 and CMD_REST_FOLLOW == 0x13
    assert CMD_FLEXCAL == 0x14 and CMD_PRESSMODE == 0x17 and PRESSMODES["pinch"] == 1 and CMD_FLEXKF == 0x18
    assert cmd_blend(2.0, 0.85) == b"\x0e\x14\x55" and cmd_blend(fade_s=0) == b"\x0e\x00\xff"
    g = cmd_game("pop", 5, 123456, a0=7, a1=-2)
    assert len(g) == 18 and g[:4] == b"\x10\x01\x02\x00" and struct.unpack_from("<HIhh", g, 4) == (5, 123456, 7, -2)
    assert parse_event({"type": "click", "a0": 1, "t_ms": 5}) == {"evt_type": "click", "a0": 1, "t_ms": 5.0}
    try:
        parse_event({"type": "nope"})
        raise AssertionError("bad type accepted")
    except ValueError:
        pass
    # Latency: board clock = PC clock + 1000 ms, 4 ms each way, reports 12 ms after their sample.
    lat = Latency()
    for i in range(10):
        t1 = 100.0 * i
        lat.ping_sent(i, t1)
        pong = tp.PongPacket(0, i, int(t1 + 4 + 1000), 1, 6, 247, 0)
        rtt, off = lat.pong(pong, t1 + 4 + 1 + 4)
        assert abs(rtt - 8) < 1e-6 and abs(off - 1000) < 1e-6, (rtt, off)
        sample_board = int(t1 + 1000 + 50)
        lat.mouse(tp.MousePacket(1, i, sample_board, 0, 3, 0, 1, 0, 0, 6), (sample_board - 1000) + 12.0)
    lats = [r[2] for r in lat.rows()]
    assert all(abs(x - 12.0) < 1e-6 for x in lats), lats
    assert "median 12.0" in lat.summary(), lat.summary()
    assert cmd_session_clock(0x01020304) == bytes([CMD_SESSION, 3, 4, 3, 2, 1])
    assert cmd_session_patient(258) == bytes([CMD_SESSION, 2, 2, 1])
    hist = bytes.fromhex(HIST_SAMPLE_HEX)
    g = GloveLink(quiet=True)
    g._on_notify(None, hist + hist[:30])         # one whole record + a cut one (skipped)
    assert len(g.history) == 1 and g.history[0].popped == 5 and g.history_done.is_set()
    print("selftest OK: command bytes, game event layout, JSON parsing, NTP offset and latency maths")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--address", help="Bluetooth address of the board (skips the scan)")
    ap.add_argument("-q", "--quiet", action="store_true")
    sub = ap.add_subparsers(dest="action")
    p = sub.add_parser("ping")
    p.add_argument("-n", "--count", type=int, default=20)
    p = sub.add_parser("latency")
    p.add_argument("-d", "--seconds", type=float, default=30)
    p.add_argument("--csv")
    p.add_argument("--keep-raw", action="store_true", help="leave the raw 42-byte stream on")
    p.add_argument("--fingers", type=int, default=0, metavar="HZ",
                   help="also turn finger packets (flex + FSR) on at HZ/s, to check they don't slow the mouse")
    p = sub.add_parser("method")
    p.add_argument("value", choices=list(METHODS))
    sub.add_parser("recal")
    sub.add_parser("recenter")
    p = sub.add_parser("cursor")
    p.add_argument("--dead-zone", type=float, help="deg")
    p.add_argument("--full-tilt", type=float, help="deg beyond the dead zone for full speed")
    p.add_argument("--speed", type=float, help="max speed, counts/s")
    p = sub.add_parser("gains")
    for d in ("left", "right", "up", "down"):
        p.add_argument(f"--{d}", type=float, help=f"gain when the cursor moves {d} (1.0 = default)")
    p = sub.add_parser("invert-y")
    p.add_argument("value", choices=["on", "off"])
    p = sub.add_parser("analog")
    p.add_argument("value", choices=["on", "off"])
    p = sub.add_parser("flex-kalman")
    p.add_argument("value", choices=["on", "off"])
    p = sub.add_parser("presses")
    p.add_argument("value", choices=list(PRESSMODES))
    p = sub.add_parser("source")
    p.add_argument("value", choices=["roll", "yaw", "blend"])
    p = sub.add_parser("clutch")
    p.add_argument("value", choices=["hold", "release"])
    p = sub.add_parser("rest-follow")
    p.add_argument("value", choices=["on", "off"])
    p = sub.add_parser("yaw-recentre")
    p.add_argument("value", choices=["on", "off"])
    p = sub.add_parser("curve")
    p.add_argument("value", choices=list(CURVES))
    p = sub.add_parser("notch", help="tremor notch before the Kalman: off, auto (switches on with tremor), on")
    p.add_argument("value", choices=list(NOTCH_MODES))
    p = sub.add_parser("blend")
    p.add_argument("--fade", type=float, help="s for a held turn to fade out (0 = never, 0.5..10)")
    p.add_argument("-a", "--a", type=float, help="roll share a: left/right = a x roll + (1 - a) x turn (0..1, default 0.85)")
    p = sub.add_parser("range")
    p.add_argument("-d", "--seconds", type=int, default=10)
    sub.add_parser("flexcal")
    p = sub.add_parser("setup")
    p.add_argument("-d", "--seconds", type=int, default=14, help="range calibration length (2 s rest + 4 directions)")
    p = sub.add_parser("zones")
    for d in ("left", "right", "up", "down"):
        p.add_argument(f"--{d}", type=float, help=f"dead zone towards {d}, deg")
    p = sub.add_parser("raw")
    p.add_argument("value", choices=["on", "off"])
    p = sub.add_parser("history", help="read the session history saved on the glove: table, trend, CSV, HTML page")
    p.add_argument("--csv", help="save the rounds here (tools/progress.py reads it again)")
    p.add_argument("--html", help="save a progress page here (open it in a browser)")
    p = sub.add_parser("session", help="session history: patient ID / start / end a round without the game / erase")
    p.add_argument("what", choices=["patient", "start", "end", "erase"])
    p.add_argument("value", nargs="?", help="patient: id number; start: level; erase: yes")
    p = sub.add_parser("fingers", help="finger packets (flex + FSR) at HZ/s with priority over raw samples; prints the rate")
    p.add_argument("hz", type=int, nargs="?", default=25)
    p.add_argument("-d", "--seconds", type=float, default=30)
    sub.add_parser("game-demo")
    p = sub.add_parser("bridge", help="game bridge: serves game/balloon-reach.html, streams flex/FSR, sends events")
    p.add_argument("--port", type=int, default=BRIDGE_PORT)
    p.add_argument("--ping", action="store_true", help="also ping once a second (keeps a clock offset)")
    p.add_argument("--fingers", type=int, default=25, metavar="HZ",
                   help="flex + FSR as finger packets at HZ/s with priority after the mouse (default 25; 0 = the "
                        "raw stream, as before; falls back to it by itself on older firmware)")
    p.add_argument("--analog", choices=["on", "off"], help="switch FSR clicks + flex scroll/Back on or off on "
                   "connecting (default: leave them as they are; they are on at start-up since Dec 18)")
    p.add_argument("--fake", action="store_true", help="no board: a simulated hand (4 flex + 2 FSR)")
    p.add_argument("--fake-mode", choices=["follow", "cycle", "manual"], default="follow",
                   help="follow the game's prompts (default), bend each finger in turn, or only POST /fake")
    p.add_argument("--fake-rate", type=float, default=100.0, help="samples per second the fake hand delivers "
                   "(1-100; below 100 the rest show as lost, as on a busy Bluetooth link)")
    p.add_argument("--fake-invert", action="store_true", help="fake flex readings go DOWN as a finger bends")
    p.add_argument("--allow-origin", action="append", default=[], metavar="URL",
                   help="also accept requests from this web origin (e.g. http://localhost:8000)")
    p.add_argument("--once", action="store_true", help="exit when the board disconnects (default: retry)")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    if not args.action:
        ap.print_help()
        return 1
    if args.action == "latency":
        coro = run_latency(args)
    elif args.action == "bridge":
        coro = run_bridge(args)
    else:
        coro = run_simple(args)
    try:
        asyncio.run(coro)
    except KeyboardInterrupt:
        print("\nStopped.")
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
