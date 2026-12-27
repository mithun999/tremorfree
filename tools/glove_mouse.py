#!/usr/bin/env python3
"""Move the PC mouse from the TremorFree glove's mouse reports.

The board does all the work (tremor filter + cursor mapping in C, firmware/src/cursor.h). Each 100 Hz sample it sends a
38-byte tf_out packet (type 0x03, tools/tfpacket.py) whose mouse report (buttons, dx, dy, wheel) this script
replays with the operating system's own mouse input. The same code serves both links:

    python tools/glove_mouse.py --rtt        WIRED fallback: J-Link RTT channel 2 through the board's debug USB
                                             cable (pip install pylink-square). Close J-Link RTT Viewer and
                                             imu_live.py first: only one program can read RTT at a time.
    python tools/glove_mouse.py --ble        Bluetooth (pip install bleak, fw dec11-ble or newer): the board sends a
                                             20-byte mouse packet per report (raw stream off) and is pinged, so the
                                             latency of every report is printed at the end. If Windows has paired the
                                             glove as a Bluetooth mouse, the board moves the cursor itself and this
                                             only measures; otherwise it moves the cursor. See docs/ble-mouse-latency.md.
    python tools/glove_mouse.py --demo       no board: draws a slow circle and clicks once, to test mouse control
    python tools/glove_mouse.py --rtt --dry-run    print the reports instead of moving the mouse
    python tools/glove_mouse.py --selftest   check the decoder and the button logic (no board, no mouse)

Options: --gain 1.5 (scale dx/dy on the PC, sub-pixel remainders carried; tune without reflashing),
--invert-x / --invert-y, --no-buttons (movement only), -d SECONDS (stop after a while).
Stop with Ctrl+C. Held buttons are always released when the script stops, when the link drops, when the board
restarts, or when no packet came for 0.3 s, so a lost link can never leave a button stuck down.

Mouse output: Windows uses SendInput (no extra package). macOS/Linux use pynput (pip install pynput).
Windows "Enhance pointer precision" (Mouse settings > Additional mouse settings > Pointer Options) changes how
far relative moves go; switch it off for a linear, repeatable response.
"""

import argparse
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tfpacket as tp  # noqa: E402

BTN_LEFT, BTN_RIGHT, BTN_MIDDLE, BTN_BACK, BTN_FORWARD = 0x01, 0x02, 0x04, 0x08, 0x10
BTN_NAMES = {BTN_LEFT: "left", BTN_RIGHT: "right", BTN_MIDDLE: "middle", BTN_BACK: "back", BTN_FORWARD: "forward"}
STALE_S = 0.3           # no packet for this long: release held buttons
QUIT = threading.Event()


# ---------------------------------------------------------------- mouse output
class WinMouse:
    """Windows SendInput through ctypes."""

    def __init__(self):
        import ctypes
        from ctypes import wintypes

        class MOUSEINPUT(ctypes.Structure):
            _fields_ = [("dx", wintypes.LONG), ("dy", wintypes.LONG), ("mouseData", wintypes.DWORD),
                        ("dwFlags", wintypes.DWORD), ("time", wintypes.DWORD),
                        ("dwExtraInfo", ctypes.c_size_t)]

        class _U(ctypes.Union):
            _fields_ = [("mi", MOUSEINPUT)]          # the largest member of the real union

        class INPUT(ctypes.Structure):
            _fields_ = [("type", wintypes.DWORD), ("u", _U)]

        self._ct, self._MI, self._INPUT = ctypes, MOUSEINPUT, INPUT
        self._send = ctypes.windll.user32.SendInput
        # (down flag, up flag, mouseData) per button bit
        self._btn = {BTN_LEFT: (0x0002, 0x0004, 0), BTN_RIGHT: (0x0008, 0x0010, 0),
                     BTN_MIDDLE: (0x0020, 0x0040, 0), BTN_BACK: (0x0080, 0x0100, 1),
                     BTN_FORWARD: (0x0080, 0x0100, 2)}

    def _one(self, flags, dx=0, dy=0, data=0):
        inp = self._INPUT()
        inp.type = 0                                   # INPUT_MOUSE
        inp.u.mi = self._MI(dx=dx, dy=dy, mouseData=data & 0xFFFFFFFF, dwFlags=flags, time=0, dwExtraInfo=0)
        self._send(1, self._ct.byref(inp), self._ct.sizeof(inp))

    def move(self, dx, dy):
        self._one(0x0001, dx, dy)                      # MOUSEEVENTF_MOVE (relative)

    def button(self, bit, down):
        f_down, f_up, data = self._btn[bit]
        self._one(f_down if down else f_up, data=data)

    def wheel(self, notches):
        self._one(0x0800, data=120 * notches)         # MOUSEEVENTF_WHEEL, WHEEL_DELTA = 120


class PynputMouse:
    def __init__(self):
        try:
            from pynput.mouse import Button, Controller
        except ImportError:
            sys.exit("pynput is missing. Run:  pip install pynput")
        self._m = Controller()
        self._map = {BTN_LEFT: Button.left, BTN_RIGHT: Button.right, BTN_MIDDLE: Button.middle}
        for bit, name in ((BTN_BACK, "x1"), (BTN_FORWARD, "x2"), (BTN_BACK, "button8"), (BTN_FORWARD, "button9")):
            if bit not in self._map and hasattr(Button, name):
                self._map[bit] = getattr(Button, name)

    def move(self, dx, dy):
        self._m.move(dx, dy)

    def button(self, bit, down):
        b = self._map.get(bit)
        if b is None:
            print(f"# button '{BTN_NAMES[bit]}' is not supported by pynput here; ignored")
            return
        self._m.press(b) if down else self._m.release(b)

    def wheel(self, notches):
        self._m.scroll(0, notches)


class PrintMouse:
    """--dry-run and --selftest: record/print instead of moving the real mouse."""

    def __init__(self, quiet=False):
        self.quiet = quiet
        self.events = []
        self.x = self.y = 0

    def move(self, dx, dy):
        self.x += dx
        self.y += dy
        self.events.append(("move", dx, dy))

    def button(self, bit, down):
        self.events.append((BTN_NAMES[bit], "down" if down else "up"))
        if not self.quiet:
            print(f"# {BTN_NAMES[bit]} {'down' if down else 'up'}")

    def wheel(self, notches):
        self.events.append(("wheel", notches))
        if not self.quiet:
            print(f"# wheel {notches:+d}")


def make_mouse(dry_run):
    if dry_run:
        return PrintMouse()
    if sys.platform == "win32":
        return WinMouse()
    return PynputMouse()


# ---------------------------------------------------------------- report -> mouse
class Replayer:
    """Turns the stream of board reports into OS mouse events (thread-safe: one lock around everything)."""

    def __init__(self, mouse, gain=1.0, invert_x=False, invert_y=False, buttons=True):
        self.mouse = mouse
        self.gain = gain
        self.sx = -1.0 if invert_x else 1.0
        self.sy = -1.0 if invert_y else 1.0
        self.use_buttons = buttons
        self.held = 0
        self.rem_x = self.rem_y = 0.0
        self.last_rx = time.monotonic()
        self.last_t_ms = None
        self.reports = self.moves = self.clicks = 0
        self._lock = threading.Lock()

    def apply(self, p):
        """p: tfpacket.OutPacket (or anything with t_ms, buttons, dx, dy, wheel)."""
        with self._lock:
            self.last_rx = time.monotonic()
            if self.last_t_ms is not None and p.t_ms < self.last_t_ms:
                print("# board restarted: releasing buttons")
                self._release_all()
            self.last_t_ms = p.t_ms
            self.reports += 1
            if p.dx or p.dy:
                fx = self.rem_x + p.dx * self.gain * self.sx
                fy = self.rem_y + p.dy * self.gain * self.sy
                ix, iy = int(fx), int(fy)                 # towards 0; the rest carries over
                self.rem_x, self.rem_y = fx - ix, fy - iy
                if ix or iy:
                    self.mouse.move(ix, iy)
                    self.moves += 1
            if self.use_buttons:
                changed = (p.buttons ^ self.held) & 0x1F
                for bit in (BTN_LEFT, BTN_RIGHT, BTN_MIDDLE, BTN_BACK, BTN_FORWARD):
                    if changed & bit:
                        down = bool(p.buttons & bit)
                        self.mouse.button(bit, down)
                        if down:
                            self.clicks += 1
                self.held = p.buttons & 0x1F
                if p.wheel:
                    self.mouse.wheel(p.wheel)

    def _release_all(self):
        for bit in (BTN_LEFT, BTN_RIGHT, BTN_MIDDLE, BTN_BACK, BTN_FORWARD):
            if self.held & bit:
                self.mouse.button(bit, False)
        self.held = 0
        self.rem_x = self.rem_y = 0.0

    def watchdog(self):
        """Call regularly: releases held buttons when the link has gone quiet."""
        with self._lock:
            if self.held and time.monotonic() - self.last_rx > STALE_S:
                print(f"# no packets for {STALE_S} s: releasing buttons")
                self._release_all()

    def release_all(self):
        with self._lock:
            self._release_all()


class Stats:
    def __init__(self, parser, rep):
        self.parser, self.rep = parser, rep
        self.t0 = self.t_last = time.monotonic()
        self.n_last = 0

    def report_if_due(self, label):
        now = time.monotonic()
        if now - self.t_last < 1.0:
            return
        sp = self.parser
        rate = (sp.packets - self.n_last) / (now - self.t_last)
        self.t_last, self.n_last = now, sp.packets
        r = self.rep
        print(f"[{label}] {rate:5.1f} pkt/s  total={sp.packets} lost={sp.lost} crc={sp.crc_errors} "
              f"moves={r.moves} clicks={r.clicks} held=0x{r.held:02X}", flush=True)

    def summary(self, label):
        sp = self.parser
        dur = max(time.monotonic() - self.t0, 1e-9)
        print(f"{label}: {sp.packets} reports in {dur:.1f} s ({sp.packets / dur:.1f}/s), {sp.lost} lost, "
              f"{sp.crc_errors} CRC errors, {self.rep.clicks} button presses.")


# ---------------------------------------------------------------- links
def run_rtt(args, rep):
    try:
        import pylink
    except ImportError:
        sys.exit("pylink is missing. Run:  pip install pylink-square")
    import imu_live                                   # reuse the RTT block finder (pure Python import)

    jl = pylink.JLink()
    jl.open(serial_no=args.serial) if args.serial else jl.open()
    jl.set_tif(pylink.enums.JLinkInterfaces.SWD)
    jl.connect(args.device, speed=args.speed)
    if jl.halted():
        jl.restart()

    def found(seconds):
        end = time.time() + seconds
        while time.time() < end:
            try:
                if jl.rtt_get_num_up_buffers() > 2:
                    return True
            except pylink.errors.JLinkRTTException:
                pass
            time.sleep(0.1)
        return False

    addr, mp = imu_live.find_rtt_address(args.map)
    ok = False
    if addr is not None:
        print(f"RTT block at 0x{addr:08X} (from {os.path.relpath(mp, imu_live.REPO)})")
        jl.rtt_start(addr)
        ok = found(2.0)
        if not ok:
            jl.rtt_stop()
    if not ok:
        jl.exec_command(f"SetRTTSearchRanges 0x{imu_live.RAM_START:08X} 0x{imu_live.RAM_SIZE:X}")
        jl.rtt_start(None)
        if not found(6.0):
            sys.exit("RTT channel 2 not found. Is the board running fw dec13-v1 or newer (and RTT Viewer closed)?")
    print(f"RTT up channels: {jl.rtt_get_num_up_buffers()}, reading channel 2 'OUT'. Ctrl+C to stop.")

    parser = tp.OutStreamParser()
    stats = Stats(parser, rep)
    # Skip the backlog the board queued while nobody was reading: replaying it would jump the cursor.
    time.sleep(0.05)
    for _ in range(50):
        if not jl.rtt_read(2, 8192):
            break
    start = time.monotonic()
    try:
        while not QUIT.is_set():
            data = bytes(jl.rtt_read(2, 4096))
            jl.rtt_read(0, 4096)                      # keep channel 0 (text) drained; not printed here
            for p in parser.feed(data):
                rep.apply(p)
            rep.watchdog()
            if not args.quiet:
                stats.report_if_due("rtt")
            if args.seconds and time.monotonic() - start >= args.seconds:
                break
            if not data:
                time.sleep(0.002)                     # ~2 ms poll: adds at most ~2 ms of delay
    finally:
        rep.release_all()
        stats.summary("RTT")
        try:
            jl.rtt_stop()
            jl.close()
        except Exception:
            pass


def run_ble(args, rep):
    """Bluetooth: ask the board for 20-byte mouse packets (one per report, raw stream off) and ping it, so every
    report's latency is measured (tools/ble_control.py). If Windows already uses the glove as its Bluetooth mouse
    (HID), the board moves the cursor itself and this only measures; otherwise it moves the cursor from the packets."""
    import asyncio
    import ble_control as bc

    class Counts:                                        # what Stats expects from a parser
        packets = lost = crc_errors = 0

    counts = Counts()
    stats = Stats(counts, rep)
    hid_seen = [False]

    def on_mouse(p, _t):
        counts.packets += 1
        if p.flags & tp.MOUSE_FLAG_HID and not args.move_always:
            if not hid_seen[0]:
                hid_seen[0] = True
                print("# The PC already uses the glove as its Bluetooth mouse: measuring only "
                      "(--move-always would move the cursor twice).")
            rep.last_rx = time.monotonic()
            return
        rep.apply(p)

    async def main():
        async with bc.GloveLink(args.address, on_mouse=on_mouse) as g:
            await g.set_streams(raw=args.keep_raw, mouse_pkts=True)
            await g.write(bytes([bc.CMD_FAST]))
            pinger = asyncio.create_task(g.ping_loop(0.2))
            print("Mouse packets on, raw stream " + ("on" if args.keep_raw else "off") + ". Ctrl+C to stop.")
            start = time.monotonic()
            try:
                while not g.gone.is_set() and not QUIT.is_set():
                    await asyncio.sleep(0.05)
                    counts.lost = g.mouse_lost
                    rep.watchdog()
                    if not args.quiet:
                        stats.report_if_due("ble")
                    if args.seconds and time.monotonic() - start >= args.seconds:
                        break
            finally:
                pinger.cancel()
            if g.gone.is_set():
                print("Board disconnected.")
            print(g.latency.summary())
            if args.csv:
                g.latency.write_csv(args.csv)
                print(f"Saved {args.csv}")
        return 0

    try:
        return asyncio.run(main())
    finally:
        rep.release_all()
        stats.summary("BLE")


def demo_packets(seconds):
    """Synthetic reports: a slow circle and one left click, like the board sends them (100 Hz)."""
    import math
    seq = 0
    n = int(seconds * 100)
    for i in range(n):
        a = 2 * math.pi * i / 400.0                   # one circle per 4 s
        dx = int(round(4 * math.cos(a)))
        dy = int(round(4 * math.sin(a)))
        btn = BTN_LEFT if 150 <= i < 165 else 0       # 150 ms click after 1.5 s
        yield tp.OutPacket(tp.OUT_FLAG_IMU | tp.OUT_FLAG_SEND, 3, seq & 0xFFFF, i * 10,
                           0.0, 0.0, 0.0, 0.0, btn, dx, dy, 0, 0, 0)
        seq += 1


def run_demo(args, rep):
    print("Demo: the mouse draws a circle for a few seconds and clicks once. Ctrl+C to stop.")
    parser = tp.OutStreamParser()
    stats = Stats(parser, rep)
    t_next = time.monotonic()
    try:
        for p in demo_packets(args.seconds or 8):
            if QUIT.is_set():
                break
            for q in parser.feed(tp.pack_out(p)):     # round trip through the real decoder
                rep.apply(q)
            t_next += 0.01
            time.sleep(max(0.0, t_next - time.monotonic()))
    finally:
        rep.release_all()
        stats.summary("Demo")


def selftest():
    m = PrintMouse(quiet=True)
    rep = Replayer(m, gain=1.5)
    parser = tp.OutStreamParser()
    stream = b"".join(tp.pack_out(p) for p in demo_packets(2.0))
    pkts = []
    for i in range(0, len(stream), 20):              # 20-byte chunks, like small BLE notifications
        pkts += parser.feed(stream[i:i + 20])
    assert len(pkts) == 200 and parser.crc_errors == 0 and parser.lost == 0, (len(pkts), parser.crc_errors)
    for p in pkts:
        rep.apply(p)
    downs = [e for e in m.events if e == ("left", "down")]
    ups = [e for e in m.events if e == ("left", "up")]
    assert len(downs) == 1 and len(ups) == 1, m.events
    want_x = sum(p.dx for p in pkts) * 1.5
    assert abs(m.x - want_x) < 1.0, (m.x, want_x)
    # a button held when the link goes quiet is released by the watchdog
    rep.apply(pkts[0]._replace(buttons=BTN_RIGHT, t_ms=99999))
    rep.last_rx -= 1.0
    rep.watchdog()
    assert m.events[-1] == ("right", "up") and rep.held == 0, m.events[-3:]
    # board restart (time goes backwards) releases buttons too
    rep.apply(pkts[0]._replace(buttons=BTN_LEFT, t_ms=100000))
    rep.apply(pkts[0]._replace(buttons=BTN_LEFT, t_ms=10))
    btn = [e for e in m.events if e[0] == "left"]
    assert btn[-2:] == [("left", "up"), ("left", "down")], m.events[-4:]
    print("selftest OK: decoder, 1.5x gain with remainders, click edges, stale-link and restart release")
    return 0


# ---------------------------------------------------------------- main
def _on_sigint(_sig, _frame):
    if QUIT.is_set():
        os._exit(1)
    QUIT.set()
    print("\nCtrl+C: stopping (press again to quit at once)...", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--rtt", action="store_true", help="wired: J-Link RTT channel 2 over the debug USB cable")
    src.add_argument("--ble", action="store_true", help="Bluetooth LE (bleak)")
    src.add_argument("--demo", action="store_true", help="synthetic reports, no board")
    src.add_argument("--selftest", action="store_true", help="offline check, no board, no mouse")
    ap.add_argument("--dry-run", action="store_true", help="print reports instead of moving the mouse")
    ap.add_argument("--gain", type=float, default=1.0, help="scale dx/dy on the PC (default 1.0)")
    ap.add_argument("--invert-x", action="store_true")
    ap.add_argument("--invert-y", action="store_true")
    ap.add_argument("--no-buttons", action="store_true", help="ignore clicks/scroll, movement only")
    ap.add_argument("-d", "--seconds", type=float, default=0, help="stop after this many seconds")
    ap.add_argument("-q", "--quiet", action="store_true", help="no status line every second")
    ap.add_argument("--device", default="R7FA6E2BB", help="J-Link device name (--rtt)")
    ap.add_argument("--speed", type=int, default=4000, help="SWD kHz (--rtt)")
    ap.add_argument("--serial", type=int, help="J-Link serial number if several are plugged in (--rtt)")
    ap.add_argument("--map", help="linker .map file with _SEGGER_RTT (--rtt; default: newest build/**/*.map)")
    ap.add_argument("--address", help="Bluetooth address of the board, skips the scan (--ble)")
    ap.add_argument("--move-always", action="store_true",
                    help="--ble: move the cursor from the packets even when the PC also gets Bluetooth mouse reports")
    ap.add_argument("--keep-raw", action="store_true", help="--ble: leave the 42-byte raw stream on (slower)")
    ap.add_argument("--csv", help="--ble: save every mouse report with its latency")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    signal.signal(signal.SIGINT, _on_sigint)
    rep = Replayer(make_mouse(args.dry_run), args.gain, args.invert_x, args.invert_y, not args.no_buttons)
    if args.rtt:
        return run_rtt(args, rep)
    if args.ble:
        return run_ble(args, rep)
    return run_demo(args, rep)


if __name__ == "__main__":
    sys.exit(main() or 0)
