#!/usr/bin/env python3
"""Game bridge for Balloon Reach (game/balloon-reach.html): finger and pad values into the browser, game events out
to the board. Started by  python tools/ble_control.py bridge  (one process holds the glove's Bluetooth link; the PC
keeps using the glove as its Bluetooth mouse at the same time).

    python tools/ble_control.py bridge                   glove over Bluetooth (bleak); raw sample stream on
    python tools/ble_control.py bridge --analog on       ... and switch FSR clicks + flex scroll/Back on (key a)
    python tools/ble_control.py bridge --fingers 50      finger packets at 50/s instead of the default 25/s
    python tools/ble_control.py bridge --fingers 0       old way: the raw 100 Hz sample stream (spare capacity only)
    python tools/ble_control.py bridge --fake            no board: a simulated hand that follows the game
    python tools/ble_control.py bridge --fake --fake-rate 15     ... delivering only 15 samples/s
    python tools/ble_control.py bridge --fake --fake-mode cycle  ... bending each finger in turn, then a fist

Then open  http://127.0.0.1:8765/  in Chrome or Edge (the bridge serves the game), or open the HTML file directly:
the game finds the bridge on 127.0.0.1:8765 by itself.

HTTP, on 127.0.0.1 only:
    GET  /          the game (game/balloon-reach.html, read from disk on every request)
    GET  /stream    Server-Sent Events. First "event: hello", then one message per glove sample:
                        data: [seq, t_ms, flex_index, flex_middle, flex_ring, flex_4th, fsr_left, fsr_right, flags]
                    (raw ADC 0..4095 and the tf_packet flags, firmware/src/tf_packet.h), and "event: status" once a second.
    GET  /status    the same status as JSON: connected, samples per second received / lost, events sent, ...
    POST /event     game event -> board (BLE_GAME_EVT_*, firmware/src/ble_app.h; JSON as in ble_control.py)
    POST /command   board command (as in ble_control.py)
    POST /fake      --fake only: {"finger": 0..3, "ms": 500, "amount": 0.9} | {"fist": true, "ms": 1500} |
                    {"pad": "left" | "right", "ms": 200} | {"open": true}
Requests that come from other web sites are refused (Origin check), so a page on the internet can't read the
glove or send it commands. Allowed: no Origin (scripts), "null" (the game opened as a file), this bridge itself,
and anything given with --allow-origin.

What the game sends (a0..a3, int16; the board logs them on RTT as "G," lines next to the IMU samples):
    spawn  a0 target, a1 x, a2 y, a3 kind      kind: 0 reach, 1..4 finger (index, middle, ring, 4th), 5 grab,
                                                     6 left pad, 7 right pad, 11..14 piano note (index..4th);
                                                     for a note a2 = ms until it reaches the line
    pop    a0 target, a1 time to complete ms, a2 score in this round, a3 kind
    miss   a0 target (-1 none), a1 reason, a2 finger 1..4 / pad 1..2, a3 kind
           reason: 1 click on nothing, 2 escaped / note passed, 3 time up, 4 wrong finger, 5 wrong pad, 6 dropped
    start  a0 level (piano 101..103), a1 round, a2 mode (0 balloons, 1 piano)
    end    a0 score, a1 misses, a2 duration s, a3 mode
    mark   a0 1 calibration open hand, 2 calibration fist, 3 calibration done (a1 fingers usable),
              4 grab (a1 target), 5 release (a1 target, a2 1 = in the basket), 8 hold-still start, 9 hold-still end
              (a1 RMS jitter x 100 px)
The fake hand reacts to these: it opens and closes for the calibration, bends the finger a balloon or note asks
for (now and then a wrong one first), and closes the fist on grab balloons, again every few seconds until the
target is done. Standard library only (bleak only for the real glove, inside ble_control.py).
"""

import asyncio
import collections
import json
import os
import queue
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

FLEX_NAMES = ("index", "middle", "ring", "4th")
ADC_MAX = 4095
FLAG_ANALOG = 0x08
FLAG_NO_IMU = 0x10
GAME_FILE = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "game",
                                          "balloon-reach.html"))
EVT_NAMES = {1: "click", 2: "pop", 3: "miss", 4: "spawn", 5: "start", 6: "end", 7: "mark"}
KIND_GRAB, KIND_PAD_L, KIND_PAD_R = 5, 6, 7
MARK_CAL_OPEN, MARK_CAL_FIST = 1, 2
MISS_ESCAPED, MISS_TIME_UP = 2, 3
LOW_RATE = 20.0          # samples/s below which finger detection visibly lags


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ---------------------------------------------------------------- rate of the flex/FSR samples
class RateMeter:
    """Samples per second actually received, and samples lost (gaps in the sequence number: the board's 100 Hz
    sample number on the raw stream, the finger packet counter with finger packets)."""

    def __init__(self, window_s=2.0, clock=time.monotonic):
        self.window = window_s
        self.clock = clock
        self.times = collections.deque()
        self.gaps = collections.deque()          # (time, samples missing before this one)
        self.total = 0
        self.lost = 0
        self.last_seq = None
        self.t_first = None

    def add(self, seq):
        t = self.clock()
        if self.t_first is None:
            self.t_first = t
        if self.last_seq is not None:
            gap = (seq - self.last_seq - 1) & 0xFFFF
            if 0 < gap < 0x8000:                  # a huge "gap" is a repeat or a board restart, not a loss
                self.lost += gap
                self.gaps.append((t, gap))
        self.last_seq = seq
        self.total += 1
        self.times.append(t)
        self._trim(t)

    def _trim(self, t):
        while self.times and t - self.times[0] > self.window:
            self.times.popleft()
        while self.gaps and t - self.gaps[0][0] > self.window:
            self.gaps.popleft()

    def _span(self, t):
        return min(self.window, max(1e-3, t - self.t_first)) if self.t_first is not None else self.window

    def rate(self):
        t = self.clock()
        self._trim(t)
        return len(self.times) / self._span(t)

    def lost_rate(self):
        t = self.clock()
        self._trim(t)
        return sum(n for _, n in self.gaps) / self._span(t)


# ---------------------------------------------------------------- fan-out to the game pages (SSE)
class Hub:
    """Samples and status from the asyncio side go to every open /stream (thread-safe queues)."""

    def __init__(self, source):
        self.lock = threading.Lock()
        self.clients = []
        self.rate = RateMeter()
        self.closing = threading.Event()
        self.dropped = 0
        self.last = None
        self.info = {"source": source, "connected": False, "events_sent": 0, "events_failed": 0,
                     "analog": "unchanged", "raw": None}

    def add_client(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.clients.append(q)
        return q

    def remove_client(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def pages(self):
        with self.lock:
            return len(self.clients)

    def _push(self, text):
        with self.lock:
            clients = list(self.clients)
        for q in clients:
            try:
                q.put_nowait(text)
            except queue.Full:                    # a page that stopped reading: drop, never block the glove
                self.dropped += 1

    def sample(self, seq, t_ms, flex, fsr, flags):
        self.rate.add(seq)
        self.last = [int(seq), int(t_ms), *(int(v) for v in flex), *(int(v) for v in fsr), int(flags)]
        self._push("data: " + json.dumps(self.last, separators=(",", ":")) + "\n\n")

    def status(self):
        d = dict(self.info)
        d.update(rate=round(self.rate.rate(), 1), lost_rate=round(self.rate.lost_rate(), 1),
                 received=self.rate.total, lost=self.rate.lost, pages=self.pages(), dropped=self.dropped)
        return d

    def publish_status(self):
        self._push("event: status\ndata: " + json.dumps(self.status()) + "\n\n")

    def hello(self):
        return ("retry: 2000\nevent: hello\ndata: " +
                json.dumps({"version": 1, "source": self.info["source"], "flex": FLEX_NAMES, "adc_max": ADC_MAX}) +
                "\n\n")


def origin_ok(origin, port, extra=()):
    """True for scripts (no Origin), the game opened as a file ("null"), this bridge's own page and --allow-origin."""
    if not origin or origin == "null":
        return True
    own = {f"http://127.0.0.1:{port}", f"http://localhost:{port}", f"http://[::1]:{port}"}
    return origin in own or origin in set(extra or ())


# ---------------------------------------------------------------- simulated hand (--fake)
class FakeGlove:
    """A hand for testing without the glove: 4 flex + 2 FSR raw ADC values with noise, at `rate` samples/s.

    mode follow  react to the game's events (see the module docstring)
         cycle   bend index, middle, ring, 4th in turn, then make a fist, forever
         manual  only POST /fake
    invert: the reading goes DOWN as the finger bends (as with a flex sensor on the 3.3 V side of the divider).
    """
    OPEN_ADC, FIST_ADC = 1350, 2650
    PAD_REST, PAD_PRESSED = 30, 2800
    TAU_S = 0.12

    def __init__(self, hub, mode="follow", rate=100.0, invert=False, seed=None, time_scale=1.0, log=print):
        self.hub = hub
        self.mode = mode
        self.rate = clamp(float(rate), 1.0, 100.0)
        self.invert = invert
        self.rng = random.Random(seed)
        self.k = time_scale                       # tests run the follow timing faster
        self.log = log
        self.bend = [0.0] * 4
        self.press = [0.0] * 2
        self.pulses = []                          # [fingers (set), pads (set), amount, until (monotonic s)]
        self.tasks = {}                           # target id -> asyncio.Task (follow mode)

    # -- what the hand is doing
    def pulse(self, fingers=(), pads=(), amount=0.9, seconds=0.5):
        self.pulses.append([set(fingers), set(pads), clamp(float(amount), 0.0, 1.2), time.monotonic() + seconds])

    def open_hand(self):
        self.pulses.clear()

    def targets(self, now):
        self.pulses = [p for p in self.pulses if p[3] > now]
        fin = [max([p[2] for p in self.pulses if i in p[0]], default=0.0) for i in range(4)]
        pad = [max([p[2] for p in self.pulses if i in p[1]], default=0.0) for i in range(2)]
        return fin, pad

    def step(self, dt, now=None):
        fin, pad = self.targets(time.monotonic() if now is None else now)
        a = min(1.0, dt / self.TAU_S)
        for i in range(4):
            self.bend[i] += (fin[i] - self.bend[i]) * a
        for i in range(2):
            self.press[i] += (pad[i] - self.press[i]) * min(1.0, dt / 0.04)
        lo, hi = (self.FIST_ADC, self.OPEN_ADC) if self.invert else (self.OPEN_ADC, self.FIST_ADC)
        flex = [int(clamp(lo + (hi - lo) * b + self.rng.gauss(0, 8), 0, ADC_MAX)) for b in self.bend]
        fsr = [int(clamp(self.PAD_REST + (self.PAD_PRESSED - self.PAD_REST) * p + self.rng.gauss(0, 6), 0, ADC_MAX))
               for p in self.press]
        return flex, fsr

    # -- manual control (POST /fake), called on the asyncio thread
    def manual(self, obj):
        ms = clamp(float(obj.get("ms", 500)), 10, 10000) / 1000.0
        amount = obj.get("amount", 0.9)
        if obj.get("open"):
            self.open_hand()
        elif obj.get("fist"):
            self.pulse(fingers=range(4), amount=amount, seconds=ms)
        elif "finger" in obj:
            self.pulse(fingers=[int(obj["finger"]) % 4], amount=amount, seconds=ms)
        elif "pad" in obj:
            self.pulse(pads=[0 if str(obj["pad"]).lower().startswith("l") else 1], amount=amount, seconds=ms)

    # -- follow the game
    def _spawn(self, key, coro):
        old = self.tasks.pop(key, None)
        if old:
            old.cancel()
        self.tasks[key] = asyncio.ensure_future(coro)

    def _cancel_all(self):
        for t in self.tasks.values():
            t.cancel()
        self.tasks.clear()

    async def _sleep(self, s):
        await asyncio.sleep(s * self.k)

    async def _follow_finger(self, f, first_delay, again=1.1):
        await self._sleep(max(0.0, first_delay))
        for _ in range(20):
            finger = f
            if self.rng.random() < 0.12:          # now and then the wrong finger first
                finger = self.rng.choice([j for j in range(4) if j != f])
            self.pulse(fingers=[finger], amount=0.9, seconds=0.45 * self.k)
            await self._sleep(0.45 + self.rng.uniform(again, again + 0.5))

    async def _follow_grab(self):
        await self._sleep(1.2)
        for _ in range(12):
            self.pulse(fingers=range(4), amount=0.92, seconds=2.8 * self.k)
            await self._sleep(2.8 + 1.6)

    async def _follow_pad(self, pad):
        await self._sleep(self.rng.uniform(0.8, 1.4))
        self.pulse(pads=[pad], amount=0.9, seconds=0.2 * self.k)

    def on_event(self, kw):
        """kw as from ble_control.parse_event: evt_type (name or number), a0..a3."""
        if self.mode != "follow":
            return
        t = kw.get("evt_type")
        name = EVT_NAMES.get(t, t) if isinstance(t, int) else t
        a0, a1, a2, a3 = (int(kw.get(k, 0) or 0) for k in ("a0", "a1", "a2", "a3"))
        if name == "mark":
            if a0 == MARK_CAL_OPEN:
                self.open_hand()
            elif a0 == MARK_CAL_FIST:
                self.pulse(fingers=range(4), amount=0.95, seconds=3.4 * self.k)
        elif name == "spawn":
            if 1 <= a3 <= 4:
                self._spawn(a0, self._follow_finger(a3 - 1, self.rng.uniform(0.9, 1.5)))
            elif 11 <= a3 <= 14:                  # a note: bend as it reaches the line (a2 ms from now)
                lead = max(0.0, a2 / 1000.0 - 0.12) if a2 > 0 else 0.8
                self._spawn(a0, self._follow_finger(a3 - 11, lead + self.rng.uniform(-0.1, 0.1), again=0.55))
            elif a3 == KIND_GRAB:
                self._spawn(a0, self._follow_grab())
            elif a3 in (0, KIND_PAD_L, KIND_PAD_R):
                self._spawn(a0, self._follow_pad(1 if a3 == KIND_PAD_R else 0))
        elif name == "pop" or (name == "miss" and a1 in (MISS_ESCAPED, MISS_TIME_UP)):
            t = self.tasks.pop(a0, None)
            if t:
                t.cancel()
        elif name in ("start", "end"):
            self._cancel_all()
            self.open_hand()

    async def _cycle(self):
        while True:
            for i in range(4):
                self.pulse(fingers=[i], amount=0.9, seconds=0.6)
                await asyncio.sleep(1.2)
            self.pulse(fingers=range(4), amount=0.92, seconds=1.5)
            await asyncio.sleep(2.5)

    async def run(self):
        """Produce samples forever. seq steps like the board's 100 Hz counter, so a low rate shows as lost samples."""
        if self.mode == "cycle":
            asyncio.ensure_future(self._cycle())
        loop = asyncio.get_running_loop()
        period = 1.0 / self.rate
        seq_step = max(1, int(round(100.0 / self.rate)))
        seq, t0 = 0, loop.time()
        nxt = t0
        self.hub.info.update(connected=True)
        while True:
            flex, fsr = self.step(period)
            self.hub.sample(seq & 0xFFFF, int((loop.time() - t0) * 1000) & 0xFFFFFFFF, flex, fsr,
                            FLAG_ANALOG | FLAG_NO_IMU)
            seq += seq_step
            nxt += period
            await asyncio.sleep(max(0.0, nxt - loop.time()))


# ---------------------------------------------------------------- HTTP
def make_handler(hub, loop, q_in, opts, parse_event, fake=None):
    port = opts.port
    extra = tuple(getattr(opts, "allow_origin", None) or ())

    class Handler(BaseHTTPRequestHandler):
        server_version = "TremorFreeBridge/1"

        def log_message(self, *_a):
            pass

        def _allowed(self):
            return origin_ok(self.headers.get("Origin"), port, extra)

        def _head(self, code, ctype, length=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Cache-Control", "no-store")
            if length is not None:
                self.send_header("Content-Length", str(length))
            self.end_headers()

        def _reply(self, code, obj):
            body = json.dumps(obj).encode()
            self._head(code, "application/json", len(body))
            self.wfile.write(body)

        def _deny(self):
            self._reply(403, {"error": "requests from other web sites are refused (open the game as a file or from "
                                       "this bridge, or start the bridge with --allow-origin)"})

        def do_OPTIONS(self):                     # browser preflight (also Chrome's private-network check)
            if not self._allowed():
                return self._deny()
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Allow-Private-Network", "true")
            self.end_headers()

        def do_GET(self):
            if not self._allowed():
                return self._deny()
            path = self.path.split("?", 1)[0].rstrip("/") or "/"
            if path in ("/", "/game", "/balloon-reach.html"):
                try:
                    with open(GAME_FILE, "rb") as f:
                        body = f.read()
                except OSError as e:
                    return self._reply(404, {"error": f"game file not found: {e}"})
                self._head(200, "text/html; charset=utf-8", len(body))
                self.wfile.write(body)
            elif path == "/status":
                self._reply(200, hub.status())
            elif path == "/stream":
                self._stream()
            else:
                self._reply(404, {"error": "GET / (the game), /stream or /status"})

        def _stream(self):
            q = hub.add_client()
            try:
                self._head(200, "text/event-stream; charset=utf-8")
                self.wfile.write((hub.hello() + "event: status\ndata: " + json.dumps(hub.status()) + "\n\n").encode())
                self.wfile.flush()
                while not hub.closing.is_set():
                    try:
                        chunks = [q.get(timeout=1.0)]
                    except queue.Empty:
                        chunks = [": keep-alive\n\n"]
                    while len(chunks) < 64:          # write what has piled up in one go
                        try:
                            chunks.append(q.get_nowait())
                        except queue.Empty:
                            break
                    self.wfile.write("".join(chunks).encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass                               # the page went away
            finally:
                hub.remove_client(q)

        def do_POST(self):
            if not self._allowed():
                return self._deny()
            path = self.path.split("?", 1)[0].rstrip("/")
            try:
                n = int(self.headers.get("Content-Length", "0"))
                obj = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(obj, dict):
                    raise ValueError("send a JSON object")
                if path == "/event":
                    kw = parse_event(obj)
                    loop.call_soon_threadsafe(q_in.put_nowait, kw)
                    if fake is not None:
                        loop.call_soon_threadsafe(fake.on_event, kw)
                elif path == "/command":
                    loop.call_soon_threadsafe(q_in.put_nowait, {"command": obj})
                elif path == "/fake":
                    if fake is None:
                        return self._reply(404, {"error": "POST /fake only works with --fake"})
                    loop.call_soon_threadsafe(fake.manual, obj)
                else:
                    return self._reply(404, {"error": "POST /event, /command or /fake"})
            except (ValueError, TypeError, KeyError, json.JSONDecodeError) as e:
                return self._reply(400, {"error": str(e)})
            self._reply(200, {"ok": True})

    return Handler


# ---------------------------------------------------------------- the two sources
async def _status_loop(hub, quiet, every_s=5.0):
    last_print = time.monotonic()
    warned = False
    while True:
        await asyncio.sleep(1.0)
        hub.publish_status()
        if quiet or time.monotonic() - last_print < every_s:
            continue
        last_print = time.monotonic()
        s = hub.status()
        print(f"[{time.strftime('%H:%M:%S')}] {s['source']} {'connected' if s['connected'] else 'NOT connected'} | "
              f"flex/FSR {s['rate']:.1f} samples/s received, {s['lost_rate']:.1f}/s lost | game pages {s['pages']} | "
              f"events sent {s['events_sent']}" + (f", failed {s['events_failed']}" if s['events_failed'] else ""),
              flush=True)
        if s["connected"] and s["received"] and s["rate"] < LOW_RATE and not warned:
            warned = True
            print(f"  Under {LOW_RATE:.0f} samples/s: finger and fist detection will lag (docs/game-bridge.md).",
                  flush=True)


async def _fake_events(q_in, hub, quiet):
    while True:
        kw = await q_in.get()
        if "command" in kw:
            if not quiet:
                print(f"(fake) board command ignored: {kw['command']}", flush=True)
            continue
        hub.info["events_sent"] += 1
        if not quiet:
            t = kw.get("evt_type")
            name = EVT_NAMES.get(t, t) if isinstance(t, int) else t
            args = " ".join(f"{k}={kw[k]}" for k in ("a0", "a1", "a2", "a3") if k in kw)
            print(f"(fake) game event {name} {args}", flush=True)


FINGER_WAIT_S = 2.0       # no finger packet this long after asking -> older firmware: fall back to the raw stream


async def _glove(args, hub, q_in, bc):
    mode = {"stream": "raw"}                   # which packets feed the game: "fingers" or "raw" (never both)

    def to_hub(p):
        hub.sample(p.seq, p.t_ms, (p.flex1, p.flex2, p.flex3, p.flex4), (p.fsr_l, p.fsr_r), p.flags)

    def on_sample(p, _t):
        if mode["stream"] == "raw":
            to_hub(p)

    def on_finger(p, _t):
        if mode["stream"] == "fingers":
            to_hub(p)

    fingers = int(getattr(args, "fingers", 0) or 0)
    while True:
        try:
            async with bc.GloveLink(args.address, on_sample=on_sample, on_finger=on_finger) as g:
                hub.info.update(connected=True)
                hub.rate = RateMeter()                 # new connection (and maybe a new packet counter)
                if fingers:
                    # Finger packets: flex + FSR at a fixed rate with priority over raw samples while the glove is
                    # a mouse (fw ble-finger-priority). The raw stream goes off: the game needs only the fingers.
                    mode["stream"] = "fingers"
                    await g.set_streams(raw=False, finger_hz=fingers)
                    hub.info.update(raw=False, stream=f"fingers {fingers}/s")
                    print(f"Finger packets at {fingers}/s (priority after the mouse), raw stream off.", flush=True)
                else:
                    mode["stream"] = "raw"
                    await g.set_streams(raw=True)      # the Bluetooth mouse stays on; mouse packets stay off
                    hub.info.update(raw=True, stream="raw")
                t_connect = time.monotonic()
                if args.analog in ("on", "off"):
                    await g.write(bytes([bc.CMD_ANALOG, 1 if args.analog == "on" else 0]))
                    hub.info["analog"] = args.analog
                    print(f"FSR clicks + flex scroll/Back: {args.analog}")
                pinger = asyncio.ensure_future(g.ping_loop(1.0)) if args.ping else None
                while not g.gone.is_set():
                    if (mode["stream"] == "fingers" and g.finger_count == 0
                            and time.monotonic() - t_connect > FINGER_WAIT_S):
                        mode["stream"] = "raw"
                        hub.rate = RateMeter()             # the raw stream counts samples, not finger packets
                        await g.set_streams(raw=True, finger_hz=0)
                        hub.info.update(raw=True, stream="raw (board has no finger packets)")
                        print("No finger packets from the board (older firmware): using the raw stream instead.",
                              flush=True)
                    try:
                        kw = await asyncio.wait_for(q_in.get(), 0.5)
                    except asyncio.TimeoutError:
                        continue
                    try:
                        if "command" in kw:
                            await bc.run_command_obj(g, kw["command"])
                        else:
                            seq = await g.game_event(**kw)
                            hub.info["events_sent"] += 1
                            if not args.quiet:
                                print(f"event {kw['evt_type']} seq={seq} sent", flush=True)
                    except Exception as e:             # one failed write must not end the bridge
                        hub.info["events_failed"] += 1
                        print(f"# write failed: {e}", flush=True)
                if pinger:
                    pinger.cancel()
                print("Board disconnected.", flush=True)
        except SystemExit as e:                        # GloveLink exits when it can't find or connect the board
            print(e, flush=True)
        except Exception as e:
            print(f"# Bluetooth error: {e}", flush=True)
        hub.info["connected"] = False
        while not q_in.empty():                        # events while disconnected are lost: count them
            if "command" not in q_in.get_nowait():
                hub.info["events_failed"] += 1
        if getattr(args, "once", False):
            return
        print("Trying again in 3 s (Ctrl+C to stop) ...", flush=True)
        await asyncio.sleep(3.0)


async def run(args, ready=None):
    """The bridge. args: port, address, fake, fake_mode, fake_rate, fake_invert, analog, allow_origin, ping, quiet,
    once. ready(port) is called once the HTTP server listens (tests use port 0)."""
    import ble_control as bc

    loop = asyncio.get_running_loop()
    q_in = asyncio.Queue()
    hub = Hub("fake" if args.fake else "glove")
    fake = None
    if args.fake:
        fake = FakeGlove(hub, mode=args.fake_mode, rate=args.fake_rate, invert=args.fake_invert,
                         time_scale=getattr(args, "fake_time_scale", 1.0))
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), None)
    except OSError as e:
        raise SystemExit(f"Can't listen on 127.0.0.1:{args.port} ({e}). Is another bridge running? "
                         f"Stop it, or use --port.")
    args.port = server.server_address[1]
    server.RequestHandlerClass = make_handler(hub, loop, q_in, args, bc.parse_event, fake)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    what = (f"simulated hand ({args.fake_mode}, {fake.rate:g} samples/s{', inverted' if args.fake_invert else ''})"
            if fake else "glove over Bluetooth")
    print(f"Game bridge, {what}: open http://127.0.0.1:{args.port}/ in Chrome or Edge. Ctrl+C to stop.", flush=True)
    if ready:
        ready(args.port)
    tasks = [asyncio.ensure_future(_status_loop(hub, args.quiet))]
    try:
        if fake:
            tasks.append(asyncio.ensure_future(_fake_events(q_in, hub, args.quiet)))
            await fake.run()
        else:
            await _glove(args, hub, q_in, bc)
    finally:
        hub.closing.set()
        for t in tasks:
            t.cancel()
        if fake:
            fake._cancel_all()
        server.shutdown()
        server.server_close()
