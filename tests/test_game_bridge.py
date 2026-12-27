#!/usr/bin/env python3
"""Tests for tools/game_bridge.py (no board, no bleak).  Run:  python tests/test_game_bridge.py"""
import asyncio
import json
import os
import sys
import threading
import time
import types
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import game_bridge as gb  # noqa: E402


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class TestRateMeter(unittest.TestCase):
    def test_rate_and_losses(self):
        clk = FakeClock()
        m = gb.RateMeter(window_s=2.0, clock=clk)
        seq = 0
        for _ in range(40):                     # 20 samples/s delivered, every 5th of the board's 100 Hz samples
            m.add(seq & 0xFFFF)
            seq += 5
            clk.t += 0.05
        self.assertAlmostEqual(m.rate(), 20.0, delta=0.6)
        self.assertAlmostEqual(m.lost_rate(), 80.0, delta=3.0)
        self.assertEqual(m.lost, 39 * 4)

    def test_seq_wrap_and_repeat(self):
        clk = FakeClock()
        m = gb.RateMeter(clock=clk)
        for s in (65534, 65535, 0, 1):
            m.add(s)
            clk.t += 0.01
        self.assertEqual(m.lost, 0)
        m.add(1)                                # a repeat is not 65535 lost samples
        self.assertEqual(m.lost, 0)


class TestOrigin(unittest.TestCase):
    def test_origins(self):
        self.assertTrue(gb.origin_ok(None, 8765))
        self.assertTrue(gb.origin_ok("null", 8765))
        self.assertTrue(gb.origin_ok("http://127.0.0.1:8765", 8765))
        self.assertTrue(gb.origin_ok("http://localhost:8765", 8765))
        self.assertFalse(gb.origin_ok("http://127.0.0.1:9999", 8765))
        self.assertFalse(gb.origin_ok("https://example.com", 8765))
        self.assertTrue(gb.origin_ok("http://localhost:8000", 8765, ["http://localhost:8000"]))


class TestFakeGlove(unittest.TestCase):
    def test_pulse_bends_and_relaxes(self):
        g = gb.FakeGlove(gb.Hub("fake"), seed=1)
        flex, fsr = g.step(0.01)
        self.assertTrue(all(abs(v - g.OPEN_ADC) < 60 for v in flex), flex)
        g.pulse(fingers=[2], amount=1.0, seconds=10)
        for _ in range(100):
            flex, fsr = g.step(0.01)
        self.assertGreater(flex[2], g.FIST_ADC - 80)
        self.assertLess(flex[0], g.OPEN_ADC + 60)
        g.open_hand()
        for _ in range(100):
            flex, fsr = g.step(0.01)
        self.assertLess(flex[2], g.OPEN_ADC + 60)

    def test_invert(self):
        g = gb.FakeGlove(gb.Hub("fake"), invert=True, seed=2)
        g.pulse(fingers=range(4), amount=1.0, seconds=10)
        for _ in range(100):
            flex, _ = g.step(0.01)
        self.assertTrue(all(v < g.OPEN_ADC + 60 for v in flex), flex)    # bent = low reading

    def test_manual_pad(self):
        g = gb.FakeGlove(gb.Hub("fake"), seed=3)
        g.manual({"pad": "right", "ms": 1000})
        for _ in range(30):
            _, fsr = g.step(0.01)
        self.assertGreater(fsr[1], 2000)
        self.assertLess(fsr[0], 200)

    def test_follow_finger_balloon(self):
        async def go():
            g = gb.FakeGlove(gb.Hub("fake"), seed=4, time_scale=0.02)
            g.rng.random = lambda: 0.99            # never the wrong finger
            g.on_event({"evt_type": "spawn", "a0": 7, "a3": 3})       # ring finger balloon
            peak = [0.0] * 4
            for _ in range(60):
                await asyncio.sleep(0.005)
                g.step(0.005 / 0.02)               # model time runs 50x faster, like the follow timing
                peak = [max(p, b) for p, b in zip(peak, g.bend)]
            g.on_event({"evt_type": "pop", "a0": 7})
            await asyncio.sleep(0.01)
            self.assertNotIn(7, g.tasks)
            return peak
        peak = asyncio.run(go())
        self.assertGreater(peak[2], 0.3, peak)
        self.assertLess(max(peak[0], peak[1], peak[3]), 0.05, peak)

    def test_follow_note_waits_for_the_line(self):
        async def go():
            g = gb.FakeGlove(gb.Hub("fake"), seed=6, time_scale=0.02)
            g.rng.random = lambda: 0.99
            g.rng.uniform = lambda a, b: (a + b) / 2   # no jitter: first bend at 1.0 - 0.12 s
            g.on_event({"evt_type": "spawn", "a0": 3, "a2": 1000, "a3": 11 + 1})   # middle-finger note, 1 s away
            seen = []
            for k in range(80):                    # each 5 ms real step = 0.25 s of model time
                await asyncio.sleep(0.005)
                g.step(0.005 / 0.02)
                seen.append((k * 0.25, g.bend[1]))
            g.on_event({"evt_type": "start"})
            return seen
        seen = asyncio.run(go())
        early = max(b for t, b in seen if t < 0.6)
        self.assertLess(early, 0.05, "bent long before the note reached the line")
        self.assertGreater(max(b for t, b in seen if t < 1.6), 0.3)

    def test_follow_calibration_fist(self):
        g = gb.FakeGlove(gb.Hub("fake"), seed=5)
        g.on_event({"evt_type": "mark", "a0": gb.MARK_CAL_FIST})
        fin, _ = g.targets(time.monotonic())
        self.assertTrue(all(v > 0.9 for v in fin))
        g.on_event({"evt_type": 7, "a0": gb.MARK_CAL_OPEN})          # numeric type works too
        fin, _ = g.targets(time.monotonic())
        self.assertEqual(fin, [0.0] * 4)


class TestHttp(unittest.TestCase):
    """The whole bridge in --fake mode on a free port."""

    @classmethod
    def setUpClass(cls):
        cls.loop = asyncio.new_event_loop()
        ready = threading.Event()
        args = types.SimpleNamespace(port=0, address=None, fake=True, fake_mode="follow", fake_rate=50.0,
                                     fake_invert=False, analog=None, allow_origin=[], ping=False, quiet=True,
                                     once=True)
        cls.args = args

        def runner():
            asyncio.set_event_loop(cls.loop)
            cls.task = cls.loop.create_task(gb.run(args, ready=lambda _p: ready.set()))
            try:
                cls.loop.run_until_complete(cls.task)
            except asyncio.CancelledError:
                pass

        cls.thread = threading.Thread(target=runner, daemon=True)
        cls.thread.start()
        assert ready.wait(5), "bridge did not start"
        cls.base = f"http://127.0.0.1:{args.port}"
        time.sleep(0.3)

    @classmethod
    def tearDownClass(cls):
        cls.loop.call_soon_threadsafe(cls.task.cancel)
        cls.thread.join(5)

    def req(self, path, body=None, origin=None):
        r = urllib.request.Request(self.base + path, data=None if body is None else json.dumps(body).encode(),
                                   method="GET" if body is None else "POST")
        if origin:
            r.add_header("Origin", origin)
        try:
            with urllib.request.urlopen(r, timeout=3) as resp:
                return resp.status, resp.read()
        except urllib.error.HTTPError as e:
            with e:
                return e.code, e.read()

    def test_status(self):
        code, body = self.req("/status")
        s = json.loads(body)
        self.assertEqual(code, 200)
        self.assertEqual(s["source"], "fake")
        self.assertTrue(s["connected"])
        self.assertGreater(s["received"], 0)

    def test_game_page(self):
        code, body = self.req("/", origin="null")
        self.assertEqual(code, 200)
        self.assertIn(b"<title>Balloon Reach</title>", body)

    def test_event_fake_and_bad_requests(self):
        self.assertEqual(self.req("/event", {"type": "spawn", "a0": 1, "a3": 5})[0], 200)
        self.assertEqual(self.req("/fake", {"finger": 1, "ms": 200})[0], 200)
        self.assertEqual(self.req("/event", {"type": "nope"})[0], 400)
        self.assertEqual(self.req("/event", {"type": "pop"}, origin="https://example.com")[0], 403)
        self.assertEqual(self.req("/stream", origin="https://example.com")[0], 403)

    def test_stream(self):
        with urllib.request.urlopen(self.base + "/stream", timeout=3) as resp:
            self.assertEqual(resp.headers.get("Content-Type").split(";")[0], "text/event-stream")
            got_hello = False
            samples = []
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end and len(samples) < 5:
                line = resp.readline().decode().strip()
                if line == "event: hello":
                    got_hello = True
                elif line.startswith("data: [") and got_hello:
                    samples.append(json.loads(line[6:]))
        self.assertTrue(got_hello)
        self.assertEqual(len(samples), 5)
        self.assertEqual(len(samples[0]), 9)                    # seq, t, 4 flex, 2 fsr, flags
        steps = {(b[0] - a[0]) & 0xFFFF for a, b in zip(samples, samples[1:])}
        self.assertEqual(steps, {2})                            # 50 samples/s: every 2nd board sample


class _FakeLink:
    """Stands in for ble_control.GloveLink: records set_streams calls, feeds packets from a script."""
    script = []            # (delay_s, kind, packet) fed after connecting
    calls = []

    def __init__(self, address=None, on_sample=None, on_finger=None, **_):
        self.on_sample, self.on_finger = on_sample, on_finger
        self.gone = asyncio.Event()
        self.finger_count = 0

    async def __aenter__(self):
        asyncio.ensure_future(self._feed())
        return self

    async def __aexit__(self, *exc):
        pass

    async def _feed(self):
        for delay, kind, pkt in self.script:
            await asyncio.sleep(delay)
            if kind == "finger":
                self.finger_count += 1
                self.on_finger(pkt, 0)
            else:
                self.on_sample(pkt, 0)
        await asyncio.sleep(0.3)
        self.gone.set()

    async def set_streams(self, **kw):
        _FakeLink.calls.append(kw)


class TestFingerPackets(unittest.TestCase):
    """The bridge asks for finger packets (priority after the mouse) and falls back to raw samples without them."""

    def run_glove(self, script, fingers=25, wait_s=None):
        import tfpacket as tp
        _FakeLink.script, _FakeLink.calls = script, []
        bc = types.SimpleNamespace(GloveLink=_FakeLink, CMD_ANALOG=0x0C)
        hub = gb.Hub("glove") if hasattr(gb, "Hub") else None
        if hub is None:
            self.skipTest("no Hub class")
        got = []
        hub.sample = lambda seq, t, flex, fsr, flags: got.append((seq, tuple(flex), tuple(fsr)))
        args = types.SimpleNamespace(address=None, analog=None, ping=False, quiet=True, once=True, fingers=fingers)
        old = gb.FINGER_WAIT_S
        gb.FINGER_WAIT_S = wait_s if wait_s is not None else old
        try:
            asyncio.run(gb._glove(args, hub, asyncio.Queue(), bc))
        finally:
            gb.FINGER_WAIT_S = old
        return got, tp

    def test_finger_packets_feed_the_game_raw_ignored(self):
        import tfpacket as tp
        f = tp.FingerPacket(0x09, 7, 1234, 100, 200, 300, 400, 10, 20)
        raw = types.SimpleNamespace(seq=99, t_ms=1, flex1=1, flex2=1, flex3=1, flex4=1, fsr_l=1, fsr_r=1, flags=0)
        got, _ = self.run_glove([(0.01, "finger", f), (0.01, "raw", raw), (0.01, "finger", f._replace(seq=8))])
        self.assertEqual(_FakeLink.calls[0], {"raw": False, "finger_hz": 25})
        self.assertEqual(got, [(7, (100, 200, 300, 400), (10, 20)), (8, (100, 200, 300, 400), (10, 20))])

    def test_falls_back_to_raw_on_old_firmware(self):
        raw = types.SimpleNamespace(seq=5, t_ms=1, flex1=1, flex2=2, flex3=3, flex4=4, fsr_l=5, fsr_r=6, flags=0)
        got, _ = self.run_glove([(0.2, "raw", raw), (0.6, "raw", raw._replace(seq=6) if hasattr(raw, "_replace")
                                                    else types.SimpleNamespace(**{**vars(raw), "seq": 6}))],
                                wait_s=0.1)
        self.assertEqual(_FakeLink.calls[-1], {"raw": True, "finger_hz": 0})
        self.assertIn((6, (1, 2, 3, 4), (5, 6)), got)

    def test_fingers_zero_keeps_the_old_raw_stream(self):
        raw = types.SimpleNamespace(seq=5, t_ms=1, flex1=1, flex2=2, flex3=3, flex4=4, fsr_l=5, fsr_r=6, flags=0)
        got, _ = self.run_glove([(0.01, "raw", raw)], fingers=0)
        self.assertEqual(_FakeLink.calls, [{"raw": True}])
        self.assertEqual(got, [(5, (1, 2, 3, 4), (5, 6))])

    def test_packet_round_trip(self):
        import tfpacket as tp
        f = tp.FingerPacket(0x29, 513, 0xABCDEF, 0, 4095, 1234, 2048, 7, 3999)
        b = tp.pack_finger(f)
        self.assertEqual(len(b), tp.SMALL_LEN)
        # bytes produced by the firmware's tf_finger_pack() for the same values (branch ble-finger-priority)
        self.assertEqual(b.hex(), FW_FINGER_HEX)
        self.assertEqual(tp.split_notification(b), [f])


FW_FINGER_HEX = "a55a07290102efcdab00f0ffd2048007f0f908ab"


if __name__ == "__main__":
    unittest.main(verbosity=2)
