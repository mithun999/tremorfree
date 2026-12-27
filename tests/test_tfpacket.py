#!/usr/bin/env python3
"""Tests for tools/tfpacket.py.  Run:  python tests/test_tfpacket.py

GOLDEN is printed by tests/test_tf_packet.c from the firmware's own firmware/src/tf_packet.c, so passing here
means the C sender and this receiver agree byte for byte.
"""
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tfpacket as tp  # noqa: E402

GOLDEN = bytes.fromhex("a55a0203efbe78563412002000e000108f0271fd00802efb4f460000d2040008ff0f11009f0f930f8773")
GOLDEN_PKT = tp.ImuPacket(0x03, 0xBEEF, 0x12345678, 8192, -8192, 4096, 655, -655, -32768, -1234, 17999,
                          0, 1234, 2048, 4095, 17, 3999, 3987)


def make(n, start_seq=0):
    return [tp.ImuPacket(1 | tp.FLAG_ANALOG, (start_seq + i) & 0xFFFF, 1000 + 10 * i, i, -i, 8192, 3 * i, 0, -5,
                         i, -i, i % 4096, 4095 - i % 4096, 2000, 0, 7 * i % 4096, 100, 3900)
            for i in range(n)]


class TestPacket(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(tp.crc16(b"123456789"), 0x29B1)

    def test_golden_matches_c(self):
        self.assertEqual(tp.unpack(GOLDEN), GOLDEN_PKT)
        self.assertEqual(tp.pack(GOLDEN_PKT), GOLDEN)

    def test_every_bit_flip_detected(self):
        for bit in range(tp.PKT_LEN * 8):
            b = bytearray(GOLDEN)
            b[bit // 8] ^= 1 << (bit % 8)
            self.assertIsNone(tp.unpack(bytes(b)), bit)

    def test_stream_any_chunk_size(self):
        pkts = make(500, start_seq=65400)          # crosses the uint16 wrap
        data = b"".join(tp.pack(p) for p in pkts)
        for chunk in (1, 7, 20, 42, 1000):
            sp = tp.StreamParser()
            got = []
            for i in range(0, len(data), chunk):
                got += sp.feed(data[i:i + chunk])
            self.assertEqual(got, pkts, chunk)
            self.assertEqual((sp.crc_errors, sp.junk_bytes, sp.lost), (0, 0, 0), chunk)

    def test_lost_and_corrupt(self):
        pkts = make(100)
        raw = [bytearray(tp.pack(p)) for p in pkts]
        raw[10][15] ^= 0x40                          # damaged packet
        del raw[50:53]                               # 3 skipped packets (RTT buffer full)
        data = b"junk" + b"".join(raw)
        sp = tp.StreamParser()
        got = []
        rnd = random.Random(1)
        i = 0
        while i < len(data):
            n = rnd.randint(1, 40)
            got += sp.feed(data[i:i + n])
            i += n
        self.assertEqual(len(got), 96)
        self.assertEqual(sp.crc_errors, 1)
        self.assertEqual(sp.lost, 4)                 # the damaged one + the 3 skipped
        self.assertEqual(sp.junk_bytes, 4 + tp.PKT_LEN - 1)

    def test_board_reset(self):
        sp = tp.StreamParser()
        sp.feed(b"".join(tp.pack(p) for p in make(5, 100)))
        sp.feed(b"".join(tp.pack(p._replace(t_ms=p.t_ms - 900)) for p in make(5)))
        self.assertEqual((sp.packets, sp.resets, sp.lost), (10, 1, 0))


# Printed by tests/test_tremor_filter.c ("golden tf_out") from the firmware's firmware/src/tf_packet.c.
GOLDEN_OUT = bytes.fromhex("a55a03070300efbe7856341200004441000060c000004041000050c009fb07ff410136000dd2")
GOLDEN_OUT_PKT = tp.OutPacket(0x07, 3, 0xBEEF, 0x12345678, 12.25, -3.5, 12.0, -3.25, 0x09, -5, 7, -1, 321, 54)


class TestOutPacket(unittest.TestCase):
    def test_golden_matches_c(self):
        self.assertEqual(tp.unpack_out(GOLDEN_OUT), GOLDEN_OUT_PKT)
        self.assertEqual(tp.pack_out(GOLDEN_OUT_PKT), GOLDEN_OUT)

    def test_stream_mixed_with_junk(self):
        sp = tp.OutStreamParser()
        data = b"xx" + b"".join(tp.pack_out(GOLDEN_OUT_PKT._replace(seq=i)) for i in range(20)) + b"\xa5"
        got = []
        for i in range(0, len(data), 7):
            got += sp.feed(data[i:i + 7])
        self.assertEqual([p.seq for p in got], list(range(20)))
        self.assertEqual((sp.crc_errors, sp.lost), (0, 0))


# Same bytes as tests/test_tf_packet.c (firmware/src/tf_packet.c tf_mouse_pack / tf_pong_pack).
GOLDEN_MOUSE = bytes.fromhex("a55a0405070040e201000a0301fb06ff0600aeba")
GOLDEN_MOUSE_PKT = tp.MousePacket(5, 7, 123456, 10, 3, 1, -5, 6, -1, 6)
GOLDEN_PONG = bytes.fromhex("a55a05092a009f86010002000600f700e803534a")
GOLDEN_PONG_PKT = tp.PongPacket(9, 42, 99999, 2, 6, 247, 1000)


class TestSmallPackets(unittest.TestCase):
    def test_golden_matches_c(self):
        self.assertEqual(tp.unpack_small(GOLDEN_MOUSE), GOLDEN_MOUSE_PKT)
        self.assertEqual(tp.pack_mouse(GOLDEN_MOUSE_PKT), GOLDEN_MOUSE)
        self.assertEqual(tp.unpack_small(GOLDEN_PONG), GOLDEN_PONG_PKT)
        self.assertEqual(tp.pack_pong(GOLDEN_PONG_PKT), GOLDEN_PONG)

    def test_split_mixed_notification(self):
        sample = tp.pack(tp.ImuPacket(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11))
        got = tp.split_notification(b"\x00" + GOLDEN_MOUSE + sample + GOLDEN_PONG)
        self.assertEqual([type(p).__name__ for p in got], ["MousePacket", "ImuPacket", "PongPacket"])
        bad = bytearray(GOLDEN_MOUSE)
        bad[13] ^= 1
        self.assertEqual(tp.split_notification(bytes(bad)), [])


if __name__ == "__main__":
    unittest.main()
