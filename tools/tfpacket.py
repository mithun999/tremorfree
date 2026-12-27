"""TremorFree binary sample packet: 42 bytes, little-endian (C side: firmware/src/tf_packet.h).

    off size field
     0   2   sync      0xA5 0x5A
     2   1   type      0x02 = IMU + analog sample (0x01 was the old 28-byte IMU-only packet)
     3   1   flags     bit0 calibrated, bit1 recording a segment, bit2 countdown, bit3 analog valid,
                       bit4 no IMU (sensor missing: ax..roll are 0)
     4   2   seq       uint16, +1 per 100 Hz sample, wraps
     6   4   t_ms      uint32, board time in ms
    10  12   ax ay az gx gy gz   int16 raw counts (8192 LSB/g, 65.5 LSB/dps, gyro bias NOT removed)
    22   2   pitch     int16, 0.01 deg
    24   2   roll      int16, 0.01 deg
    26   8   flex1..flex4  uint16 raw ADC 0..4095 (index, middle, ring, 4th finger; Arduino A0..A3)
    34   4   fsr_l, fsr_r  uint16 raw ADC 0..4095 (Arduino A4, A5)
    38   2   batt_mv   uint16 battery voltage in mV, 0 = not measured
    40   2   crc       CRC-16/CCITT-FALSE over bytes 0..39

Shared by tools/imu_live.py (RTT) and tools/ble_receiver.py (BLE, one packet per notification).

fw dec13-v1 adds a 38-byte processed-output packet (type 0x03) on RTT channel 2 "OUT": tremor filter input and
output (float32), mouse report, CPU cycles. See OUT_* / unpack_out / OutStreamParser below and firmware/src/tf_packet.h.
StreamParser takes bytes in chunks of any size and finds packets again by the sync bytes and the CRC.
Standard library only.
"""

import struct
from collections import namedtuple

SYNC = b"\xA5\x5A"
TYPE_SAMPLE = 0x02
PKT_LEN = 42
FLAG_CALIBRATED = 0x01
FLAG_RECORDING = 0x02
FLAG_COUNTDOWN = 0x04
FLAG_ANALOG = 0x08
FLAG_NO_IMU = 0x10
FLAG_ACCEL_8G = 0x20     # accel counts are 4096 LSB/g (fw dec15-rehab-v1 and later), else 8192
ADC_MAX = 4095

ACCEL_LSB_PER_G = 8192.0
GYRO_LSB_PER_DPS = 65.5

_BODY = struct.Struct("<2sBBHI6hhh4H2HH")      # 40 bytes, CRC follows
assert _BODY.size + 2 == PKT_LEN

ImuPacket = namedtuple("ImuPacket",
                       "flags seq t_ms ax ay az gx gy gz pitch_cdeg roll_cdeg "
                       "flex1 flex2 flex3 flex4 fsr_l fsr_r batt_mv",
                       defaults=(0, 0, 0, 0, 0, 0, 0))


def crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR)."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def pack(p):
    """ImuPacket -> 42 bytes (used by the demo source and the tests)."""
    body = _BODY.pack(SYNC, TYPE_SAMPLE, p.flags, p.seq & 0xFFFF, p.t_ms & 0xFFFFFFFF,
                      p.ax, p.ay, p.az, p.gx, p.gy, p.gz, p.pitch_cdeg, p.roll_cdeg,
                      p.flex1, p.flex2, p.flex3, p.flex4, p.fsr_l, p.fsr_r, p.batt_mv)
    return body + struct.pack("<H", crc16(body))


def unpack(buf):
    """42 bytes -> ImuPacket, or None if the sync, type or CRC is wrong."""
    if len(buf) != PKT_LEN or buf[0:2] != SYNC or buf[2] != TYPE_SAMPLE:
        return None
    if crc16(buf[:PKT_LEN - 2]) != struct.unpack_from("<H", buf, PKT_LEN - 2)[0]:
        return None
    return ImuPacket(*_BODY.unpack_from(buf)[2:])


# ---------------------------------------------------------------- processed-output packet (RTT channel 2)
OUT_TYPE = 0x03
OUT_LEN = 38
OUT_FLAG_RESTART = 0x01     # filter restarted at this sample
OUT_FLAG_IMU = 0x02         # angles valid
OUT_FLAG_SEND = 0x04        # cursor_update() asked to send this report
OUT_FLAG_ANALOG = 0x08
OUT_FLAG_STILL = 0x10       # hand at rest (still= on the board's # live line), PR 14 firmware and later
OUT_FLAG_CLUTCH = 0x20      # clutch held
OUT_FLAG_STOPPED = 0x40     # mouse stopped (double press S1) or safety stop
METHOD_NAMES = ("none", "ma", "bw", "kf", "wflc")

_OUT_BODY = struct.Struct("<2sBBBBHI4fBbbbHH")    # 36 bytes, CRC follows
assert _OUT_BODY.size + 2 == OUT_LEN

OutPacket = namedtuple("OutPacket", "flags method seq t_ms pitch_in roll_in pitch_out roll_out "
                                    "buttons dx dy wheel filt_cyc cursor_cyc inject", defaults=(0,))
# inject (byte 5, was reserved 0): tremor test sine frequency in 0.1 Hz, 0 = off (keys j / J / n, Dec 15 fw).


def pack_out(p):
    body = _OUT_BODY.pack(SYNC, OUT_TYPE, p.flags, p.method, p.inject, p.seq & 0xFFFF, p.t_ms & 0xFFFFFFFF,
                          p.pitch_in, p.roll_in, p.pitch_out, p.roll_out, p.buttons, p.dx, p.dy, p.wheel,
                          p.filt_cyc, p.cursor_cyc)
    return body + struct.pack("<H", crc16(body))


def unpack_out(buf):
    """38 bytes -> OutPacket, or None if the sync, type or CRC is wrong."""
    if len(buf) != OUT_LEN or buf[0:2] != SYNC or buf[2] != OUT_TYPE:
        return None
    if crc16(buf[:OUT_LEN - 2]) != struct.unpack_from("<H", buf, OUT_LEN - 2)[0]:
        return None
    v = _OUT_BODY.unpack_from(buf)
    return OutPacket(v[2], v[3], *v[5:], v[4])


class StreamParser:
    """Feed it bytes as they arrive; it returns whole, CRC-checked packets.

    Counters:
      packets     good packets
      crc_errors  a sync + type was found but the CRC failed (a damaged packet)
      junk_bytes  bytes skipped while looking for a sync (0 on a clean RTT link)
      lost        packets missing according to the sequence number
      resets      the board restarted (time went backwards)
    """

    pkt_len = PKT_LEN
    _unpack = staticmethod(unpack)

    def __init__(self):
        self._buf = bytearray()
        self.packets = 0
        self.crc_errors = 0
        self.junk_bytes = 0
        self.lost = 0
        self.resets = 0
        self._last = None

    def feed(self, data):
        self._buf += data
        out = []
        buf = self._buf
        while True:
            i = buf.find(SYNC)
            if i < 0:
                keep = 1 if buf.endswith(SYNC[:1]) else 0
                self.junk_bytes += len(buf) - keep
                del buf[:len(buf) - keep]
                break
            if i > 0:
                self.junk_bytes += i
                del buf[:i]
            n = self.pkt_len
            if len(buf) < n:
                break
            pkt = self._unpack(bytes(buf[:n]))
            if pkt is None:
                self.crc_errors += 1
                del buf[:1]
                continue
            del buf[:n]
            self._count(pkt)
            out.append(pkt)
        return out

    def _count(self, pkt):
        self.packets += 1
        last = self._last
        if last is not None:
            if pkt.t_ms < last.t_ms:
                self.resets += 1
            else:
                gap = (pkt.seq - last.seq - 1) & 0xFFFF
                if gap < 0x8000:
                    self.lost += gap
        self._last = pkt


class OutStreamParser(StreamParser):
    """Same as StreamParser, for the 38-byte output packets of RTT channel 2."""
    pkt_len = OUT_LEN
    _unpack = staticmethod(unpack_out)


OUT_CSV_HEADER = list(OutPacket._fields)


def accel_lsb_per_g(flags):
    """Accelerometer counts per g for a packet with these flags."""
    return ACCEL_LSB_PER_G / 2.0 if flags & FLAG_ACCEL_8G else ACCEL_LSB_PER_G


def to_units(p):
    """Raw packet -> dict in g, deg/s (bias not removed) and deg."""
    lsb = accel_lsb_per_g(p.flags)
    return {
        "t_s": p.t_ms / 1000.0,
        "ax_g": p.ax / lsb, "ay_g": p.ay / lsb, "az_g": p.az / lsb,
        "gx_dps": p.gx / GYRO_LSB_PER_DPS, "gy_dps": p.gy / GYRO_LSB_PER_DPS, "gz_dps": p.gz / GYRO_LSB_PER_DPS,
        "pitch_deg": p.pitch_cdeg / 100.0, "roll_deg": p.roll_cdeg / 100.0,
        "flex": (p.flex1, p.flex2, p.flex3, p.flex4), "fsr": (p.fsr_l, p.fsr_r),
        "batt_v": p.batt_mv / 1000.0,
    }


# ---------------------------------------------------------------- Bluetooth mouse / pong packets (20 bytes)
# Only sent on IMU Data after a tool asked for them over the Control characteristic (tools/ble_control.py).
# Layouts: firmware/src/tf_packet.h. One packet per notification.
MOUSE_TYPE = 0x04
PONG_TYPE = 0x05
ML_TYPE = 0x06               # rehab score, once per scored 2 s window (firmware/src/ml_score.c)
FINGER_TYPE = 0x07           # flex + FSR at a set rate, priority over raw samples (CMD_SET byte 3)
HIST_TYPE = 0x08             # one saved round of the session history (CMD_SESSION 00), 70 bytes
HIST_LEN = 70
SMALL_LEN = 20
MOUSE_FLAG_HID = 0x01        # the same report also went to the PC as a Bluetooth mouse (HID) report
MOUSE_FLAG_RAW = 0x02        # the raw sample stream was on
MOUSE_FLAG_LATCHED = 0x04    # a short press was held for this report
PONG_FLAG_HID = 0x01
PONG_FLAG_RAW = 0x02
PONG_FLAG_ECHO = 0x08

_MOUSE_BODY = struct.Struct("<2sBBHIBBBbbbH")    # 18 bytes, CRC follows
_PONG_BODY = struct.Struct("<2sBBHIHHHH")         # 18 bytes
_ML_BODY = struct.Struct("<2sBBHIHBBHH")         # 18 bytes
assert _MOUSE_BODY.size + 2 == SMALL_LEN and _PONG_BODY.size + 2 == SMALL_LEN and _ML_BODY.size + 2 == SMALL_LEN

MousePacket = namedtuple("MousePacket", "flags seq t_ms span_ms board_ms buttons dx dy wheel conn_intv")
PongPacket = namedtuple("PongPacket", "flags ping_id t_rx_ms hold_ms conn_intv mtu mouse_sent")
MlPacket = namedtuple("MlPacket", "windows t_ms p_healthy index step_us_max")
# Same field names as ImuPacket for the finger values, so code reading flex / FSR takes either. seq counts finger
# packets (consecutive), t_ms is 24-bit on the wire (wraps after 4.66 h).
FingerPacket = namedtuple("FingerPacket", "flags seq t_ms flex1 flex2 flex3 flex4 fsr_l fsr_r")


def pack_finger(p):
    v = (p.flex1, p.flex2, p.flex3, p.flex4, p.fsr_l, p.fsr_r)
    b = bytearray(SYNC + bytes([FINGER_TYPE, p.flags & 0xFF]) + struct.pack("<H", p.seq & 0xFFFF)
                  + (p.t_ms & 0xFFFFFF).to_bytes(3, "little"))
    for i in range(3):
        a, c = v[2 * i] & 0xFFF, v[2 * i + 1] & 0xFFF
        b += bytes([a & 0xFF, (a >> 8) | ((c & 0x0F) << 4), c >> 4])
    return bytes(b) + struct.pack("<H", crc16(bytes(b)))


def _unpack_finger(buf):
    v = []
    for i in range(3):
        b0, b1, b2 = buf[9 + 3 * i:12 + 3 * i]
        v += [b0 | ((b1 & 0x0F) << 8), (b1 >> 4) | (b2 << 4)]
    return FingerPacket(buf[3], struct.unpack_from("<H", buf, 4)[0], int.from_bytes(buf[6:9], "little"), *v)


def pack_mouse(p):
    body = _MOUSE_BODY.pack(SYNC, MOUSE_TYPE, p.flags, p.seq & 0xFFFF, p.t_ms & 0xFFFFFFFF, p.span_ms, p.board_ms,
                            p.buttons, p.dx, p.dy, p.wheel, p.conn_intv)
    return body + struct.pack("<H", crc16(body))


def pack_pong(p):
    body = _PONG_BODY.pack(SYNC, PONG_TYPE, p.flags, p.ping_id & 0xFFFF, p.t_rx_ms & 0xFFFFFFFF, p.hold_ms,
                           p.conn_intv, p.mtu, p.mouse_sent & 0xFFFF)
    return body + struct.pack("<H", crc16(body))


def unpack_small(buf):
    """20 bytes -> MousePacket, PongPacket, MlPacket or FingerPacket, or None."""
    if len(buf) != SMALL_LEN or buf[0:2] != SYNC or buf[2] not in (MOUSE_TYPE, PONG_TYPE, ML_TYPE, FINGER_TYPE):
        return None
    if crc16(buf[:SMALL_LEN - 2]) != struct.unpack_from("<H", buf, SMALL_LEN - 2)[0]:
        return None
    if buf[2] == FINGER_TYPE:
        return _unpack_finger(buf)
    if buf[2] == MOUSE_TYPE:
        v = _MOUSE_BODY.unpack_from(buf)
        return MousePacket(v[2], *v[3:])
    if buf[2] == FINGER_TYPE:
        return _unpack_finger(buf)
    if buf[2] == ML_TYPE:
        v = _ML_BODY.unpack_from(buf)
        return MlPacket(windows=v[3], t_ms=v[4], p_healthy=v[5] / 1000.0, index=v[6], step_us_max=v[8])
    v = _PONG_BODY.unpack_from(buf)
    return PongPacket(v[2], *v[3:])


# Session history record (firmware/src/session_log.h, version 1), already scaled to plain units. None = not measured.
HistoryRecord = namedtuple("HistoryRecord", "left round patient unix_s board_ms duration_s level game_round popped "
                           "missed reaction_ms jitter_px rehab_index rehab_windows pitch_range_deg roll_range_deg "
                           "tremor_dps tremor_hz ang_acc_dps2 gyro_dps game_s complete has_ml has_clock piano manual")
_HIST_REC = struct.Struct("<HBBHHIIHBBHHHHBBHHHHHHHH16s")


def unpack_hist(buf):
    """70 bytes -> HistoryRecord, or None (bad sync, type, CRC or record)."""
    if len(buf) != HIST_LEN or buf[0:2] != SYNC or buf[2] != HIST_TYPE:
        return None
    if crc16(buf[:HIST_LEN - 2]) != struct.unpack_from("<H", buf, HIST_LEN - 2)[0]:
        return None
    rec = buf[4:68]
    if crc16(rec[:62]) != struct.unpack_from("<H", rec, 62)[0]:
        return None
    (magic, ver, flags, rnd, pat, unix_s, board_ms, dur, lvl, grnd, pop, mis, rt, jit, idx, _r, nwin, pr, rr,
     trem, f, acc, gyro, gs, _res) = _HIST_REC.unpack_from(rec)
    if magic != 0x4C53 or ver != 1:
        return None
    ml = bool(flags & 0x02)
    return HistoryRecord(buf[3], rnd, pat, unix_s if flags & 0x04 else None, board_ms, dur, lvl, grnd, pop, mis,
                         None if rt == 0xFFFF else rt, None if jit == 0xFFFF else jit / 100.0,
                         idx if ml and idx != 0xFF else None, nwin, pr / 10.0, rr / 10.0,
                         trem / 100.0 if ml else None, f / 100.0 if ml else None, acc if ml else None,
                         gyro / 100.0 if ml else None, gs, bool(flags & 0x01), ml, bool(flags & 0x04),
                         bool(flags & 0x08), bool(flags & 0x10))


def split_notification(data):
    """One IMU Data notification -> list of packets of any type (samples 0x02, out 0x03, mouse 0x04, pong 0x05).

    Every packet starts at a notification boundary or right after another packet (the board never splits these
    unless the MTU is below 45, which only affects 42-byte samples). Unknown or damaged bytes are skipped."""
    out = []
    i = 0
    n = len(data)
    lens = {TYPE_SAMPLE: (PKT_LEN, unpack), OUT_TYPE: (OUT_LEN, unpack_out),
            MOUSE_TYPE: (SMALL_LEN, unpack_small), PONG_TYPE: (SMALL_LEN, unpack_small), ML_TYPE: (SMALL_LEN, unpack_small),
            FINGER_TYPE: (SMALL_LEN, unpack_small), HIST_TYPE: (HIST_LEN, unpack_hist)}
    while i + 3 <= n:
        if data[i:i + 2] != SYNC or data[i + 2] not in lens:
            i += 1
            continue
        ln, fn = lens[data[i + 2]]
        p = fn(bytes(data[i:i + ln])) if i + ln <= n else None
        if p is None:
            i += 1
            continue
        out.append(p)
        i += ln
    return out
