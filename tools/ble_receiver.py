#!/usr/bin/env python3
"""Receive TremorFree MPU-6050 data over Bluetooth LE from the BGK-RA6E2 + DA14531 Pmod.

Install once:   pip install bleak
Run:            python ble_receiver.py                  (find "TremorFree", print 1 line per second)
                python ble_receiver.py --csv run1.csv   (also save every sample to a CSV file)
                python ble_receiver.py --print-all      (print every sample as a FlexPlay "M" line)
                python ble_receiver.py --scan           (just list nearby Bluetooth LE devices)
                python ble_receiver.py --selftest       (check the packet decoder, no Bluetooth needed)

Packet: 42-byte tf_packets, up to 5 back to back per notification (format in tools/tfpacket.py and firmware/src/tf_packet.h):
IMU raw + pitch/roll + 4 flex + 2 FSR (raw ADC 0..4095) + battery mV, CRC-16 checked.
With an MTU below 45 the board splits each packet over several notifications (joined again here).
"""

import argparse
import asyncio
import csv
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tfpacket as tp  # noqa: E402

DEVICE_NAME = "TremorFree"
IMU_SERVICE_UUID = "6e7f0001-a5c4-4b8e-9c41-3f2d7a1b5c90"
IMU_DATA_UUID = "6e7f0002-a5c4-4b8e-9c41-3f2d7a1b5c90"

CSV_HEADER = ["seq", "t_ms", "flags", "ax", "ay", "az", "gx", "gy", "gz", "pitch_cdeg", "roll_cdeg",
              "flex1", "flex2", "flex3", "flex4", "fsr_l", "fsr_r", "batt_mv", "pc_time_s"]


def m_line(p):
    """Same text format as the board's RTT output and SSRP_Flexplay (temp is not sent: 0)."""
    body = f"M,{p.seq},{p.t_ms}.000,{p.ax},{p.ay},{p.az},{p.gx},{p.gy},{p.gz},0,0"
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"{body}*{cs:02X}"


class Stats:
    def __init__(self):
        self.parser = tp.StreamParser()   # CRC check, lost count from seq
        self.notifications = 0
        self.window_start = time.monotonic()
        self.window_packets = 0
        self.last = None

    @property
    def samples(self):
        return self.parser.packets

    def add(self, data):
        """One notification -> list of good packets (normally exactly one)."""
        self.notifications += 1
        pkts = self.parser.feed(data)
        self.window_packets += len(pkts)
        if pkts:
            self.last = pkts[-1]
        return pkts

    def report_if_due(self):
        now = time.monotonic()
        dt = now - self.window_start
        if dt < 1.0 or self.last is None:
            return
        p = self.last
        u = tp.to_units(p)
        imu = "no IMU" if p.flags & tp.FLAG_NO_IMU else \
            f"pitch {u['pitch_deg']:+6.1f} roll {u['roll_deg']:+6.1f} deg"
        analog = ""
        if p.flags & tp.FLAG_ANALOG:
            analog = (f" | flex {p.flex1:4d} {p.flex2:4d} {p.flex3:4d} {p.flex4:4d}"
                      f" fsr {p.fsr_l:4d} {p.fsr_r:4d} | batt {p.batt_mv / 1000:.2f} V")
        print(f"{self.window_packets / dt:6.1f} samples/s  lost {self.parser.lost:5d}  "
              f"CRC err {self.parser.crc_errors} | {imu}{analog}", flush=True)
        self.window_start = now
        self.window_packets = 0


async def scan():
    from bleak import BleakScanner
    print("Scanning for 5 s ...")
    devices = await BleakScanner.discover(timeout=5.0, return_adv=True)
    for dev, adv in devices.values():
        name = adv.local_name or dev.name or "?"
        mark = "   <-- TremorFree board" if name == DEVICE_NAME else ""
        print(f"{dev.address}  rssi {adv.rssi:4d}  {name}{mark}")


# Ctrl+C sets this flag; the receive loop sees it within 0.2 s, switches notifications off and disconnects,
# so the CSV and the summary are complete. (A KeyboardInterrupt inside asyncio/bleak on Windows can leave the
# Bluetooth connection half-closed and the script hanging.) A second Ctrl+C quits at once.
QUIT = threading.Event()


def _on_sigint(_sig, _frame):
    if QUIT.is_set():
        print("\nSecond Ctrl+C: quitting now.", flush=True)
        os._exit(130)
    QUIT.set()
    print("\nCtrl+C: stopping (press again to quit at once)...", flush=True)


async def run(args):
    from bleak import BleakClient, BleakScanner

    if args.address:
        target = args.address
        print(f"Connecting to {target} ...")
    else:
        print(f'Looking for "{DEVICE_NAME}" (up to 15 s) ...')
        target = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=15.0)
        if target is None:
            print(f'Not found. Is LED2 blinking slowly (advertising)? Try: python {sys.argv[0]} --scan')
            return 1
        print(f"Found {target.address}, connecting ...")

    csv_file = None
    writer = None
    if args.csv:
        csv_file = open(args.csv, "w", newline="")
        writer = csv.writer(csv_file)
        writer.writerow(CSV_HEADER)

    stats = Stats()
    disconnected = asyncio.Event()

    def on_disconnect(_client):
        disconnected.set()

    def on_notify(_char, data: bytearray):
        crc_before = stats.parser.crc_errors
        pkts = stats.add(bytes(data))       # a small MTU splits a packet over several notifications
        if stats.parser.crc_errors != crc_before:
            print(f"# CRC error near notification ({len(data)} bytes): {bytes(data).hex()}")
        if not pkts:
            return
        pc_t = time.time()
        for p in pkts:
            if writer:
                writer.writerow([p.seq, p.t_ms, p.flags, *p[3:], f"{pc_t:.3f}"])   # same order as CSV_HEADER
            if args.print_all:
                print(m_line(p))
        if not args.print_all:
            stats.report_if_due()

    try:
        async with BleakClient(target, disconnected_callback=on_disconnect) as client:
            print(f"Connected. MTU {client.mtu_size}. Switching notifications on (Ctrl+C to stop) ...")
            if client.mtu_size and client.mtu_size < tp.PKT_LEN + 3:
                print(f"# Note: MTU {client.mtu_size} is small; the board splits each {tp.PKT_LEN}-byte packet "
                      "over several notifications and may drop some at 100 Hz.")
            await client.start_notify(IMU_DATA_UUID, on_notify)
            start = time.monotonic()
            while not disconnected.is_set() and not QUIT.is_set():
                if args.seconds and time.monotonic() - start >= args.seconds:
                    break
                await asyncio.sleep(0.2)
            if disconnected.is_set():
                print("Board disconnected.")
            else:
                try:
                    await asyncio.wait_for(client.stop_notify(IMU_DATA_UUID), timeout=3.0)
                except Exception as e:      # board already gone etc.: still disconnect and print the summary
                    print("# stop_notify:", e)
    finally:
        if csv_file:
            csv_file.close()
            print(f"Saved {stats.samples} samples to {args.csv}")

    sp = stats.parser
    print(f"Total: {sp.packets} samples in {stats.notifications} notifications, {sp.lost} lost (gaps in seq), "
          f"{sp.crc_errors} CRC errors.")
    return 0


def selftest():
    pkts = [tp.ImuPacket(tp.FLAG_CALIBRATED | tp.FLAG_ANALOG, (65534 + i) & 0xFFFF, 1000 + 10 * i,
                         1, -2, 8192, 4, -5, 6, 100, -200, 10, 20, 30, 40, 4095, 0, 3900) for i in range(4)]
    st = Stats()
    for i, p in enumerate(pkts):
        if i == 2:
            continue                                 # one notification lost
        got = st.add(tp.pack(p))
        assert got == [p], got
    assert st.parser.lost == 1, st.parser.lost
    bad = bytearray(tp.pack(pkts[0]))
    bad[20] ^= 1
    assert st.add(bytes(bad)) == [] and st.parser.crc_errors == 1
    st2 = Stats()
    data = b"".join(tp.pack(p) for p in pkts)
    got = []
    for i in range(0, len(data), 20):                # 20-byte notifications (MTU 23)
        got += st2.add(data[i:i + 20])
    assert got == pkts and st2.parser.lost == 0, got
    assert m_line(pkts[0]).startswith("M,65534,1000.000,1,-2,8192,4,-5,6,0,0*")
    print("selftest OK")
    return 0


def main():
    p = argparse.ArgumentParser(description="TremorFree Bluetooth LE receiver")
    p.add_argument("--address", help="connect to this address instead of searching by name")
    p.add_argument("--csv", help="save every sample to this CSV file")
    p.add_argument("--print-all", action="store_true", help="print every sample as an M line")
    p.add_argument("--seconds", type=float, default=0, help="stop after this many seconds (0 = until Ctrl+C)")
    p.add_argument("--scan", action="store_true", help="list nearby Bluetooth LE devices and exit")
    p.add_argument("--selftest", action="store_true", help="test the packet decoder and exit")
    args = p.parse_args()

    if args.selftest:
        return selftest()
    signal.signal(signal.SIGINT, _on_sigint)
    try:
        if args.scan:
            asyncio.run(scan())
            return 0
        return asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0


if __name__ == "__main__":
    sys.exit(main())
