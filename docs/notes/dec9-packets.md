# Dec 9: binary IMU packets + live plot over J-Link RTT

Firmware `fw dec9-v1` and newer (now `dec10-v1`, see `docs/glove-combined.md`) sends one binary packet per 100 Hz sample on **RTT channel 1** ("IMU").
Channel 0 text (banner, `# live`, S1 recording `D,` lines) is unchanged, so RTT Viewer / Logger and
`tools/rtt_to_csv.py` work exactly as before.

## Packet (little-endian, `firmware/src/tf_packet.h`, `tools/tfpacket.py`)

Since fw `dec10-v1` the packet is 42 bytes (type `02`) and also carries the flex sensors, FSRs and battery.
The same bytes go over Bluetooth, one packet per notification. The old 28-byte type `01` is no longer sent.

| off | size | field | notes |
|---|---|---|---|
| 0 | 2 | sync | `A5 5A` |
| 2 | 1 | type | `02` = IMU + analog sample |
| 3 | 1 | flags | bit0 calibrated, bit1 recording, bit2 countdown, bit3 analog valid, bit4 no IMU (sensor missing, IMU fields 0) |
| 4 | 2 | seq | uint16, +1 per sample, wraps |
| 6 | 4 | t_ms | uint32 board time |
| 10 | 12 | ax ay az gx gy gz | int16 raw (8192 LSB/g, 65.5 LSB/dps, gyro bias not removed) |
| 22 | 2 | pitch | int16, 0.01 deg |
| 24 | 2 | roll | int16, 0.01 deg |
| 26 | 8 | flex index, middle, ring, 4th | uint16 raw ADC 0..4095 (Arduino A0..A3) |
| 34 | 4 | FSR left, right | uint16 raw ADC 0..4095 (Arduino A4, A5) |
| 38 | 2 | batt_mv | uint16 battery mV (PMOD2 pin 10 = P014, 10k/10k), 0 = not measured |
| 40 | 2 | crc | CRC-16/CCITT-FALSE over bytes 0..39 |

42 bytes x 100 Hz = 4.2 kB/s. `tfpacket.StreamParser` rebuilds packets from any chunk size using sync + CRC.

## Run it

1. VS Code: **CMake: Delete Cache and Reconfigure** (new file `firmware/src/tf_packet.c`), build, flash.
   The banner says `fw dec10-v1`. Stop debugging (the board keeps running).
2. Close J-Link RTT Viewer (two RTT readers steal each other's data).
3. Once: `pip install pylink-square matplotlib`
4. From the repo folder: `python tools/imu_live.py`
   Keep the sensor still for the 2 s calibration; the plot shows pitch/roll, accel, gyro.
   Close the window: it prints `PASS: N packets, 0 CRC errors, ...`.

Other modes: `--csv run.csv`, `--no-plot -d 60` (stats only), `--demo` (no board),
`--file ch1.bin` (from `JLinkRTTLogger -Device R7FA6E2BB -If SWD -Speed 4000 -RTTChannel 1 ch1.bin`).

The firmware's `# live` line now also shows `pkt=` (packets sent) and `pkt_drop=` (skipped because no PC
program was reading channel 1; that is normal while only RTT Viewer is open).

## Tests (no board)

    cc -I firmware/src tests/test_tf_packet.c firmware/src/tf_packet.c -o test_tf_packet && ./test_tf_packet
    python tests/test_tfpacket.py

The C test prints a golden packet that the Python test checks byte for byte.
