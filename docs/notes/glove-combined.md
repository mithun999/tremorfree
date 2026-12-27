# Combined firmware: IMU + flex/FSR + Bluetooth (fw dec10-v1)

This branch is `feat/dec9-packets` (fw dec9-v2: 100 Hz IMU, calibration, pitch/roll, S1 recording, RTT packets)
merged with `feat/ble-gtl` including the BLE start fix from PR #2, plus:

- **Flex sensors, FSRs and battery** read by the ADC every 100 Hz sample (`firmware/src/analog.c`).
- **One packet format for everything:** the 42-byte `tf_packet` (`firmware/src/tf_packet.h`, `tools/tfpacket.py`) goes
  on RTT channel 1 *and* over Bluetooth (up to 5 whole packets back to back per notification), CRC included.
- `tools/ble_receiver.py` and `tools/imu_live.py` read the new packet and print the flex/FSR/battery values.

## Pins

| Value | Board pin | MCU pin | ADC | Wiring |
|---|---|---|---|---|
| Flex index | Arduino A0 | P000 | AN000 | flex from 3.3 V to pin, fixed R from pin to GND (~47k for 25k-flat sensors, ~22k for 10k-flat) |
| Flex middle | Arduino A1 | P001 | AN001 | same |
| Flex ring | Arduino A2 | P002 | AN002 | same |
| Flex 4th finger | Arduino A3 | P004 | AN004 | same |
| FSR left | Arduino A4 | P003 | AN007 | FSR from 3.3 V to pin, 10k from pin to GND |
| FSR right | Arduino A5 | P013 | AN011 | same |
| Battery | PMOD2 pin 10 | P014 | AN012 | battery+ → 10k → pin → 10k → GND (1S Li-ion, max 4.2 V → 2.1 V at the pin). Pin 10, not 9: the kit manual (Figure 4) has pin 9 = P015. 10k, not 100k: the ADC needs a low source resistance |

MPU-6050 stays on PMOD2 (I2C, SCI0), the DA14531 Pmod on PMOD1 (SCI9). Unconnected analog pins read random values.
If the battery divider is not wired yet, set `ANALOG_BATTERY_ENABLE` to 0 in `firmware/src/analog.h` and `batt_mv` is sent as 0.

## Configuration (RASC)

- `configuration.xml` was merged by hand. Only one block differed: **main stack 0x1000** (from dec9, fixes the
  stack overflow after calibration) and **heap 0x2000** (from ble-gtl, needed by the Bluetooth driver). Both are kept.
  SCI0 I2C and SCI9 UART were identical on both sides. `ra_cfg/fsp_cfg/bsp/bsp_cfg.h` matches.
- **The ADC needs no RASC change.** It is driven from the registers in `firmware/src/analog.c` (like the Bluetooth driver
  in `firmware/src/ble`), and the BGK pin configuration already puts A0..A5 in analog mode (P014 is switched to analog in `analog_init()`).
- Nothing to regenerate. If you open RASC anyway: BSP tab → Properties → RA Common should show Main stack `0x1000`
  and Heap `0x2000`; press **Generate Project Content** and `git status` should show no change in `ra_cfg/` or `ra_gen/`.

## Settings at the top of the files

- `firmware/src/hal_entry.c`: `APP_USE_BLE` (1 = Bluetooth on PMOD1; 0 = SCI9 prints M lines like dec9-v2).
- `firmware/src/analog.h`: `ANALOG_BATTERY_ENABLE`, divider ratio.

## Test on the board (about 10 minutes)

1. `git fetch`, `git checkout feat/glove`. VS Code: **CMake: Delete Cache and Reconfigure**
   (new files), build, flash. Both LEDs flash 3 times, RTT channel 0 shows `fw dec10-v1` and `# BLE started`.
   An `# ERROR BLE start failed (code 7 ...)` line means the PR #2 fix is missing.
2. Keep the sensor still: `# CAL gyro_bias_raw=...`, then `# READY`. LED1 blinks slowly, LED2 blinks slowly
   (advertising).
3. The `# live` line (4 per second) now ends with `flex=a,b,c,d fsr=e batt=x.xx V | ble=1 sent=0 drop=0`.
   Bend each flex sensor and press each FSR: the matching number should move (roughly 0..4095).
4. Bluetooth: close RTT Viewer if you want, then `pip install bleak` and `python tools\ble_receiver.py`.
   Expected each second: `~100 samples/s  lost 0  CRC err 0 | pitch ... roll ... | flex ... fsr ... | batt ...`.
   LED2 blinks fast. Tilt the sensor: pitch/roll change. Run 60 s (`--seconds 60`) and check `lost`.
   In the `# live` line `ble=3` means streaming, `drop` must stay 0.
5. RTT path still works: close RTT Viewer, `python tools\imu_live.py --no-plot -d 20` → `PASS`, status lines show flex/FSR.
6. S1 recording is unchanged (`D,` lines on RTT channel 0, `tools/rtt_to_csv.py`).

If step 4 shows `lost` climbing or the `# live` `drop=` growing, Bluetooth cannot carry 100 notifications per
second on that connection; tell us the numbers.

**Timing.** The 100 Hz work (sensor, ADC, packet) runs in the PendSV interrupt started by SysTick, and the main
loop only services Bluetooth. Each notification makes the main loop wait for the DA14531 (UART at 115200: ~19 ms
for 5 packets, plus the next connection event), which used to make the loop miss sensor ticks (fw before
baebdca: 50 Hz; baebdca: ~75 Hz). Now those waits don't touch sampling. Up to 5 packets (210 bytes) go in one
notification, the board asks for a 7.5-15 ms connection interval, and missed ticks (if any) show as `lost`.

**MTU.** One 42-byte packet needs 45-byte MTU. On connect the board asks for MTU 247 itself and RTT prints
`# BLE MTU exchange: ... MTU now N`. If the receiver keeps 23 (20-byte notifications, e.g. nRF Connect on Android
without "Request MTU"), the board splits each packet into 20 + 20 + 2 byte pieces and prints
`# BLE: receiver MTU is small ...`. `ble_receiver.py` joins them, but that is 300 notifications/s, so expect drops.
In nRF Connect the pieces show up as separate values; use Request MTU (247) there for whole packets.

## Tests without a board

    cc -I firmware/src tests/test_tf_packet.c firmware/src/tf_packet.c -o test_tf_packet && ./test_tf_packet
    python tests/test_tfpacket.py
    python tools/ble_receiver.py --selftest
    python tools/imu_live.py --demo --no-plot -d 5

## Memory

Cloud build with ATfE 21.1.1: flash 58 KB, RAM 37.0 of 40 KB (8 KB heap for Bluetooth, 4 KB main stack,
8 KB RTT channel 0, 4 KB RTT channel 1). About 3 KB RAM is left.
