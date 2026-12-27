# Bluetooth streaming bring-up (branch feat/ble-gtl)

> **Combined firmware (fw dec10-v1, `docs/glove-combined.md`):** the notification is now one 42-byte
> `tf_packet` (IMU + pitch/roll + flex + FSR + battery + CRC, `firmware/src/tf_packet.h`) instead of the
> `seq, t_ms, n x 6 int16` layout below, the receiver needs MTU >= 45, and LED2 shows Bluetooth only while
> the board is "ready" or has no sensor. The hardware, boot and troubleshooting sections still apply.

The board reads the MPU-6050 100 times per second and sends the samples over Bluetooth LE through the
DA14531 Pmod. The DA14531 on your Pmod has only a bootloader in its flash, so at every power-up the RA6E2
sends it the Bluetooth firmware over the Pmod's serial lines (Renesas calls this "GTL, boot from host").
You don't need a programmer, a USB-serial adapter or any extra parts.

Everything is still printed over RTT as before (the `M,...` lines), so the wired recording path keeps working.

## 1. Hardware

| What | Where |
|---|---|
| DA14531 Pmod (US159-DA14531EVZ) | **PMOD1** on the BGK-RA6E2, components facing up, Pmod pin 1 to PMOD1 pin 1 |
| Small switch on the DA14531 Pmod | **ON** (this selects "1-wire boot"; the Pmod then joins TX and RX through its own 1 kΩ resistor) |
| MPU-6050 | stays on **PMOD2**, wired as in `docs/mpu6050-bringup.md` |
| BGK jumpers (E3, E35, E36, E37) | leave them as they came (PMOD1 default "SPI/UART") |
| DA16600 Pmod | not used, leave it off the board |

Pins used on PMOD1 (all on the default jumper setting):

| PMOD1 pin | RA6E2 pin | Use |
|---|---|---|
| 2 | P109 (TXD9) | RA → DA14531 data (SCI9 UART, 115200) |
| 3 | P110 (RXD9) | DA14531 → RA data |
| 4 | P111 | "RA ready to receive" (RTS), held low by the code |
| 8 | P005 | DA14531 reset (active low) |
| 5, 6 / 11, 12 | GND, 3.3 V | power |

SCI9 now belongs to the Pmod, so nothing else should be plugged into PMOD1 or the Arduino D11/D12 pins.

## 2. Build and flash

1. In VS Code: open the terminal and run `git fetch` then `git checkout feat/ble-gtl`.
2. Build as usual. `configuration.xml` changed (the heap went from 0 to 8 KB, which the Bluetooth driver needs),
   so the build runs the configurator once. That is expected.
3. Flash and run. The 3 quick flashes of both LEDs mean the new build is running.

## 3. What you should see in J-Link RTT Viewer

Same RTT Viewer settings as before (Control Block = address of `_SEGGER_RTT` from the `.map` file in `build/Debug`).
Within about 3 seconds of reset:

```
# Hello from TremorFree on BGK-RA6E2, built ...
# MPU6050 ready: WHO_AM_I=0x68, +-4 g, +-500 dps, DLPF 44 Hz
# imu columns: M,seq,t_ms,...
# BLE starting: loading the DA14531 over PMOD1 ...
# BLE started (DA14531 running the GTL firmware)
# BLE address XX:XX:XX:XX:XX:XX
# BLE advertising as "TremorFree"
M,0,1234.000,...
M,1,1244.000,...
```

The `M` lines now come 100 times per second and `t_ms` is real time in milliseconds (from the SysTick timer),
so consecutive lines are about 10 ms apart.

LEDs:

| LED | Pattern | Meaning |
|---|---|---|
| LED1 | slow blink (once a second) | sensor working |
| LED1 | fast blink | MPU-6050 not answering (it retries every 2 s) |
| LED2 | off | Bluetooth did not start (see section 6) |
| LED2 | slow blink | advertising, waiting for a phone or PC |
| LED2 | on | connected, notifications not switched on yet |
| LED2 | fast blink | streaming |

## 4. Phone check with nRF Connect (do this first)

1. Install **nRF Connect for Mobile** (Nordic Semiconductor) on Android or iPhone. Turn on Bluetooth (and Location on Android).
2. Open it, tap **Scan**. You should see **TremorFree**. Tap **Connect**. LED2 goes on.
3. Open the service **Unknown Service** with UUID `6e7f0001-a5c4-4b8e-9c41-3f2d7a1b5c90`.
4. Under it, characteristic `6e7f0002-a5c4-4b8e-9c41-3f2d7a1b5c90` has the **Notify** property.
   Tap the icon with three down arrows (Android) or "Subscribe" (iPhone). LED2 starts to blink fast and RTT prints
   `# BLE notifications ON, streaming IMU data`.
5. The value changes all the time, for example `(0x) 2A-00-10-27-00-00-12-00-F0-FF-05-20-...`.
   The first 2 bytes are the sample number (little-endian, so `2A-00` = 42), the next 4 are the board time in ms,
   then 6 numbers of 2 bytes each: ax, ay, az, gx, gy, gz. Lying flat, the az bytes are about `00-20` (8192 = 1 g).
6. Disconnect in the app before trying the PC script (the board takes one connection at a time).

## 5. PC check with Python (Windows, laptop Bluetooth)

1. Install Python 3 from python.org (tick "Add python.exe to PATH").
2. In a terminal: `pip install bleak`
3. In the repo folder: `python tools\ble_receiver.py --selftest` should print `selftest OK`.
4. `python tools\ble_receiver.py` finds the board, connects and prints one line per second:

```
Found XX:XX:XX:XX:XX:XX, connecting ...
Connected. MTU 247. Switching notifications on (Ctrl+C to stop) ...
  99.8 samples/s   25.1 packets/s  lost     0  | t=15230 ms  acc g=(+0.01,-0.02,+1.00)  gyro dps=(   +0.3,   -0.1,   +0.2)
```

Other options:

- `python tools\ble_receiver.py --csv run1.csv` saves every sample (seq, t_ms, ax..gz, PC time).
- `python tools\ble_receiver.py --print-all` prints every sample as an `M,...` line (FlexPlay format, temp = 0).
- `python tools\ble_receiver.py --scan` lists the Bluetooth LE devices the PC can see.

"lost" counts gaps in the sample numbers. 100 samples/s with lost staying at 0 is the Dec 11 target.

## 6. If something goes wrong

**RTT says `# ERROR BLE start failed (code 7, boot stage N, ...)`.** The sensor keeps working, only Bluetooth is off.

| Boot stage | Meaning | Try |
|---|---|---|
| 1 | DA14531 bootloader never answered | Pmod pushed fully into PMOD1, the right way round? Switch ON? Then try 2-wire boot (below) |
| 2 | Bootloader answered but refused the image | Try 2-wire boot (below) |
| 3 or 4 | Transfer or checksum failed | Reseat the Pmod, power cycle (unplug USB), try again |
| 5 | Firmware loaded, but no "ready" message | Try 2-wire boot (below) |

**2-wire boot:** in `firmware/src/ble/cfg/r_ble_cfg.h` change `#define BLE_CFG_HOST_BOOT_MODE (1)` to `(2)`,
set the Pmod switch to **OFF**, rebuild, flash, and **unplug and replug the USB cable** so the Pmod also restarts.

**Phone or PC can't find "TremorFree".** LED2 must be blinking slowly. If it is, close other apps connected to the
board, and on Android make sure Location is on. Power cycle the board.

**Connected but no data.** Notifications are off: tap the three-arrow icon in nRF Connect, or use the Python script
(it switches them on by itself).

**Fewer than 100 samples/s, or "lost" keeps growing.** Look at the watch variables below. The board sends up to 4
samples per packet when the receiver supports a bigger packet size ("MTU" in the script's first line, 247 is good,
23 means one sample per packet). If `g_imu_late` keeps climbing, the main loop is too busy waiting for Bluetooth;
the next step for Dec 11 is to read the MPU-6050's own FIFO so no sample is missed.

**Turn Bluetooth off completely:** set `APP_USE_BLE` to `0` at the top of `firmware/src/hal_entry.c`. Then SCI9 prints the
M lines again like before.

## 7. Watch variables (VS Code Live Watch)

| Variable | Good value |
|---|---|
| `g_ble_start_err` | 0 |
| `g_ble_gtl_boot_stage` | 5 |
| `g_ble_state` | 1 advertising, 2 connected, 3 streaming |
| `g_ble_packets_sent` | goes up while streaming |
| `g_ble_send_errors` | stays low |
| `g_ble_dropped` | samples dropped because Bluetooth fell behind (0 is best) |
| `g_imu_late` | sensor reads that were late by a whole period (0 is best) |
| `g_mpu_samples` | goes up by 100 per second |

## 8. How the code is organised

| File | What it is |
|---|---|
| `firmware/src/hal_entry.c` | main loop: reads the sensor every 10 ms, prints M lines, packs samples and sends them |
| `firmware/src/ble_app.c/.h` | Bluetooth app: starts the DA14531, advertising, connection events, sending |
| `firmware/src/board_time.c/.h` | 1 ms clock from SysTick |
| `firmware/src/ble/profile/` | GATT table (`qe_ble_profile.c`, `gatt_db.h`), IMU service (`r_ble_imus.c`), packet layout (`ble_imu_packet.h`) |
| `firmware/src/ble/cfg/` | settings for the Renesas BLE driver (pins, boot mode) |
| `firmware/src/ble/fsp/` | Renesas GTL driver from the FSP 6.6.0 packs (rm_ble_abs_gtl + Renesas.DA14xxx r_ble_gtl, which also contains the DA14531 firmware image) |
| `tools/ble_receiver.py` | PC receiver (bleak) |

The Bluetooth module is not added through the RA Smart Configurator on purpose: the driver files live in `firmware/src/`
so a regeneration never deletes or overwrites them, and nothing has to be clicked in RASC. The only RASC-side
change is the heap size. Three small fixes were made to the Renesas driver `firmware/src/ble/fsp/r_ble_gtl.c`,
all marked `TremorFree patch`: the host-boot loader was only compiled with an RTOS (this project has none), a
missing timeout counter could hang forever, and the boot steps are recorded in `g_ble_gtl_boot_stage` for debugging.

The GATT table and service code follow Renesas' own FPB-RA6E2 + DA14531 example,
[Sensor data transmission over BLE](https://github.com/renesas/sensor-data-transmission-over-ble).
