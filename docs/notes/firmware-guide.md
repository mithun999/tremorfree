# How TremorFree works: board, firmware and data path

> **Written for an earlier build (11 Dec).** Since then the default filter became Kalman + auto notch, clicks became
> pinch keys, A5 became the battery input and RAM use dropped to 29.8 KB. The README has the final design.

A plain-language guide to the TremorFree glove firmware.
It describes **fw dec11-wflc** (PR 11), which contains everything before it: the Dec 8 IMU code, the Dec 9 packets,
the Dec 10 Bluetooth, the Dec 13 tremor filters, the rehab recording mode and the low-latency Bluetooth mouse.
Every name below is a real file, function or constant in `firmware/src/` or `tools/`. Reading time is about 20 minutes.

---

## 1. The whole system in one picture

```
   GLOVE SENSORS                    BGK-RA6E2 BOARD (R7FA6E2BB, Cortex-M33 @ 200 MHz)                 PC
 ┌──────────────┐  I2C 400 kHz   ┌───────────────────────────────────────────────┐
 │ MPU-6050     │──SCI0 P100/101─▶│ every 10 ms (PendSV interrupt):               │
 │ accel + gyro │                 │  1. read ADC + MPU-6050                       │
 └──────────────┘                 │  2. gyro bias removed, units  (imu.c)         │   J-Link USB (RTT)
 ┌──────────────┐  ADC0 12-bit    │  3. complementary filter → pitch, roll        │──────────────────▶ imu_live.py,
 │ 4 flex       │──A0-A3─────────▶│  4. tremor filter (tremor_filter.c)           │   ch0 text         RTT Viewer,
 │ 2 FSR        │──A4, A5────────▶│  5. cursor mapping → mouse report (cursor.c)  │   ch1 raw packets  rtt_to_csv.py,
 │ battery div. │──PMOD2 pin 9───▶│  6. packets out                               │   ch2 filter out   glove_mouse.py
 └──────────────┘                 │                                               │
                                  │ main loop: Bluetooth only (ble_app.c)         │
                                  └──────────────────┬────────────────────────────┘
                                                     │ SCI9 UART 115200, PMOD1 (P109 TX, P110 RX)
                                                     ▼
                                  ┌──────────────────────────────┐   Bluetooth LE   ┌──────────────────────┐
                                  │ DA14531 Pmod (radio + BLE    │─────────────────▶│ Windows/Linux: HID   │
                                  │ stack, loaded by the RA6E2   │  HID mouse +     │ mouse → cursor moves │
                                  │ at every power-up)           │  custom service  │ ble_receiver.py,     │
                                  └──────────────────────────────┘                  │ ble_control.py       │
                                                                                    └──────────────────────┘
```

The key design decision: **all the processing happens on the board, in C.** The PC only receives a finished mouse
report (buttons, dx, dy, wheel), exactly as from an ordinary Bluetooth mouse. No driver or Python is needed on the
PC to use the glove as a mouse. The Python tools are only for logging, plotting and testing.

---

## 2. The board

**Board:** BGK-RA6E2 from the Renesas QuickConnect Beginner Kit. **MCU:** R7FA6E2BB (RA6E2 family).

| Thing | Value | Where it shows in the code |
|---|---|---|
| CPU | Arm Cortex-M33 with a single-precision FPU | floats in `imu.c` and `tremor_filter.c` run in hardware |
| Clock | 20 MHz internal oscillator (HOCO) × 10 by the PLL = **200 MHz** | `ra_gen/bsp_clock_cfg.h` |
| Peripheral clocks | PCLKA 100 MHz (serial ports), PCLKC 50 MHz (ADC) | same file |
| Flash | 256 KB code flash + 4 KB data flash | `memory_regions.lld` |
| RAM | **40 KB** SRAM (0x20000000, length 0xA000) | `memory_regions.lld` |
| Debugger | on-board J-Link OB: flashing, debugging and RTT over one USB cable | |

**Peripherals TremorFree uses:**

| Peripheral | Job | Pins | Code |
|---|---|---|---|
| SCI0 in simple I2C mode, 400 kHz | talks to the MPU-6050 | P100 SCL, P101 SDA (PMOD2 pins 3, 4) | `mpu6050.c`, FSP driver `g_i2c0` |
| SCI9 as UART, 115200 8N1 | talks to the DA14531 Bluetooth chip | P109 TX, P110 RX (PMOD1); reset P005 | `ble_app.c`, FSP driver `g_uart0` |
| ADC0, 12-bit | flex sensors, FSRs, battery | A0-A5, PMOD2 pin 9 (P014) | `analog.c` (driven by registers directly) |
| SysTick | 1 ms time base | – | `board_time.c` |
| PendSV | runs the 100 Hz work | – | `PendSV_Handler()` in `hal_entry.c` |
| DWT cycle counter | measures how long code takes (200 cycles = 1 µs) | – | `DWT->CYCCNT` in `hal_entry.c` |
| GPIO | LED1 P104, LED2 P112, button S1 P304 | | `leds()`, `button_poll()` |

The RA6E2 has only two serial units (SCI0 and SCI9), so one is the I2C bus and the other is the Bluetooth link.
That is why the old SCI9 text output only exists in a build with `APP_USE_BLE = 0`.

**Software base:** Renesas FSP 6.6.0 (Flexible Software Package). The RA Smart Configurator (RASC) generates
`ra_gen/` and `ra_cfg/` (clock setup, pin setup, driver instances like `g_i2c0`). Our code is in `firmware/src/`.
There is **no RTOS**: it is bare-metal, with interrupts doing the timing. FSP's generated `main()` calls our
`hal_entry()`.

---

## 3. What happens at power-up (`hal_entry()`)

1. Both LEDs flash 3 times. This is a "new build is running" marker.
2. `SEGGER_RTT_Init()` and `rtt_pkt_init()` set up the three RTT channels (section 10).
3. The banner `# Hello from TremorFree on BGK-RA6E2 fw dec11-...` is printed on RTT channel 0.
4. `button_init()`, `analog_init()` (ADC), `tremor_init()` (default method WFLC), `cursor_init()`.
5. The DWT cycle counter is switched on.
6. `board_time_init()` starts the 1 ms SysTick.
7. `ble_app_start()` uploads the Bluetooth firmware into the DA14531 and starts advertising as "TremorFree"
   (takes 1-2 s, section 9). This happens before the sensor starts so calibration is not interrupted.
8. `sensor_start()` checks and sets up the MPU-6050, then starts gyro calibration.
9. `board_tick_enable()` lets the 100 Hz work run.
10. The main loop runs forever and only does Bluetooth: `ble_app_process()`, `mouse_link_send()`,
    `ble_app_process_late()`, `ble_send_queued()`.

---

## 4. Timing: how the board gets exactly 100 samples a second

```
SysTick (every 1 ms, priority 14)
   g_board_ms++
   every 10th ms: g_tick_pending++, set the PendSV pending bit
                     │
                     ▼
PendSV_Handler (priority 15 = the lowest)
   board_take_ticks()  → how many 10 ms ticks are waiting (normally 1)
   app_tick(t_ms)      → read sensors, filter, cursor, packets
   if more than 1 tick was waiting → g_overruns++ (we were late), g_seq jumps so the PC sees a gap

Main loop (no priority, runs whenever no interrupt does)
   Bluetooth: send mouse reports, raw packets, answer pings
```

**Interrupt priorities** (0 = most urgent, 15 = least), set in `board_time_init()`:

| Priority | Who |
|---|---|
| 12 | I2C (SCI0), UART (SCI9) and DA14531 driver interrupts |
| 14 | SysTick |
| 15 | PendSV (the 100 Hz work) |

**Why PendSV and not just a loop?** The main loop sometimes has to wait for the DA14531 (a Bluetooth notification
takes milliseconds to cross the UART). If the 100 Hz work lived in the main loop, those waits would make samples
late. PendSV is an interrupt, so it simply cuts in when the 10 ms tick arrives, wherever the main loop is.

**Why the lowest priority?** Inside the 100 Hz work, `mpu6050_read_raw()` starts an I2C transfer and waits for the
I2C driver's "done" interrupt (`i2c0_callback`). That interrupt has priority 12, which beats PendSV's 15, so it can
still run. If PendSV were higher, it would wait forever for an interrupt that could never fire. SysTick (14) also
beats PendSV, so the millisecond count never stops.

**How we know timing is right:** `g_overruns` counts late passes and `g_loop_max_us` the slowest pass. Both are in
the `# live` line on RTT channel 0. Earlier builds measured 0 overruns at 100 Hz on the real board.

---

## 5. Reading the MPU-6050 (`mpu6050.c`)

The MPU-6050 is a 3-axis accelerometer plus a 3-axis gyroscope at I2C address 0x68 (AD0 pin to GND).

`mpu6050_init()`:
1. Opens the I2C driver once (`R_SCI_I2C_Open`).
2. Reads `WHO_AM_I` (register 0x75). It accepts 0x68 (real MPU-6050) and 0x70-0x73 (MPU-6500 family clones).
3. Writes these settings and reads each back to check it (`reg_write_verify()`):

| Register | Value | Meaning |
|---|---|---|
| PWR_MGMT_1 (0x6B) | 0x01 | wake up, use the gyro's PLL as clock (more stable) |
| CONFIG (0x1A) | 0x03 | digital low-pass filter 44 Hz (removes noise above the useful band) |
| SMPLRT_DIV (0x19) | 9 | 1 kHz / (1 + 9) = **100 Hz** output rate |
| GYRO_CONFIG (0x1B) | 0x08 | ±500 °/s, 65.5 counts per °/s |
| ACCEL_CONFIG (0x1C) | 0x10 | ±8 g, 4096 counts per g (`IMU_ACCEL_RANGE_G = 8`, chosen because fake shakes clipped at ±4 g) |

`mpu6050_read_raw()` reads all 14 data bytes (0x3B to 0x48: accel X/Y/Z, temperature, gyro X/Y/Z) in one burst,
so all six values come from the same instant.

**Error handling** (in `app_tick()`): a failed read is retried once. If it still fails, the last good sample is
reused for up to 5 ticks (`I2C_HOLD_MAX`, 50 ms) so the cursor doesn't stutter. After that the sensor is declared
lost, LED1 blinks fast, and `sensor_start()` retries every 2 s. Counters: `g_i2c_errors`, `g_i2c_retry_ok`,
`g_i2c_held`. Every I2C wait has a 20 ms timeout (`I2C_TIMEOUT_US`), so a broken wire can never hang the board.

---

## 6. From raw counts to hand angles (`imu.c`)

### Gyro calibration
A gyroscope reads a small non-zero value even when still (its **bias**). If you integrate it, the angle slowly
drifts. So at start-up the board averages 200 samples (2 s, `IMU_CAL_SAMPLES`) with the hand still
(`imu_cal_add()`). If any axis moves by more than 300 counts (about 4.6 °/s, `IMU_CAL_MAX_SPREAD`) during those
2 s, it starts again. The result is subtracted from every later gyro reading (`imu_convert()`). Holding S1 for 2 s,
or Bluetooth command 05, recalibrates.

### Units
`imu_convert()`: acceleration in g = counts / 4096; rotation in °/s = (counts − bias) / 65.5.

### Complementary filter (`imu_filter_update()`)
Two sensors can each estimate the tilt, and each is bad in a different way:

| Sensor | Tilt estimate | Good at | Bad at |
|---|---|---|---|
| Accelerometer | gravity direction: `roll = atan2(ay, az)`, `pitch = atan2(-ax, sqrt(ay² + az²))` | no drift, long term | noisy, fooled by hand acceleration and tremor |
| Gyroscope | add up rotation: `angle += rate × 0.01 s` | smooth, short term | slowly drifts |

The complementary filter blends them every 10 ms:

```
angle = 0.98 × (angle + gyro_rate × dt)  +  0.02 × accel_angle        (IMU_ALPHA = 0.98)
```

So fast changes come from the gyro and the slow "where is down" comes from the accelerometer. The time constant is
about 0.5 s (0.98 × 0.01 / 0.02). Roll is wrapped to ±180° (`wrap180()`) so it doesn't jump at the edge.

**Why only pitch and roll?** Gravity tells us tilt but not compass heading. Yaw (turning left/right flat) would
need a magnetometer, which the MPU-6050 doesn't have, and would drift. Tilt is also the natural gesture for a mouse.

`tools/attitude.py` is a Python copy of this file and `tools/validate_attitude.py` checks the board's angles against it.

---

## 7. Flex sensors, FSRs and battery (`analog.c`)

The ADC is set up from its registers directly (`R_ADC0->...`) instead of through RASC, so the project
configuration didn't have to change. Every 10 ms `analog_read()` starts one scan of 7 channels and waits for it
(about 45 µs).

| Value | Pin | ADC channel | Wiring |
|---|---|---|---|
| Flex index / middle / ring / 4th | A0 / A1 / A2 / A3 (P000, P001, P002, P004) | AN000, AN001, AN002, AN004 | 3.3 V → flex → pin → fixed resistor → GND |
| FSR left / right | A4 / A5 (P003, P013) | AN007, AN011 | 3.3 V → FSR → pin → 10 kΩ → GND |
| Battery | PMOD2 pin 9 (P014) | AN012 | battery+ → 100 kΩ → pin → 100 kΩ → GND |

Each sensor is a **voltage divider**: when the flex sensor bends (or the FSR is pressed), its resistance changes, so
the voltage at the pin changes, and the 12-bit ADC turns 0-3.3 V into 0-4095. The sampling time is long on
purpose (255 ADC clocks = 5.1 µs) because the flex dividers have a high resistance and need time to charge the ADC's
sample capacitor. The battery value is doubled (the divider halves it) and sent in millivolts.

---

## 8. Tremor filtering (`tremor_filter.c`) and cursor mapping (`cursor.c`)

### What we're removing
Pathological tremor is an involuntary shake at about **4-12 Hz** (often near 6 Hz). Deliberate hand movement for
pointing is slow, mostly **below 2 Hz**. So the job is a low-pass job: keep the slow part, kill the shake.
The catch is **delay**: every low-pass filter makes the cursor lag a little, and lag feels bad. So the real
trade-off is *tremor attenuation versus delay*.

`proc_sample()` in `hal_entry.c` runs the chosen filter on pitch and roll (`tremor_step()`), then the cursor.
The method can be switched live: RTT keys 0-4, `imu_live.py --method`, or Bluetooth command 04.

| # | Method | How it works, in one line | Gain at 6 Hz | Delay for slow moves |
|---|---|---|---|---|
| 0 | none | pass-through | 0 dB | 0 |
| 1 | Moving average (N = 11) | average of the last 11 samples | −7.4 dB | 50 ms |
| 2 | Butterworth, 2nd order, 4 Hz | classic smooth low-pass (a "biquad") | −7.9 dB | 57 ms at 0.5 Hz |
| 3 | Kalman, constant velocity (q = 2.5, r = 0.01) | predicts angle + speed, corrects with each sample | −6.7 dB | 18 ms at 0.5 Hz |
| 4 | **WFLC + Kalman 8 Hz (default)** | finds the tremor frequency and subtracts a matching sine | ≥ 20 dB at 4-10 Hz (simulated) | about 8 ms |

Numbers for 1-3 come from the exact transfer functions (`tools/bode_plots.py`, plots in `bode/`). Numbers for 4
come from the Dec 10 Python study on simulated tremor (`docs/dec10-wflc.md`).

**Kalman (method 3) in plain words:** the filter keeps a guess of the angle and its speed. Each sample it predicts
"the angle moves on at the same speed", then nudges the guess toward the measurement. `q` says how much the hand
may change speed, `r` says how noisy the measurement is. With fixed q and r it settles to a fixed "alpha-beta"
filter. It lags less than the others for slow moves because it predicts with the speed. The team's Finger Piano
report used the same idea (19 ms press delay there).

**WFLC (method 4) in plain words:** the Weighted-frequency Fourier Linear Combiner (Riviere et al., 1998) is an
adaptive filter that *learns* a sine wave that matches the tremor: its frequency, size and phase. Then:
1. a band-pass (3-14 Hz) isolates the tremor-band part of the angle, and the WFLC tracks its frequency (`w0`);
2. a canceller builds a sine at that frequency and phase and **subtracts** it from the angle. This acts like a very
   narrow notch (about 0.64 Hz wide) that follows the tremor wherever it moves;
3. a light Kalman (−3 dB at 8 Hz) removes leftover sensor noise.

It only switches on when a sine really explains at least half the tremor-band power and the frequency is above
3.45 Hz. Otherwise it fades out, and the output equals the input exactly. So with no tremor, it adds no lag. The
correction is capped at 1.5 × the measured tremor size, so it can't run away. The `# wflc f_hz=... on=...` RTT line
shows the tracked frequency live.
Its weak points: it needs about 2 s to lock on when tremor starts, leaves a short "ghost" (~0.5 s) when tremor stops
suddenly, and is weak at 3 Hz and above 11 Hz.

All filters "start settled" at their first sample, so switching method never makes the cursor jump.
Each one has a Python twin (`tools/tremor_filters.py`, `tools/wflc.py`) and the C output matches Python to
4 × 10⁻⁵ ° (`tools/check_tremor_c.py`).

### Cursor mapping (`cursor_update()` in `cursor.c`, written by the teammate)
- **Neutral pose:** the hand angle at start (or after "recentre", command 06) means "no movement".
- **Movement:** roll = left/right, pitch = up/down. Tilt smaller than the **dead zone** (3°) does nothing. Beyond it,
  speed grows with tilt along a curve (`speed = 1200 × frac^1.5` counts per second, full speed at 30° past the dead
  zone). This is *rate control*, like a joystick: tilt and hold to keep moving. Fractions of a pixel are carried to
  the next sample so slow moves are smooth (`whole_counts()`).
- **Clicks:** FSR left/right = left/right button, held while pressed, so press and tilt = drag.
- **Scroll / back:** index bend = scroll up, middle bend = scroll down (one step, then one every 100 ms while bent),
  ring bend = HID button 4 (browser "back").
- **No chatter:** each FSR/flex has two thresholds (hysteresis, e.g. FSR press > 500, release < 300) and must stay
  past them 30 ms (debounce) before it counts.
- The output is a 4-byte **HID boot mouse report** (`mouse_report_t`: buttons, dx, dy, wheel), the standard every
  OS understands. Dead zone, full tilt and max speed can be changed live from the PC (command 07,
  `cursor_set_tuning()`).

---

## 9. Bluetooth: why the "GTL" route, and how it works

### The problem
The DA14531 is a tiny Bluetooth chip with **no internal flash**. On our Pmod, the small SPI flash only holds a
bootloader. There is no ready-made "serial-to-Bluetooth" firmware on it (we scanned with a phone: it didn't
advertise). Putting such firmware on it would need a separate J-Link probe, which we don't have.

### The solution: the RA6E2 loads the DA14531 at every power-up
Renesas' FSP has a driver for exactly this, `rm_ble_abs_gtl` + `r_ble_gtl` (copied into `firmware/src/ble/fsp/`):
1. The RA6E2 resets the DA14531 (P005) and sends it a complete Bluetooth firmware image over the UART
   (`firmware/src/ble/fsp/r_ble_gtl_image.c`). With the Pmod switch ON this is "1-wire UART boot" (`BLE_CFG_HOST_BOOT_MODE 1`).
2. The DA14531 then runs the Bluetooth radio and low-level stack, and takes orders from the RA6E2 as **GTL**
   (Generic Transport Layer) messages over the same UART: "advertise", "here is my GATT table", "send this
   notification", and it reports events back ("connected", "PC wrote this").
3. Our application logic stays on the RA6E2 (`ble_app.c`, `firmware/src/ble/profile/`).

So the DA14531 is a "radio coprocessor" and the RA6E2 is the brain. A few bugs in the driver were patched for
bare-metal use; they are marked `TremorFree patch` in `r_ble_gtl.c`.

### What the glove looks like over Bluetooth (GATT table)
| Service | What it's for |
|---|---|
| GAP / GATT / Device Information / Battery | standard: name "TremorFree", appearance, battery level |
| **HID (0x1812)** | the glove is a standard Bluetooth **mouse**: Windows/Linux move the cursor themselves |
| IMU service `6e7f0001-…`, characteristic IMU Data `6e7f0002-…` (notify) | raw 42-byte samples for logging and the ML dataset, plus mouse/pong packets on request |
| Control service `6e7f0003-…`, characteristic `6e7f0004-…` (write) | PC → board commands: ping, raw on/off, method, recalibrate, recentre, cursor tuning, game events |

Pairing is "Just Works" (no PIN, the glove has no screen). Bonds are kept in RAM only, so after a power cycle you
remove the device in Windows and pair again.

### Making it fast (`mouse_link.c`, fw dec11-ble)
The first Bluetooth version batched 5 raw samples per notification, which gave a median 93 ms sample-to-PC delay.
Now:
- The 100 Hz tick hands each mouse report to `mouse_link_add()`. There is **one** waiting report, not a queue
  ("latest wins"): if Bluetooth is busy, movements add up and button presses are latched, so nothing is lost
  and no backlog of old reports can build up.
- The main loop sends mouse reports **first** (`mouse_link_send()`), raw samples only when no report waits, and at
  most 2 raw samples per notification while the glove is a mouse.
- The board asks the PC for a **7.5 ms connection interval** (the shortest allowed); on the real board the PC moved
  from 20 ms to 7.5 ms after this request.
- Expected Bluetooth delay with raw off: about 5-15 ms. End to end = tremor filter delay + this.

Measured on the real board (Dec 10): 5 minutes at 100 Hz, 30,053 samples, **0 lost, 0 CRC errors**.

### Why the UART is the bottleneck
115200 baud is about 11.5 bytes per ms. A 42-byte packet takes about 4 ms just to cross to the DA14531; a 4-byte
mouse report takes well under 1 ms. That is why the mouse report is kept tiny and sent first.

---

## 10. Packets and channels

All binary packets start with sync bytes `A5 5A`, a type byte, and end with a **CRC-16/CCITT-FALSE**
(poly 0x1021, init 0xFFFF). The receiver scans for the sync, checks the CRC, and uses the `seq` counter to spot
lost packets. Everything is little-endian. Full layouts are in `firmware/src/tf_packet.h` and mirrored in `tools/tfpacket.py`.

| Type | Size | Contents | Where it goes |
|---|---|---|---|
| 0x02 sample | 42 B | flags, seq, time, raw accel + gyro, pitch/roll (0.01°), 4 flex, 2 FSR, battery mV | RTT ch1 and Bluetooth IMU Data |
| 0x03 output | 38 B | filter input and output angles (float), mouse report, CPU cycles of filter and cursor | RTT ch2 |
| 0x04 mouse | 20 B | mouse report + sample time, for latency measurement | Bluetooth IMU Data, only if asked |
| 0x05 pong | 20 B | answer to a ping, for clock sync / round-trip time | Bluetooth IMU Data |

**SEGGER RTT** (Real-Time Transfer) is how the board talks to the PC over the debug USB cable without any UART.
The firmware writes into ring buffers in RAM; the J-Link reads them out through the debug port while the CPU keeps
running. Channels use "no-block-skip" mode: if no PC program is reading, data is dropped instead of stalling the CPU.

| RTT channel | Size | Contents |
|---|---|---|
| ch0 up "Terminal" | 8 KB | text: `# live`, `# proc`, `# link`, `# wflc` lines, `D,...` recording lines, `G,...` game events |
| ch0 down | | keys typed in RTT Viewer: 0-4 filter method, `m` reset max counters, `p<n>` person number |
| ch1 "IMU" | 4 KB | 42-byte 0x02 packets, 100 Hz |
| ch2 "OUT" | 1.5 KB | 38-byte 0x03 packets, 100 Hz |

---

## 11. Other things the firmware does

- **Recording mode for the ML dataset** (rehab protocol, `docs/rehab-recording.md`): S1 short press → 3 s countdown →
  30 s segment of `D,...` lines with a checksum. 18 segments per person, condition order from a balanced Latin
  square set by `p<n>`. `tools/rtt_to_csv.py` turns the log into CSV files.
- **LEDs** show the state (sensor missing, calibrating, ready, Bluetooth advertising/connected/streaming,
  countdown, recording). The table is at the top of `hal_entry.c`.
- **Game events**: the browser game writes events (click, pop, miss, …) over the Control characteristic; the board
  logs them with its own sample number so they line up with the IMU data.

---

## 12. RAM budget (40 KB total)

Last cloud build of fw dec11-wflc: about **37.8 KB of 40 KB used**. The big users:

| Item | Size |
|---|---|
| Heap (Bluetooth driver allocates from it) | 8 KB |
| RTT ch0 text buffer | 8 KB (can drop to 4 KB once ML recording is done) |
| Bluetooth GTL message pool | about 4.1 KB |
| RTT ch1 buffer | 4 KB |
| Main stack | 4 KB |
| RTT ch2 buffer | 1.5 KB |
| Everything else (filters, state, Bluetooth tables, buffers) | the rest |

RAM is tight, which is why big buffers are `static` (not on the stack), the unused UART text queue was shrunk to 16
bytes in the Bluetooth build, and RTT ch0 is the first thing to shrink if more space is needed.

---

## 13. Files at a glance

| File | What it does |
|---|---|
| `firmware/src/hal_entry.c` | start-up, main loop, `PendSV_Handler()`, `app_tick()` (the 100 Hz work), state machine, recording mode, packets, RTT keys, LEDs, button |
| `firmware/src/board_time.c` | SysTick 1 ms, 100 Hz tick, interrupt priorities |
| `firmware/src/mpu6050.c/.h` | MPU-6050 I2C driver |
| `firmware/src/imu.c/.h` | units, gyro calibration, complementary filter |
| `firmware/src/analog.c/.h` | ADC for flex, FSR, battery |
| `firmware/src/tremor_filter.c/.h` | MA, Butterworth, Kalman, WFLC |
| `firmware/src/cursor.c/.h` | angles + fingers → mouse report (`cursor_stub.c` is the weak fallback) |
| `firmware/src/mouse_link.c/.h` | hands mouse reports from the 100 Hz tick to Bluetooth |
| `firmware/src/tf_packet.c/.h` | packet layouts and CRC |
| `firmware/src/ble_app.c/.h` | Bluetooth application: start, connection, notifications, Control commands |
| `firmware/src/ble/fsp/` | Renesas GTL driver + DA14531 firmware image |
| `firmware/src/ble/profile/` | GATT table, HID mouse, IMU service |
| `firmware/src/SEGGER_RTT/` | SEGGER's RTT library |
| `ra_gen/`, `ra_cfg/` | generated by RASC: clocks, pins, driver instances (don't edit by hand) |

**PC tools (`tools/`):**

| Tool | Use |
|---|---|
| `imu_live.py` | live plot over RTT; `--filter` raw vs filtered; `--method` switch filter; `--out-csv` save ch2 |
| `ble_receiver.py` | receive the 42-byte stream over Bluetooth (bleak), `--csv` to save |
| `ble_control.py` | Control commands, latency measurement, game event bridge |
| `glove_mouse.py` | move the PC cursor from RTT ch2 (wired plan B) or `--ble` |
| `rtt_to_csv.py` | recording log → labelled CSVs for the ML model |
| `tremor_filters.py`, `wflc.py` | Python twins of the C filters |
| `bode_plots.py`, `tremor_eval.py`, `wflc_eval.py`, `plot_filters.py` | filter analysis and plots |
| `validate_attitude.py`, `stability_report.py`, `ble_link_report.py` | checks: angles vs Python, 10-min stability, Bluetooth loss/latency |
| `check_tremor_c.py`, `check_tremor_board.py` | C filters (PC build / board output) vs Python |
| `test_*.c`, `test_tfpacket.py` | unit tests for packets, IMU maths, filters, cursor |

---

## 14. Honest limitations and future work

- **WFLC is tested only in simulation and on a PC build.** No real tremor data exists yet, the tilts in the study were
  simulated, and its CPU cost on the board isn't measured yet (`filt_cyc` in the `# proc` line will show it). It needs
  about 2 s to lock on and is weak at 3 Hz and above 11 Hz.
- **End-to-end latency not yet measured** with the final mouse path; only estimated.
- **Sensor timing is not locked to the MPU-6050.** The board polls at its own 100 Hz and the sensor samples at its own
  100 Hz; the two clocks differ slightly, so now and then a sample is read twice or skipped. Using the MPU's INT
  pin to trigger the read would fix this.
- **The 100 Hz work waits for I2C inside the interrupt** (busy wait with timeout). Fine at 400 kHz, but a DMA or
  interrupt-driven state machine would free the CPU.
- **No sleep:** the main loop is a busy loop (kept so RTT stays reliable), so power use is higher than needed for a
  battery glove. No watchdog either.
- **The UART to the DA14531 runs at 115200 baud**, the bottleneck for the raw stream. A faster baud or hardware flow
  control would help.
- **Bluetooth bonds live in RAM**: after power-off you must pair again. Storing them in data flash would fix it.
- **RAM is nearly full** (about 37.8 of 40 KB); the Bluetooth heap's peak use has not been measured.
- **Thresholds**: FSR 500 / 300 from the Dec 16 glove test; flex thresholds come from the per-finger calibration (key `b`), kept in RAM only (lost on reset).
- **No yaw and no absolute pointing**: rate control only.
- **Future:** an ML model on the rehab dataset to score tremor severity, storing calibration and bonds in data flash,
  USB HID as a wired fallback, adaptive cursor gain per user.
