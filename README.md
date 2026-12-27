# TremorFree

[![tests](../../actions/workflows/tests.yml/badge.svg)](../../actions/workflows/tests.yml)

**A glove that filters hand tremor and works as an ordinary Bluetooth mouse.** Tilt your hand to move the cursor, pinch to click. All the signal processing runs on a Renesas RA6E2 microcontroller (Arm Cortex-M33, 200 MHz, 40 KB RAM), so the PC needs no driver.

**Finalist, VLSID 2027 Design Contest**: one of 5 finalists on the Renesas platform, from 43 final submissions across both contest platforms.

<img src="docs/images/glove.jpg" alt="The TremorFree glove being worn, with the RA6E2 board, Bluetooth module and battery" width="420">

**[Watch the demo video (9:54)](https://drive.google.com/file/d/1eCCBFW_i5p78aaC2nanmOm0A7glkJVb6/view)** · [Final report (PDF)](docs/contest/TremorFree_Final_Report.pdf) · [Proposal (PDF)](docs/contest/TremorFree_Proposal.pdf) · [Wiring and pin map](hardware/README.md)

## Results

| What | Result | Evidence |
|---|---|---|
| Real tremor removed (219 recordings from the public PADS dataset, replayed offline) | **15.0 dB** median, against about 4 dB for fixed low-pass filters | [notes](docs/notes/auto-notch.md) |
| Real 8 Hz hand shake on the glove | about **20 dB** smaller at the peak | [plot](docs/images/hand_shake.png), [data](data/recordings/shake_kf.csv) |
| Bluetooth latency, board sample to PC | **22.7 ms** median, 34.2 ms p95, 4,021 reports (clock uncertainty ±16 ms) | [histogram](docs/images/ble_latency.png) |
| Estimated end-to-end delay | about **29 ms** (Bluetooth + 6 ms filter), target 30 ms | report, section 7 |
| Raw sample stream over Bluetooth, 5 minutes at 100 Hz | 30,053 samples, **0 lost** | [data](data/recordings/ble_5min.csv) |
| 10-minute stability run | 59,807 samples, 0 lost, 0 I2C errors, 0 missed deadlines | [data](data/README.md) |
| CPU load of the 100 Hz loop | **9.7 %** typical, 16.3 % worst | [log](data/recordings/stab_dec17b.txt) |
| Memory (debug build) | 29.8 of 40 KB RAM, 116 of 256 KB flash | build output |

The end-to-end figure is with the tremor notch off. While tremor is detected, the notch adds about 40 to 75 ms. It leaves out the motion sensor's own filter and the display.

## My part

I'm [Mithun Reddy](https://github.com/mithun999), a second-year Electrical Engineering student at IIT Gandhinagar. This was a three-person project. My part was the **glove hardware and wiring**, the **finger-input firmware** (flex sensors and thumb FSR), the **Bluetooth link** to the DA14531, and the **on-board measurements** (CPU load, Bluetooth latency, the 5-minute link test). The [hardware page](hardware/README.md) covers the pin map, the sensor dividers and the power design.

## How it works

```mermaid
flowchart TB
  IMU["MPU-6050 motion sensor"] -->|I2C| ATT["Pitch and roll<br/>complementary filter"]
  FLEX["4 flex sensors + thumb FSR"] -->|ADC| FIN["Finger filter<br/>median, Kalman, hysteresis"]
  subgraph MCU["RA6E2 firmware, every 10 ms"]
    ATT --> TF["Tremor filter<br/>4 Hz Kalman + auto notch"]
    TF --> CUR["Cursor speed<br/>dead zone + curve"]
    CUR --> REP["HID mouse report"]
    FIN --> REP
  end
  REP -->|UART| BLE["DA14531 Bluetooth LE"]
  BLE --> PC["Any PC, standard mouse"]
  BLE <--> GAME["Balloon Reach, browser rehab game"]
```

After each game round, the board saves a 64-byte record of the results and its own motion measurements in flash.

| Gesture | Action |
|---|---|
| Tilt the hand | Move the cursor (more tilt, more speed) |
| Pinch thumb + index / middle / ring / little | Left / right / middle / double click |
| Hold index / middle bent | Scroll up / down |
| Hold ring bent | Back |

## Engineering decisions

**The clever filter lost to real data.** We first chose WFLC, an adaptive filter that learns the tremor's sine wave and subtracts it. On the board it removed 70 dB of a steady 6 Hz test signal. On 219 real tremor recordings it removed 1.5 dB and made the cursor worse than no filter in 180 of them, because it locks on slowly and real tremor keeps changing. We replaced it with a 4 Hz Kalman filter plus a notch that switches on only when tremor is detected. A steady hand keeps the Kalman filter's short delay.

**Sampling never waits for Bluetooth.** Sending over the radio can block for milliseconds. The 100 Hz work therefore runs in the PendSV interrupt and Bluetooth runs in the main loop. PendSV has the lowest interrupt priority, so the I2C interrupt it waits on can still fire.

**One waiting mouse report, not a queue.** The first version batched five samples per packet, and a sample reached the PC a median of 93 ms later than the fastest one. Now the board keeps a single pending report: movement adds up, clicks are latched, and it always goes out before any other data.

**A battery reading that survives a sagging supply.** Below about 3.67 V the 3.3 V rail drops along with the cell, and it's also the ADC's reference, so a plain divider reading becomes wrong. The firmware measures the chip's internal 1.18 V reference in the same scan and works out the true cell voltage from the ratio.

**Fitting in 40 KB of RAM.** We measured the real peak use of the stack, heap and Bluetooth buffers on the board, then cut each to size. Static RAM went from 39.6 KB to 29.7 KB.

## Try it

**Run the tests (no hardware needed).** They compile the firmware's own C files on a PC and check the filters against a Python reference.

```bash
pip install numpy
make test
```

**Play the rehab game.** Open [`game/balloon-reach.html`](game/balloon-reach.html) in Chrome or Edge. A normal mouse works.

**Build the firmware.** See [`firmware/README.md`](firmware/README.md).

**Reproduce a result.** For example, the filter attenuation measured on the board:

```bash
pip install matplotlib
python3 tools/tremor_attenuation.py data/recordings/att_dec17.csv
```

## What's in the repo

| Folder | Contents |
|---|---|
| [`firmware/`](firmware) | RA6E2 firmware in bare-metal C. Our code is in `firmware/src`, except the vendor folders listed in the notices file |
| [`hardware/`](hardware) | Wiring diagram, pin map, divider calculations, parts list |
| [`tools/`](tools) | Python: live plots, Bluetooth control, game bridge, analysis scripts |
| [`tests/`](tests) | C and Python tests that run without the board |
| [`game/`](game) | Balloon Reach, a single-file browser game |
| [`data/`](data) | Raw recordings behind the results |
| [`results/`](results) | Generated tables and plots |
| [`docs/`](docs) | Contest report, proposal and engineering notes |

## Limitations

- **Not tested on patients.** That needs ethics approval. The tremor results come from a public dataset, replayed offline, and from one of us shaking a hand.
- **The rehab score is a proof of concept.** On people it had never seen, its AUC was 0.64 (95 % CI 0.50 to 0.77). It is not a diagnostic tool.
- **The auto notch was tuned and scored on the same dataset**, so expect somewhat less on new data. It also took about 8 s to switch on for a fast 8 Hz shake.
- **Glove current was not measured**, so battery life is only an estimate from datasheets.
- **Click accuracy was not formally counted.**
- **It is a wired prototype.** A custom PCB is the obvious next step.

## Team and credits

Built by **Kishan Matam, Mithun Reddy and Aks Jindal** (B.Tech Electrical Engineering, IIT Gandhinagar), mentored by **Prof. Joycee Mekie**.

**AI assistance:** much of the firmware and tooling was written with Claude Code. The team built the glove, ran it on the hardware and recorded the measurements.

The code that trained the rehab score and the PADS evaluation script are not in this repo. The filter test on PADS uses: Varghese J. et al., "Machine learning in the Parkinson's disease smartwatch (PADS) dataset", *npj Parkinson's Disease* 10:9, 2024. WFLC: Riviere C. N. et al., *IEEE Trans. Biomed. Eng.* 45(7), 1998.

Vendor code keeps its own licence: see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
