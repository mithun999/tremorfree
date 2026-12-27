# TremorFree

**A glove that filters hand tremor and works as a normal Bluetooth mouse.** Tilt your hand to move the cursor, pinch to click. Everything runs on a small Renesas RA6E2 microcontroller, so the PC needs no driver.

🏆 **Finalist, VLSID 2027 Design Contest** (one of 5 on the Renesas platform)

<img src="docs/images/glove.jpg" alt="The TremorFree glove being worn" width="380">

**[Watch the demo](https://drive.google.com/file/d/1eCCBFW_i5p78aaC2nanmOm0A7glkJVb6/view)** · [Report](docs/contest/TremorFree_Final_Report.pdf) · [Wiring](hardware/README.md)

## How it works

1. **Sense:** a motion sensor reads hand tilt. Four flex sensors and a thumb force sensor read the fingers.
2. **Filter:** 100 times a second, the board removes the shake with a Kalman filter. A notch filter switches on when it detects tremor.
3. **Send:** a Bluetooth module sends the result to the PC as ordinary mouse movements and clicks.

## Results

| Test | Result |
|---|---|
| Tremor removed (219 real recordings, public dataset) | **15 dB** (median) |
| Bluetooth delay, glove to PC | **22.7 ms** (median) |
| 5-minute Bluetooth test | 30,053 samples, **0 lost** |
| Processor use | **9.7 %** typical |

It has not been tested on patients yet.

## My part

I'm [Mithun Reddy](https://github.com/mithun999), a second-year Electrical Engineering student at IIT Gandhinagar. This was a three-person project. My part was the **glove hardware and wiring**, the **finger-input firmware** (flex sensors and thumb FSR), the **Bluetooth link** to the DA14531, and the **on-board measurements** (CPU load, Bluetooth latency, the 5-minute link test).

## Code

- [`firmware/`](firmware): the C code on the glove
- [`hardware/`](hardware): wiring, pins and parts
- [`game/`](game): a browser rehab game that uses the glove. Open the HTML file to try it with a normal mouse
- [`tools/`](tools): Python tools that talk to the glove
- [`tests/`](tests): tests that need no hardware (`make test`)

## Team

Kishan Matam, Mithun Reddy and Aks Jindal, mentored by Prof. Joycee Mekie, IIT Gandhinagar. Much of the code was written with help from Claude Code. [Third-party licences](THIRD_PARTY_NOTICES.md).
