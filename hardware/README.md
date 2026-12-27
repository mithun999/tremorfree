# Hardware

![Wiring diagram](wiring.svg)

| Signal | Board pin | MCU pin |
|---|---|---|
| Flex sensors: index, middle, ring, little | A0, A1, A2, A3 | P000, P001, P002, P004 |
| Thumb force sensor | A4 | P003 |
| Battery level (half the cell voltage) | A5 | P013 |
| Motion sensor SCL, SDA (I2C) | PMOD2 pins 3, 4 | P100, P101 |
| Bluetooth TX, RX (UART) | PMOD1 pins 2, 3 | P109, P110 |

**Flex sensors.** Each one is a voltage divider: 3.3 V, sensor, ADC pin, 270 kΩ, ground. The sensors read about 250 kΩ straight and 1 MΩ bent, so the pin moves from 1.71 V to 0.70 V. A larger resistor such as 820 kΩ gives almost the same swing but makes the signal slower to settle.

**Power.** One 18650 cell feeds the 5 V pin through a switch. Never connect USB and the battery together. Take the cell out to charge it.

**Main parts.** Renesas BGK-RA6E2 board, DA14531 Bluetooth Pmod, MPU-6050 motion sensor, four 2.2 inch flex sensors, one force sensor.
