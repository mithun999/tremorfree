# Hardware

![Wiring diagram](wiring.svg)

## Pin map

| Signal | Board pin | MCU pin | Peripheral |
|---|---|---|---|
| Flex, index | A0 | P000 | ADC0 AN000 |
| Flex, middle | A1 | P001 | ADC0 AN001 |
| Flex, ring | A2 | P002 | ADC0 AN002 |
| Flex, little | A3 | P004 | ADC0 AN004 |
| FSR, thumb | A4 | P003 | ADC0 AN007 |
| Half the battery voltage | A5 | P013 | ADC0 AN011 |
| IMU SCL / SDA | PMOD2 pins 3 / 4 | P100 / P101 | SCI0, simple I2C, 400 kHz |
| Bluetooth TX / RX | PMOD1 pins 2 / 3 | P109 / P110 | SCI9 UART, 115200 baud |
| Bluetooth RTS / reset | PMOD1 pins 4 / 8 | P111 / P005 | GPIO |

The RA6E2 on this board has two serial units free, SCI0 and SCI9. The IMU takes one as I2C and the Bluetooth module takes the other as a UART.

## Flex sensor dividers

Each sensor sits between 3.3 V and the ADC pin, with a fixed resistor from the pin to ground. The sensors read about 250 kΩ straight and 1 MΩ bent, far higher than common 25 kΩ parts, so the fixed resistor has to be large too.

Calculated for a 12-bit ADC with a 3.3 V reference:

| Fixed resistor | Straight | Bent | Swing | Source resistance |
|---|---|---|---|---|
| **270 kΩ (used)** | 1.71 V | 0.70 V | 1,255 counts | 130 to 213 kΩ |
| 470 kΩ | 2.15 V | 1.06 V | 1,364 counts | 163 to 320 kΩ |
| 820 kΩ (tried) | 2.53 V | 1.49 V | 1,293 counts | 192 to 451 kΩ |

The swing barely changes, but the source resistance does. A lower source resistance matters for two reasons:

- **ADC settling.** The ADC's sampling capacitor must charge through that resistance. 100 nF at each pin supplies the charge, and the firmware uses the longest sampling time (255 clocks, 5.1 µs).
- **Speed.** The same 100 nF forms a low-pass filter with the source resistance. At 270 kΩ the time constant is 13 to 21 ms. At 820 kΩ it is up to 45 ms, which would make finger bends feel slow.

Hands and sensors differ, so the firmware also learns each finger's straight and bent levels (key `b`).

## Power

- One 18650 cell (2200 mAh) feeds the board's 5 V pin through a slide switch.
- Two equal resistors halve the cell voltage for A5: 4.2 V becomes 2.1 V, safely inside the ADC range.
- The 3.3 V rail starts to sag once the cell falls below about 3.67 V, so the firmware corrects the reading with the chip's internal reference ([`battery.c`](../firmware/src/battery.c)).
- **Never connect USB and the battery together.** There is no charger on the glove: take the cell out and charge it in an external charger.

## Bluetooth module

The DA14531 on this Pmod holds only a bootloader. At every power-up the RA6E2 resets it, uploads its Bluetooth firmware over the UART, then controls it with GTL messages. Set the small switch on the Pmod to **ON** (1-wire boot). Bring-up steps and error codes are in [the Bluetooth notes](../docs/notes/ble-gtl-bringup.md).

## Parts

| Part | Used here | Qty |
|---|---|---|
| MCU board | Renesas BGK-RA6E2 (R7FA6E2BB3CFM), QuickConnect Beginner Kit | 1 |
| Bluetooth | Renesas US159-DA14531EVZ Pmod | 1 |
| Motion sensor | MPU-6050 on a GY-521 breakout | 1 |
| Flex sensor | 2.2 inch | 4 |
| Force sensor | FSR, on the thumb | 1 |
| Resistors | 4 × 270 kΩ (flex), 1 × 10 kΩ (FSR), 2 equal (battery divider) | 7 |
| Capacitors | 100 nF, one per flex pin | 4 |
| Battery | 18650 Li-ion cell, 2200 mAh, holder and slide switch | 1 |
