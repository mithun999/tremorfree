# Measured tremor attenuation

Files: att_notch_on.csv

## Test sine at 6 Hz (2 deg, added on the board before the filter)

| Filter | Measured on board (dB) | Tremor left | Python, same input (dB) | Theory (dB) | Movement delay 0.5 / 1 Hz (ms) | Lag of leftover 6 Hz (ms) |
|---|---|---|---|---|---|---|
| Kalman | **-14.3** | 19 % | -6.7 | -6.7 | 6 / 21 | -0 |

Negative dB = tremor reduced. -6 dB = half the tremor amplitude left, -20 dB = a tenth.
Movement delay = how far the cursor lags an intended slow hand movement (10 deg at 0.5 / 1 Hz, with a 2 deg 6 Hz tremor on top), from the Python copy of each filter. This is the filter delay to add to the Bluetooth latency (ble_control.py latency) for the end-to-end figure.
Lag of leftover 6 Hz = phase lag of the tremor that gets through. It is about the tremor, not the user's movement, and is meaningless once the tremor is removed (below -20 dB).
