# Measured tremor attenuation

Files: att_dec17.csv

## Test sine at 6 Hz (2 deg, added on the board before the filter)

| Filter | Measured on board (dB) | Tremor left | Python, same input (dB) | Theory (dB) | Movement delay 0.5 / 1 Hz (ms) | Lag of leftover 6 Hz (ms) |
|---|---|---|---|---|---|---|
| Moving average | **-7.4** | 43 % | -7.4 | -7.4 | 50 / 50 | 50 |
| Butterworth 4 Hz | **-7.9** | 40 % | -7.9 | -7.9 | 56 / 57 | 56 |
| Kalman | **-6.7** | 46 % | -6.7 | -6.7 | 6 / 21 | 30 |
| WFLC + Kalman 8 Hz | **-69.9** | < 0.1 % | -69.9 | - | 4 / 5 | n/a (removed) |

Negative dB = tremor reduced. -6 dB = half the tremor amplitude left, -20 dB = a tenth.
Movement delay = how far the cursor lags an intended slow hand movement (10 deg at 0.5 / 1 Hz, with a 2 deg 6 Hz tremor on top), from the Python copy of each filter. This is the filter delay to add to the Bluetooth latency (ble_control.py latency) for the end-to-end figure.
Lag of leftover 6 Hz = phase lag of the tremor that gets through. It is about the tremor, not the user's movement, and is meaningless once the tremor is removed (below -20 dB).
