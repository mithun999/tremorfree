SIMULATED voluntary movement + synthetic tremor (no real recordings yet).

| method | 6 Hz dB | worst 4-10 Hz dB | drift dB | chirp dB | to -20 dB ms | lag ms | dead-zone onset ms | cursor err deg | cursor err, no tremor deg |
|---|---|---|---|---|---|---|---|---|---|
| Kalman 4 Hz | -6.9 | -4.3 | -6.7 | -8.1 | nan | 29 | 20 | 0.85 | 0.52 |
| Kalman + notch 6 Hz Q=2 | -41.1 | -5.5 | -21.9 | -11.2 | 230 | 43 | 40 | 0.71 | 0.69 |
| Kalman + notch 6 Hz Q=1 | -41.1 | -8.0 | -27.4 | -14.0 | 170 | 56 | 50 | 0.88 | 0.87 |
| WFLC + Kalman 4 Hz | -39.9 | -22.8 | -30.4 | -30.3 | 1825 | 32 | 20 | 0.86 | 0.52 |
| WFLC + Kalman 8 Hz | -37.9 | -21.6 | -25.0 | -25.3 | 2180 | 8 | 0 | 0.63 | 0.14 |
