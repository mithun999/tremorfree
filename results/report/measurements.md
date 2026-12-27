# TremorFree measurements

| Item | Value | How it was measured |
|---|---|---|
| CPU: whole 100 Hz pass (worst of each 0.25 s) | median 966 us = 9.7 %, max 1629 us = 16.3 % | '# live' loop now/max, 2310 lines; includes I2C read (median 500 us) and RTT printing |
| RAM actually used at peak (key x) | stack 2052 of 3072 B, heap 548 of 2048 B, Bluetooth message pool 3 of 4 buffers | board '# MEM' line (stack fill pattern, sbrk, GTL pool counter), last one in the text logs |
| CPU: rehab score / tremor detector (once a second) | max 26 us per step | board '# ml ... step_max' line |
| Cursor jitter at rest | 0.00 px rms (median of 10 s windows); 0 counts moved in 12.9 min | stab_dec17b_out.csv: board mouse reports, hand held still; target < 3 px rms |
| Angle jitter at rest (pitch / roll) | 13 / 13 mdeg rms; slow drift (range of 10 s means) 0.36 / 0.08 deg over 10.0 min | stab_dec17b.csv (first 17,949 rows = old buffered samples, dropped): median of 10 s windows, glove still |
| Samples lost on the RTT stream | 0 of 59807 (0.00 %) | stab_dec17b.csv (first 17,949 rows = old buffered samples, dropped) sequence numbers |
| Attenuation: Moving average | -7.4 dB at 6 Hz | tremor_attenuation.py (test sine) |
| Attenuation: Butterworth 4 Hz | -7.9 dB at 6 Hz | tremor_attenuation.py (test sine) |
| Attenuation: Kalman | -6.7 dB at 6 Hz | tremor_attenuation.py (test sine) |
| Attenuation: WFLC + Kalman 8 Hz | -69.9 dB at 6 Hz | tremor_attenuation.py (test sine) |
| Bluetooth link, 5 min, 25 finger packets/s | 0 lost of ~7,450 (ble_dec17.txt) | entered by hand |
| Kalman + notch (forced on, 4.8 Hz) at 6 Hz | -14.3 dB (results/attenuation_notch) | entered by hand |
| RAM (SRAM, static) | 30,462 B of 40,960 B (74.4 %) | person's build map, Dec 17 |
| Flash (code + constants) | 115,672 B of 262,144 B (44.1 %) | person's build map, Dec 17 |
| False clicks, glove still 10 min | 0 '# PINCH' lines | stab_dec17b.txt (FSR/flex actions switched on with ble_control analog on before the run) |
