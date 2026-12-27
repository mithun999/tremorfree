# Recordings

Raw logs from the glove, sampled at 100 Hz. Unzip a `.gz` file before giving it to a script.

| File | What it is | Check it with |
|---|---|---|
| `recordings/att_dec17.csv` | A 2°, 6 Hz test signal through four filters | `python3 tools/tremor_attenuation.py <file>` |
| `recordings/att_notch_on.csv` | The same test, Kalman with the notch forced on | same |
| `recordings/shake_kf.csv` | Real hand shake on the finished glove | `python3 tools/report_figures.py shake <file>` |
| `recordings/trace_none.csv`, `trace_kf.csv` | Cursor path without and with the filter | `python3 tools/report_figures.py cursor <files>` |
| `recordings/ble_5min.csv` | 5-minute Bluetooth stream | `python3 tools/ble_link_report.py <file>` |
| `recordings/stab_dec17b.csv.gz`, `stab_dec17b.txt` | 10-minute stability run and its text log | `python3 tools/stability_report.py <csv> --text-log <txt>` |
| `recordings/stab_dec17b_out.csv.gz` | Filter output and mouse reports from the same run | |
| `recordings/val_rtt.csv.gz` | Board angles, to compare with Python | `python3 tools/validate_attitude.py <file>` |
| `dataset/click/click_rep1.csv` | A labelled recording, used by the filter tests | |

**Stability run:** the first 17,949 rows are old samples that were still in the debug buffer, and one large gap follows them. Remove those rows first. The remaining 59,807 samples pass every check.

**Not included:** the raw log behind the 22.7 ms latency figure, and the PADS dataset.
