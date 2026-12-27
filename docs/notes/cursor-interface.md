# Cursor mapping: where the teammate's code plugs in

The cursor code runs on the board in C, once per 100 Hz sample, after the tremor filter.
Interface: `firmware/src/cursor.h`. Write **`firmware/src/cursor.c`** with exactly these three functions:

```c
void cursor_init(void);                                           /* once at start-up */
void cursor_reset(void);                                          /* after re-calibration / sensor restart */
bool cursor_update(cursor_in_t const * p_in, mouse_report_t * p_out);   /* every 10 ms */
```

Input `cursor_in_t`: `t_ms`, `imu_valid`, tremor-filtered `pitch_deg` / `roll_deg` (plus the unfiltered
`pitch_raw_deg` / `roll_raw_deg`), `analog_valid`, `flex[4]` (index, middle, ring, 4th; raw ADC 0..4095),
`fsr[2]` (left, right; raw ADC 0..4095).
Output `mouse_report_t` (HID boot mouse order): `buttons` (`MOUSE_BTN_LEFT`, `_RIGHT`, `_BACK`, ...),
`dx`, `dy` (int8, dy > 0 = down), `wheel` (int8, > 0 = scroll up). Return true when the report should be sent.
Put the tunables (dead zone, gain curve, max speed, thresholds, debounce) at the top of `cursor.c`.

`firmware/src/cursor_stub.c` is a deliberately tiny placeholder (dead zone + linear speed + FSR buttons, no scroll/back)
so the pipeline can be tested now. Its functions are `weak`, so adding `cursor.c` replaces it with no other
change (in VS Code: **CMake: Delete Cache and Reconfigure** once). Delete the stub later if you like.

No hardware access is needed, so `cursor.c` can be tested on a PC; see the cursor test in
`tests/test_tremor_filter.c` for the pattern. On the board, every report (and the CPU cycles of
`cursor_update`) appears in the RTT channel 2 packet and in the `# proc` line; `g_mouse` in Live Watch.
How the report travels to the PC (BLE or USB HID) is decided separately; this code doesn't depend on it.
