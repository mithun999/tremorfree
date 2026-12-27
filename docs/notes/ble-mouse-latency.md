# Low-latency Bluetooth mouse and two-way control (fw dec11-ble)

Builds on the teammate's Bluetooth mouse (HID over GATT, branch `ble-hid-mouse`, included here).

## Why the old stream was slow

The Dec 10 5-minute run measured 93 ms median and 164 ms p99 from sample to laptop. Almost all of that came
from how the raw stream is packed:

- 42-byte samples were batched 5 per notification, so each sample waited for up to 4 more (up to 40 ms);
- a 210-byte batch takes about 19 ms to cross the 115200-baud UART to the DA14531, and anything after it waits;
- a queue of old batches could build up when the radio fell behind.

## What changed

| Change | Where |
|---|---|
| Mouse reports are 4 bytes (HID), one per notification, never batched | `firmware/src/mouse_link.c` |
| One waiting report, not a queue ("latest wins"): movement adds up, buttons are the latest state plus any press since the last report, so motion and short clicks are never lost and no backlog can form | `firmware/src/mouse_link.c` |
| Mouse reports go before raw samples; raw samples only go when no report is waiting, at most 2 per notification while the glove is a mouse | `firmware/src/hal_entry.c` main loop |
| Raw 42-byte stream can be switched off over Bluetooth (stays on RTT channel 1) | Control characteristic, `firmware/src/ble_app.c` |
| 7.5 ms connection interval asked for at connection, again after pairing (PCs often only accept then), up to 4 tries per connection; the value the PC chose is logged and shown in the `# link` line | `firmware/src/ble_app.c` |
| Preferred connection parameters (GAP PPCP) say 7.5-15 ms, latency 0 | `firmware/src/ble/profile/qe_ble_profile.c` |
| Latency measurement: optional 20-byte mouse packet with the sample time of each report, plus ping / pong for the clock offset | `tools/ble_control.py latency` |

Expected Bluetooth part with the raw stream off and a 7.5 ms interval: about 2 ms UART + on average 4 ms waiting
for the connection event + a few ms in the PC, so roughly 5-15 ms. Add the tremor filter delay (Kalman ~18 ms,
Butterworth ~57 ms at 0.5 Hz, `docs/dec13-tremor-filters.md`) for end to end.

## Hardware results

- Dec 10, Windows, raw stream (PR 9 + fix below): 30 s and 60 s at ~100 samples/s, 0 lost, 0 CRC errors; the
  interval started at 20 ms and became 7.5 ms after the board's request.
- Dec 11, Linux laptop paired as HID mouse, `ble_control.py latency -d 30` (teammate, fake tilt input):
  raw off: interval 7.5 ms, **median 13.7 ms**, p95 30.7, p99 47.8, max 375 ms (offset +-12.7 ms), 2250 reports,
  0 lost. Raw on (`--keep-raw`): median 28 ms but p95 2.6 s and round trips up to 5.2 s: the raw stream starved
  the mouse. Fixed afterwards (next section); not re-measured yet.

## Raw stream while the glove is a mouse

While a PC uses the glove as a Bluetooth mouse (or mouse packets are on), raw samples and pongs now only go when
nothing is in flight and never wait for a completion; samples that don't fit are dropped (`drop=` in the
`# live` line), never queued behind the mouse. Stuck detection now means "something in flight and no completion
at all for 150 ms" (before, a slot merely staying busy that long counted as stuck, which under load reset the
count, overfilled the DA14531 and then fell into the slow mode that blocks the main loop). For the demo, still
keep the raw stream off (nothing subscribes to it unless a tool runs).

## Linux notes (teammate, Dec 11)

- Pairing needs an agent: `bluetoothctl` then `agent NoInputNoOutput`, `default-agent`, `pair <addr>`. Without it
  the board logs `pairing FAILED (result 0x0068)` and Linux disconnects (reason 0x05).
- The 7.5 ms request is refused (`0x000D`) before pairing and granted after it: the board asks again after
  encryption, so this is expected.
- bleak on Linux scans even with `--address`, and a connected board does not advertise: run
  `bluetoothctl disconnect <addr>` right before `ble_control.py`. (On Windows `--address` connects to the paired
  board directly.)

## Missing notification confirmations (Dec 10 hardware run)

On one run (PR 8 firmware, interval 15 ms) the board printed `notification confirmations went missing; this
connection now waits for each one (slower)` and the stream dropped to about 40 samples/s with growing loss; a 5-min
PR 5 run the same evening stayed at 100 Hz with 0 lost, so it is intermittent. What this branch changes:

- **Likely cause fixed in the driver** (`firmware/src/ble/fsp/r_ble_gtl.c`, "TremorFree patch"): when the GTL pending queue
  was full, the received message's buffer was never freed, so the 8-buffer receive pool shrank for good and later
  messages, such as notification completions, were lost. Now the buffer is freed. Two new counters show whether
  this ever happens: `rx_nobuf` (no free receive buffer) and `pend_drop` in the `# link` line.
- **Slow mode no longer stalls**: a waiting notification gives up after 200 ms instead of 5 s (5 s per lost
  completion is what made the slow mode so slow), and completions of earlier no-wait notifications are no longer
  mistaken for the awaited one.
- **Recovery instead of slow for the whole connection**: a missing completion now just clears the count after
  150 ms (was 300 ms) and sending carries on at full speed. Only 3 in 10 s switch raw samples to the slow mode, and
  15 s later the fast mode is tried again.
- **The mouse never uses the slow mode** and has one extra in-flight slot (3 instead of 2), so a mouse report never
  waits behind raw batches or a missing completion for more than 150 ms.
- `# BLE notifications ON` was printed twice for one subscription: the service layer reports each CCCD write as two
  events (write request, then write complete). Now it is logged once. It was not a double subscription.

## Control characteristic (PC -> board)

Service `6e7f0003-a5c4-4b8e-9c41-3f2d7a1b5c90`, characteristic `6e7f0004-...` (write / write without response),
one command per write, up to 20 bytes. Answers come back on IMU Data. Full list in `firmware/src/ble_app.h`:

| Bytes | Meaning |
|---|---|
| `01 id(u16)` | ping, answered by a pong packet (type 0x05) |
| `02 raw mouse` | raw stream 0/1, mouse packets 0/1, `FF` = keep. Defaults (raw on, mouse packets off) come back at every connection, so `ble_receiver.py` / `imu_live.py` keep working unchanged |
| `03` | ask for 7.5 ms again |
| `04 m` | tremor filter 0 none, 1 MA, 2 Butterworth, 3 Kalman, 4 WFLC + Kalman 8 Hz |
| `05` | recalibrate the gyro (hand still 2 s) |
| `06` | recentre the cursor |
| `07 dz ft sp` (u16 each) | dead zone, full-speed tilt (0.01 deg), max speed (counts/s); `FFFF` = keep |
| `10 ver type flags seq(u16) game_t_ms(u32) a0..a3(i16)` | game event, 18 bytes, version 1 |

Game events are logged on RTT channel 0 as
`G,ver,type,name,flags,game_seq,game_t_ms,a0,a1,a2,a3,board_seq,board_t_ms`. `board_seq` is the IMU sample
(RTT channel 1 seq) the event arrived at, so the ML recording can line game events up with the samples. The
event reaches the board one or two connection intervals after the game sent it (about 10-20 ms, 1-2 samples);
`game_t_ms` keeps the exact spacing between events.

Event types: 1 click (a0 button, a1 x, a2 y), 2 pop (a0 target id, a1 reaction ms, a2 score), 3 miss (a0 target),
4 spawn (a0 target, a1 x, a2 y), 5 start (a0 level), 6 end (a0 score), 7 mark.

## Flash and test (hardware steps are yours)

1. Build and flash this branch as usual. RTT channel 0 should say `fw dec11-ble`.
2. On Windows, remove any old "TremorFree" in Bluetooth settings, then Add device > Bluetooth > TremorFree. RTT
   shows `# BLE pairing done`, `# BLE encryption on`, `# MOUSE on (Bluetooth mouse)` and the connection interval.
   The once-a-second `# link intv=...` line should settle on `intv=6` (7.5 ms). If it stays at 12 or 24, note it.
3. Tilt the glove: the Windows cursor moves with no Python running.
4. Latency, with the glove paired as a mouse (the PC shares the link):
   `C:\Python314\python.exe tools\ble_control.py latency -d 30 --csv lat.csv` and move the glove the whole time.
   It prints the median / p95 / p99 latency, how much of it was on the board, and the interval. Run it once more
   with `--keep-raw` to show what the raw stream costs. While Windows is connected the board no longer advertises,
   so the scan cannot find it: pass `--address XX:XX:XX:XX:XX:XX` from the `# BLE address` line the board prints
   on RTT at start-up.
5. Two-way check: `tools\ble_control.py game-demo` should print 7 `G,` lines on RTT channel 0;
   `tools\ble_control.py method kf` switches the filter (`# FILTER method=kf`).
6. Game: run `tools\ble_control.py bridge` and have the game POST each event to `http://127.0.0.1:8765/event`
   (see the top of `tools/ble_control.py`).

Without pairing (no HID), `tools\glove_mouse.py --ble` moves the cursor from the mouse packets and prints the
latency summary when stopped.

## Measuring method and its limits

`ble_control.py` pings 5 times a second (write without response). Each pong gives the round trip and the
board-PC clock offset (NTP: offset = ((T2 - T1) + (T3 - T4)) / 2). For each report the offset of the pong with the
shortest round trip within 5 s is used, which follows clock drift. The offset is only certain to +-half that round
trip (printed with the result), because the up and down paths may differ. The latency printed ends when Python
receives the notification; Windows draws the cursor a frame or so later. The mouse packet goes out right after the
HID report it copies, so it may arrive up to one interval later than the report itself: the figure is an upper
bound.

RAM: +0.3 KB (36.9 of 40 KiB in the cloud build, ATfE 21.1.1 Debug), flash 73.9 KB.

## Per-direction cursor gain and the neutral pose

If one direction is harder for a wrist (for example rolling left), raise that direction's gain instead of the
whole speed. Default 1.0 in every direction (symmetric). The gain multiplies the cursor speed in that direction
only, after the dead zone.

Neutral pose: after start-up, after each calibration and after a recentre, the board averages the first 0.3 s of
hand angle into the "rest" pose (the cursor stays still meanwhile) and prints it:
`# CURSOR gain left=1.00 right=1.00 up=1.00 down=1.00 | neutral pitch=.. roll=.. deg`.
A rest roll of about -10 deg is fine: tilt is measured from this pose, not from level. Hold the hand at its normal
rest pose while that happens, or recentre later.

Tuning (2 minutes):

1. Rest the hand normally and recentre: RTT key `c` (or `tools\ble_control.py --address <addr> recenter`).
2. Move the cursor left and right a few times across the screen. If left feels harder, raise left by 0.1 at a time:
   RTT key `L` (+0.1) / `l` (-0.1). Same for `R`/`r` right, `U`/`u` up, `D`/`d` down. `g` prints the current values.
   Over Bluetooth: `tools\ble_control.py --address <addr> gains --left 1.3` (any of --left --right --up --down).
3. Stop when crossing the screen takes about the same effort both ways (typical 1.2-1.5 on the harder side).
4. The values last until the board restarts. To keep them, put them in `CURSOR_GAIN_LEFT` etc. at the top of
   `firmware/src/cursor.c` and rebuild.
