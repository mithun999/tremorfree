# Game bridge: glove fingers and pads into the browser

`python tools/ble_control.py bridge` (code: `tools/game_bridge.py`, tests: `tests/test_game_bridge.py`) lets
Balloon Reach (`game/balloon-reach.html`) use the flex sensors and FSR pads while the PC keeps using the glove as its
Bluetooth mouse. How to play and calibrate: `game/README.md`.

```
glove --BLE HID mouse reports--------------------------> OS cursor -> game (aim, clicks)
glove --IMU Data notify (42-byte tf_packet)--> bridge --SSE /stream--> game (flex 1-4, FSR L/R)
glove <--Control write (game events, commands)-- bridge <--POST /event-- game (spawn, pop, miss, ...)
```

One process, because only one BLE client can hold the glove's data link. On connecting the bridge turns the raw sample
stream on (`CMD_SET raw=1`, mouse packets unchanged); `--analog on` also switches on the FSR clicks and flex
scroll/Back (`CMD_ANALOG`). The game must have those clicks for the pads, and it blocks the scroll and Back.

## HTTP (127.0.0.1 only)

| | |
|---|---|
| `GET /` | the game, read from disk on every request |
| `GET /stream` | Server-Sent Events: `event: hello`, then `data: [seq, t_ms, flex1..4, fsr_l, fsr_r, flags]` per sample (raw ADC 0-4095, tf_packet flags), `event: status` once a second |
| `GET /status` | JSON: connected, samples/s received and lost, events sent/failed |
| `POST /event` | game event to the board (`BLE_GAME_EVT_*`, `firmware/src/ble_app.h`); the board logs it on RTT as a `G,` line |
| `POST /command` | board command, as in `ble_control.py` |
| `POST /fake` | `--fake` only: bend a finger, close the hand or press a pad by hand |

Only pages from the bridge itself, files opened from disk (`Origin: null`) and `--allow-origin` origins are served;
other web sites get 403, so a page on the internet can't read the glove or send it commands. The game's event codes
(`a0..a3` per type) are listed at the top of `tools/game_bridge.py`.

## Risk: sample rate while the glove is a mouse

The board reads flex and FSR every 100 Hz sample (`hal_entry.c`, analog read every loop), but while the glove is a
mouse the raw stream only gets spare link capacity (`imus_send` in `firmware/src/ble_app.c`):

- a raw notification goes only when **nothing** is in flight (`notify_slot_free(1U, true)`), never waits;
- at most `BLE_PKTS_PER_NOTIFY_MOUSE` = 2 samples per notification, sent when full or 40 ms old;
- the queue holds `BLE_Q_LEN` = 16 samples; what doesn't fit is dropped (`g_ble_dropped`).

This was done on purpose: on Dec 11 the raw stream sharing the link pushed mouse latency p95 to 2.6 s.
So the finger rate is **not measured yet**. Expected: close to 100/s with the hand still, much lower while the cursor
moves (every mouse report takes the slot). Below about 20/s a finger bend shows up 50 ms+ late and a quick bend can
be missed.

What the software does about it: the game keeps the last value between samples, shows "Glove: readings paused" after
400 ms without data, and the menu shows the rate. The bridge prints the rate every 5 s and warns once if it is under
20/s. `--fake --fake-rate 15` plays the game at 15 samples/s to see how it feels.

**How to measure** (needs the glove with flex sensors): run the bridge, open the game, and read the bridge's status
line (or `GET /status`) for 30 s with the hand still, 30 s moving the cursor all the time, and 30 s moving while
bending fingers. Write down `rate` and `lost` for each.

## Finger packets: priority after the mouse (done 16 Dec, needs fw `ble-finger-priority`)

The draft below is now built (firmware branch `ble-finger-priority`, PR into `ml-score-on-chip`; this bridge
branch uses it):

- The bridge asks for **finger packets at 25/s** (`--fingers HZ`, 1..50; `--fingers 0` = the old raw stream) and
  turns the raw 100 Hz stream off: the game only needs the fingers.
- Finger packet = type **0x07**, 20 bytes: flags, a finger packet counter (gaps = lost packets), 24-bit board time,
  flex 1..4 + FSR L/R as six 12-bit values. Layout in `firmware/src/tf_packet.h`; `tfpacket.FingerPacket` has the same
  flex / FSR field names as `ImuPacket`, so the SSE stream and the game are unchanged.
- **Priority on the link while the glove is a mouse:** mouse reports may have 3 notifications in flight, finger
  packets 2 (they can wait behind one report but never take the last slot), raw samples / pongs / the rehab score
  only go when nothing is in flight. Only the newest unsent finger packet is kept.
- **Two-way:** game events still go back to the board over Control (`POST /event` → `CMD_GAME`), unchanged.
- **Older firmware:** if no finger packet arrives within 2 s, the bridge switches the raw stream back on by itself.
- **To check on the glove:** `python tools/ble_control.py fingers 25` prints the finger rate once a second (move the
  cursor meanwhile: it should stay near 25/s), and `python tools/ble_control.py latency --fingers 25` vs
  `latency` (same firmware) shows whether the mouse got slower. Accept if the mouse latency is no worse.

## Original draft (kept for reference; built as above, with type 0x07 and 20 bytes)

A small analog-only packet at 20 Hz that may use one more in-flight slot than the raw stream:

- `TF_PKT_TYPE_ANALOG` = 0x03, 24 bytes: sync A5 5A, type, flags, seq (of the sample), t_ms, flex[4], fsr[2],
  CRC-16 (same CRC and sync as tf_packet, so the receiver can tell the two apart by the type byte).
- Every 5th sample while the mouse link is on and a new `CMD_SET` flag `analog_pkts` is 1 (default 0, so nothing
  changes unless the bridge asks).
- Sent when fewer than 2 notifications are in flight (mouse reports allow 3, raw allows 1), so it can wait behind
  one mouse report but never takes the last slot. Only the newest is kept: a new one replaces an unsent old one.
- 20 notifications/s of 24 bytes (480 B/s), next to mouse reports at up to 133/s (7.5 ms interval).
- PC side: `tfpacket.StreamParser` learns the second length, the bridge feeds those samples to the same SSE stream;
  the game does not change.
- Accept only if `ble_control.py latency` shows mouse latency no worse than the Dec 11 baseline.
