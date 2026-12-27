# Balloon Reach

Browser rehab game for TremorFree: one file, `balloon-reach.html`. No install, no internet, nothing leaves the computer.
It uses every glove sensor: the tilt (cursor), both FSR pads, the 4 flex sensors and the whole hand (fist).

## Play

1. **With the glove's fingers:** start the bridge (below) and open <http://127.0.0.1:8765/> in Chrome or Edge.
   **Mouse only:** just open `balloon-reach.html` in Chrome or Edge.
2. Optional: a player ID (e.g. P01) and the starting level (1-8).
3. **Start session** (balloon levels) or **Piano Tiles**. With the bridge running, the glove is calibrated first.
   Esc pauses.

The menu's glove line says whether the bridge was found and how many finger readings per second arrive.

## Controls

| To | With the glove | Without the glove |
|---|---|---|
| Aim | tilt the hand (the glove is a Bluetooth mouse) | mouse |
| Pop a plain or **L** balloon | **left** FSR pad | left click |
| Pop an **R** balloon | **right** FSR pad | right click |
| Pop a finger balloon (shows 1-4 and a finger) | cursor on it, bend **that** finger | cursor on it, key `1`-`4` |
| Grab and carry | close the hand on the balloon, carry it to the basket, open the hand | same, hold `Space` as the fist |
| Piano Tiles | bend the finger whose lane the note is in | keys `1`-`4` |

Finger colours: index blue, middle green, ring orange, 4th purple (in the balloons, the lanes and the hand meter).

For the pads to click, the glove's analog bindings must be on (`bridge --analog on`, or `ble_control.py analog on`).
They also make index/middle bends scroll and the ring bend send Back: the game blocks both while you play, and when
no bridge is running it counts them as index, middle and ring bends (the 4th finger and the fist then need keys).

## Levels

| | Level | What is new |
|---|---|---|
| 1 | Warm-up | very big balloons, still: point and click |
| 2 | Slow drift | balloons drift slowly |
| 3 | Left or right | **L** / **R** balloons: the matching pad |
| 4 | Finger balloons | bend the finger the balloon shows (index, middle, ring, 4th) |
| 5 | Grab and carry | fist on the balloon, carry it to the basket, open the hand |
| 6 | Rising | 60 s, balloons float up |
| 7 | Breeze | 45 s, smaller, they sway |
| 8 | Mixed | 75 s, every kind at once |
| P1-P3 | Piano Tiles | notes fall in 4 finger lanes; Gentle waits at the line, Steady and Quick keep moving |

Finger balloons and notes use only the fingers that calibrated well.

## The bridge (finger and pad values)

Needs Python 3; for the real glove also `bleak` (`pip install bleak`). Close other Bluetooth tools first
(`ble_receiver.py`, `imu_live.py`, another `ble_control.py`): only one program can hold the glove's data link.

```
python tools/ble_control.py --address <BLE address> bridge --analog on    # the glove (paired as a mouse)
python tools/ble_control.py bridge --fake                                 # no board: a simulated hand
```

The address is the `# BLE address` line on RTT at start-up (needed while the PC uses the glove as its mouse, as the
board then does not advertise). The bridge keeps the mouse working, turns the raw sample stream on, serves the game on
<http://127.0.0.1:8765/>, streams the flex and FSR values to it and sends the game's events to the board (logged on RTT
as `G,` lines next to the IMU samples). It reconnects by itself if the glove drops. Protocol, event codes and the
sample-rate limit while the glove is a mouse: [docs/game-bridge.md](../docs/notes/game-bridge.md).

`--fake` follows the game: it calibrates, bends the finger a balloon or note asks for (now and then a wrong one
first) and closes the hand on grab balloons. `--fake-rate 15` delivers only 15 samples/s, `--fake-invert` makes the
readings fall as a finger bends.

## Calibration

When the bridge is running, **Start session** and **Piano Tiles** first ask for an open, relaxed hand (2.5 s), then a
comfortable fist (3 s). Each finger's bend is then 0 % open and 100 % at that fist; a finger counts as bent above
50 % and straight again below 30 %. It works whichever way a sensor's reading moves. A finger that barely moves
(under 250 ADC counts) or reads jumpy (loose wire, no sensor) is left out, and the screen says which. The result is
saved per player in this browser; **Skip** uses the saved one. **Calibrate the glove** in the menu redoes it.

## What it measures

- **Every balloon or note**, one CSV row: reaction time (appears -> click, bend or delivery), click error (distance
  from the balloon centre), missed clicks, and for the glove: balloon type, pad and finger asked, wrong-pad clicks,
  wrong-finger bends, peak bend, how far the other fingers moved, time to grab, carry time, drops, Piano Tiles timing
  error, the FSR peak and what did it (`finger_input`: glove, keys, glove_hid = the glove's own scroll/Back, click).
  **Download CSV** on the results screen.
- **Session summary** (results screen, **Download summary**): reach (reaction, click error, on-target clicks,
  path), left/right pad, each finger (time, wrong bends, peak bend, finger isolation), grip (time to grab, carry,
  drops) and hold-still jitter.
- **Hold-still test** (menu or results): keep the cursor on a target; measures the jitter (tremor) on screen.
  **Download trace CSV** on its result screen.

These per-session numbers are the game side of rehab progress (the ML progress score works on the motion recorded
in the same sessions).
