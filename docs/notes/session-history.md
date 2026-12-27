# Session history (two-way: game results to the glove, history back to the PC)

Proposal, "on-chip logging": after each game round the board saves a 64-byte record in its 4 KB data flash, kept
as a ring of the last 64 rounds. The record holds what the **game** sent over Bluetooth plus what the **board**
measured itself, and a trend against the person's first three rounds shows whether they are improving.

```
Balloon Reach --(start / pop + reaction time / miss / hold-still / end)--> bridge --CMD_GAME--> board
board: + rehab index, tremor RMS and frequency, tilt range, smoothness  -> 64-byte record -> data flash
PC  --CMD_SESSION 00-->  board  --history packets (type 0x08)-->  ble_control.py history  -> table, trend, CSV, HTML
```

- Nothing changes in the game: it already sends these events (PR #13, `game/balloon-reach.html` `sendEvt`).
- A round = the game's `start` to its `end`. A new `start` without an `end` saves the old round as "cut short".
- The PC sends its clock at every connection (`GloveLink`), so rounds get a date. Patient ID: `session patient N`
  (a pseudonymous number, kept until the board restarts).
- No game? `session start` / `session end` make a round from a plain mouse session.
- Record layout: `firmware/src/session_log.h`. Packet: `firmware/src/tf_packet.h` (`TF_HIST_TYPE`, 70 bytes, needs MTU >= 73).

## Commands

```
python tools/ble_control.py session patient 1
python tools/ble_control.py history --csv history.csv --html progress.html
python tools/progress.py history.csv --html progress.html     # again later, without the glove
python tools/progress.py --demo --html demo.html              # made-up rounds, to see the page
python tools/ble_control.py session erase yes                 # delete every saved round
```

RTT: `# session history: N rounds stored, next round M` at start-up, `# round N saved: ...` after each round.

## Checks

- `tests/test_session_log.c` (PC, fake flash): one round with all fields, events outside a round, a round cut short
  by a new start, a save without the tick (board not calibrated), restart finds the history, 70 rounds -> 64 kept
  oldest first, damaged record skipped, erase needs A5. `gcc -std=c99 -Wall -Wextra -I firmware/src -o t
  tests/test_session_log.c firmware/src/session_log.c firmware/src/tf_packet.c -lm && ./t`
- `tools/ble_control.py --selftest` decodes the firmware's packet bytes; `tools/progress.py --selftest`.
- Not tested on hardware yet. First test: play 2 rounds, power off and on, `history` shows both.

## Notes

- Flash driver: Renesas `r_flash_hp` copied into `firmware/src/fsp_flash/` (the RASC configuration has no flash module).
  Blocking mode: the 100 Hz tick keeps running during the erase / write (a few ms, once per round); the Bluetooth
  loop waits that long. `session erase` takes up to ~0.2 s.
- The rehab index in a record is the mean over the round's 2 s windows (the 1/s score packet keeps its own mean).
- Smoothness is the angular acceleration RMS (deg/s^2): lower = smoother, but it also grows with faster movement,
  so it is stored, not judged in the trend.
- Motor Control Index (the proposal's small network over these records) = future work: it needs many rounds from
  volunteers whose control is made worse in known steps.
