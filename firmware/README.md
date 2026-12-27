# Firmware

Bare-metal C for the Renesas R7FA6E2BB on the BGK-RA6E2 board. Built with Renesas FSP 6.6, CMake and Arm Toolchain for Embedded (LLVM) 21.1.1.

## Build

You need CMake 3.25+, Ninja, [Arm Toolchain for Embedded](https://github.com/arm/arm-toolchain/releases) and the Renesas RA Smart Configurator (RASC).

Set `ARM_LLVM_TOOLCHAIN_PATH` to the toolchain's `bin` folder and `RASC_EXE_PATH` to the RASC program, then from this folder:

```bash
cmake -G Ninja -B build/Debug -DCMAKE_BUILD_TYPE=Debug -DCMAKE_TOOLCHAIN_FILE=cmake/llvm.cmake .
cmake --build build/Debug
```

The generated files are already in the repo. To compile without RASC on Linux, set `RASC_EXE_PATH=/bin/true`.

Flash `build/Debug/new.elf` through the board's USB port, which has a J-Link built in. **Take the battery out first.** Both LEDs flash three times when a new build starts.

## Where things are

| File | Job |
|---|---|
| `src/hal_entry.c` | Start-up, main loop, the 100 Hz work |
| `src/board_time.c` | 1 ms clock, 100 Hz tick, interrupt priorities |
| `src/mpu6050.c`, `src/imu.c` | Sensor driver, calibration, pitch and roll |
| `src/analog.c`, `src/battery.c` | Flex sensors, FSR, battery percentage |
| `src/tremor_filter.c` | Moving average, Butterworth, Kalman, WFLC, auto notch |
| `src/cursor.c` | Tilt and pinches to mouse reports |
| `src/ble_app.c`, `src/mouse_link.c` | Bluetooth connection, low-latency mouse path |
| `src/ml_score.c` | Rehab score, tremor detector |
| `src/session_log.c` | 64-byte session records in data flash |

For a guided tour, read the [firmware guide](../docs/notes/firmware-guide.md).
