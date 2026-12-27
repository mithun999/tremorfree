# Firmware

C code for the Renesas RA6E2, built with CMake, Ninja and [Arm Toolchain for Embedded](https://github.com/arm/arm-toolchain/releases) 21.1.1. Our code is in `src`.

Set `ARM_LLVM_TOOLCHAIN_PATH` to the toolchain's `bin` folder and `RASC_EXE_PATH` to the Renesas Smart Configurator (on Linux, `/bin/true` works), then run:

```bash
cmake -G Ninja -B build/Debug -DCMAKE_BUILD_TYPE=Debug -DCMAKE_TOOLCHAIN_FILE=cmake/llvm.cmake .
cmake --build build/Debug
```

Take the battery out, then flash `build/Debug/new.elf` over the board's USB port.

| File | Job |
|---|---|
| `src/hal_entry.c` | Start-up and the 100 Hz loop |
| `src/imu.c`, `src/mpu6050.c` | Hand tilt |
| `src/analog.c`, `src/battery.c` | Finger sensors and battery level |
| `src/tremor_filter.c` | Tremor filters |
| `src/cursor.c` | Tilt and pinches to mouse actions |
| `src/ble_app.c`, `src/mouse_link.c` | Bluetooth |
