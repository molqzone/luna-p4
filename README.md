# luna-p4

Minimal ESP32-P4 firmware repository based on native ESP-IDF v6.0, with `libxr` vendored at the repository root.

## Prerequisites

- ESP-IDF v6.0 installed and exported in the current shell
- `idf.py` available on `PATH`
- Git submodules initialized

If you do not have ESP-IDF yet, follow the official ESP-IDF v6.0 setup instructions for ESP32-P4, then return to this repository.

## Project Layout

- `CMakeLists.txt`: top-level ESP-IDF project entry
- `main/`: application component that directly includes `libxr/CMake/esp32.cmake`
- `libxr/`: upstream `https://github.com/Jiu-xiao/libxr` source tree
- `sdkconfig.defaults`: default target seed for `esp32p4`

## Build

```bash
git submodule update --init --recursive
```

```bash
idf.py set-target esp32p4
idf.py build
```

## Flash

```bash
idf.py -p <PORT> flash monitor
```

## Notes

- This repository intentionally stays minimal so it can serve as a clean ESP32-P4 starting point.
- `libxr` is integrated exactly through its upstream `CMake/esp32.cmake` helper from `main/CMakeLists.txt`.
- The first version does not include board support, additional wrapper components, tests, or CI.
