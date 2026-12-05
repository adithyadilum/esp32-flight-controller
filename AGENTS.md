# Repository guide

## Layout

- `firmware/stable/` holds the default drone and display remote pair. `firmware/development/` holds experimental variants.
- `include/flight_control_math.h` is the shared implementation for the two FreeRTOS drone sketches. `tests/flight_control_math_test.cpp` tests it on a host compiler.
- `src/` holds PlatformIO entry points. `tools/web_dashboard.cpp` is a separate bench firmware target.
- `examples/` contains Arduino sketches with matching folder and `.ino` names. `archive/` contains earlier revisions.

## Build and verify

Run these commands from the repository root.

```sh
python -m pip install -r requirements-dev.txt
pio run -e stable_drone -e stable_remote -e development_drone -e development_remote -e web_dashboard
c++ -std=c++11 -Wall -Wextra -Werror -pedantic -Iinclude tests/flight_control_math_test.cpp -o .pio/flight_control_math_test
./.pio/flight_control_math_test
```

Run the builds relevant to the files changed. Note which checks were done on the host and which need connected hardware.

## Working conventions

- Use `platformio.ini` as the reference for ESP32 and library versions. Keep Arduino IDE copy instructions and required headers in sync with source changes.
- Keep drone and remote packet layouts paired. Stable and development telemetry use different layouts. Update board mappings and documentation together if GPIO assignments change.
- Use the example settings headers for configuration. Put credentials in the ignored local copies and omit them from diagnostics and patches.
- Keep commits focused and use Conventional Commit subjects.
