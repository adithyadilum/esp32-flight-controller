# Shared headers and local settings

- `flight_control_math.h` contains the PID controller and X-frame mixer used by both FreeRTOS drone sketches. The [native tests](../tests/flight_control_math_test.cpp) compile this header directly.
- Copy `remote_secrets.example.h` to `remote_secrets.h` for optional Firebase logging on the display remote. See the [remote settings](../README.md#optional-firebase-logging).
- Copy `dashboard_secrets.example.h` to `dashboard_secrets.h` for the [ground-test dashboard](../tools/README.md).

Git ignores the copied settings headers. When using Arduino IDE, put the relevant files in the same folder as the `.ino` sketch.
