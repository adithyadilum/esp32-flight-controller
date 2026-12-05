# Contributing

Report reproducible problems through the [issue tracker](https://github.com/adithyadilum/esp32-flight-controller/issues). Include the target, board and modules, commit, and relevant serial output. For sensitive security reports, see the [security policy](SECURITY.md).

## Build and test locally

Install the pinned PlatformIO Core from the repository root, or use the PlatformIO IDE extension.

```sh
python -m pip install -r requirements-dev.txt
pio run -e stable_drone -e stable_remote -e development_drone -e development_remote -e web_dashboard
```

Run the PID and motor mixer tests with a C++11 compiler. On Windows, use the equivalent command in your compiler's shell and give the executable an `.exe` suffix.

```sh
mkdir -p .pio
c++ -std=c++11 -Wall -Wextra -Werror -pedantic -Iinclude tests/flight_control_math_test.cpp -o .pio/flight_control_math_test
./.pio/flight_control_math_test
```

The math tests run without an ESP32. For changes to motor outputs, radio behavior, or sensor handling, include any relevant bench results with the propellers removed. Identify hardware checks you could not run.

## Submit a change

Keep each pull request focused and include the behavior it changes and how you verified it. Use a Conventional Commit subject such as `fix(drone): discard expired GPS fixes` or `docs: clarify Arduino IDE setup`.

- Keep display remotes paired with the corresponding drone version. If radio payloads change, describe the compatibility impact and update both sides and the firmware guide.
- Keep sensor and motor pin changes tied to a documented hardware revision, and put shared control math in `include/flight_control_math.h` with focused tests.
- Put standalone hardware sketches under `examples/` in folders that match their `.ino` filenames. Add dependencies and wiring in the examples guide.
- Copy the relevant credential template to a local settings header and keep passwords and tokens out of patches and logs.

Keep reviews respectful and focused on reproducible behavior. Contributions are made under the [MIT License](LICENSE).
