# ESP32 Flight Controller

Firmware for an ESP32-based weather quadcopter and its handheld remote. The drone runs FreeRTOS tasks for sensor sampling, PID stabilization, and motor output. An NRF24L01+ link carries control packets and returns telemetry to the remote's OLED. The project also includes a Wi-Fi dashboard for bench testing.

[![Firmware CI](https://github.com/adithyadilum/esp32-flight-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/adithyadilum/esp32-flight-controller/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

## Hardware safety and liability

**Use this project at your own risk.** Wiring errors, unexpected motor movement, and propellers can damage hardware or property and cause physical injury. Disconnect power before changing the wiring, and remove the propellers before bench testing motors, ESCs, or control code.

The firmware and documentation are provided as is under the [MIT License](LICENSE). To the extent permitted by applicable law, the project authors and contributors disclaim liability for hardware damage, other property damage, or physical injury arising from building, modifying, testing, or operating hardware with this project.

## Build and upload with PlatformIO

Use an ESP32 Dev Module (`esp32dev`) and the PlatformIO IDE extension, or install PlatformIO Core with `python -m pip install -r requirements-dev.txt`. Check the [hardware pin assignments](hardware/README.md) before wiring.

Run these commands from the repository root. The default build compiles both stable targets. Connect each board separately and upload its matching target.

```sh
pio run
pio run -e stable_drone -t upload
pio run -e stable_remote -t upload
```

| Target | Purpose |
| --- | --- |
| `stable_drone` | FreeRTOS flight controller for the stable remote |
| `stable_remote` | Handheld OLED remote with optional Firebase logging |
| `development_drone` | Development drone for the matching development remote |
| `development_remote` | Handheld remote for the development drone's telemetry format |
| `web_dashboard` | Standalone bench dashboard with its own [setup instructions](tools/README.md) |

Open the serial monitor at **115200 baud** to check startup, control responses, and telemetry on the bench.

## Copy and upload with Arduino IDE

1. In **File ? Preferences**, add `https://espressif.github.io/arduino-esp32/package_esp32_index.json` to **Additional Boards Manager URLs**. Install version **2.0.17** of **esp32 by Espressif Systems** in Boards Manager. [Espressif installation guide](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html)
2. Install the libraries for your sketch in **Library Manager**. Use the versions in [platformio.ini](platformio.ini) and accept the library dependency prompts.

   | Sketch | Libraries |
   | --- | --- |
   | Both | RF24 |
   | Drone | Adafruit MPU6050, Adafruit BME280 Library, Adafruit AHTX0, Adafruit Unified Sensor, BH1750, TinyGPSPlus, ENS160 - Adafruit Fork, ESP32Servo |
   | Remote | Adafruit GFX Library, Adafruit SSD1306, Firebase Arduino Client Library for ESP8266 and ESP32 (optional) |

3. Create a new sketch and replace the starter code with the contents of [droneFreeRTOS.ino](firmware/stable/drone/droneFreeRTOS.ino) or [remoteWithDisplay.ino](firmware/stable/remote/remoteWithDisplay.ino). Save it as `droneFreeRTOS` or `remoteWithDisplay`. For either FreeRTOS drone, copy [flight_control_math.h](include/flight_control_math.h) into the saved sketch folder beside its `.ino` file, then reopen the sketch.
4. Connect the corresponding ESP32 over USB. Select **ESP32 Dev Module** under **Tools ? Board** and the ESP32's serial port under **Tools ? Port**. Click **Verify**, then **Upload**.
5. Open **Serial Monitor** at **115200 baud** and check the startup output.

### Optional Firebase logging

Copy [remote_secrets.example.h](include/remote_secrets.example.h) to `include/remote_secrets.h` for PlatformIO or to `remote_secrets.h` beside the remote's `.ino` for Arduino IDE. Fill in your Wi-Fi settings, Realtime Database URL, and Firebase legacy token before building. Git ignores the local header. The stable remote runs RF and OLED functions with the settings blank.

## Flight controls and telemetry

The first remote toggle arms or disarms the drone. The second selects Manual or Stabilized mode. Manual mode sends stick commands through the X-frame mixer. Stabilized mode uses the onboard IMU and PID controllers in the same mixer. The ESCs expect a 50 Hz PWM signal and must already be calibrated.

The stable drone and stable display remote exchange 12-byte control packets and 24-byte telemetry packets. The development pair uses a different telemetry layout with higher GPS coordinate precision. Use the matching pair listed in the [firmware guide](firmware/README.md).

## Repository layout

| Path | Contents |
| --- | --- |
| [firmware/](firmware/) | Stable and development ESP32 sketches |
| [include/](include/) | Shared flight math and local configuration templates |
| [src/](src/) | PlatformIO entry points for the sketches |
| [examples/](examples/) | Standalone Arduino sketches for hardware checks |
| [hardware/](hardware/) | GPIO assignments and wiring references |
| [tools/](tools/) | Wi-Fi dashboard for ground tests |
| [tests/](tests/) | Host tests for PID calculations and the motor mixer |
| [docs/](docs/) | Control reference, troubleshooting, and project history |
| [archive/](archive/) | Earlier firmware revisions |

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for build and test commands, [CONTRIBUTORS.md](CONTRIBUTORS.md) for project credits, and [SECURITY.md](SECURITY.md) for private reports.

## License

[MIT License](LICENSE)
