# 🛠️ Tools Directory

This directory contains utility programs, development tools, and helper applications for the ESP32 flight controller system.

## 📁 Contents

### 🌐 Web Interface Tools

- `web_dashboard.cpp` - **Web-based control dashboard** for testing and configuration
  - Real-time telemetry display
  - Manual motor control interface
  - System status monitoring
  - Configuration parameter adjustment

## 🎯 Usage

### Web Dashboard

The web dashboard provides a browser-based interface for:

- **System Testing** - Verify all components without remote controller
- **Calibration** - Run sensor calibration and edit calibration values for the current session
- **Telemetry Monitoring** - Real-time sensor data visualization
- **Development Aid** - Debug and troubleshoot system issues

### Upload with PlatformIO

1. Copy `include/dashboard_secrets.example.h` to `include/dashboard_secrets.h` and enter the Wi-Fi network name and password. Git ignores the local copy.
2. Run `pio run -e web_dashboard -t upload` from the repository root.

### Upload with Arduino IDE

1. Install **esp32 by Espressif Systems** version **2.0.17** in Boards Manager.
2. Install the following libraries in Library Manager with their dependencies. The versions match the dashboard target in [platformio.ini](../platformio.ini).

   | Library | Version |
   | --- | --- |
   | Adafruit AHTX0 | 2.0.5 |
   | Adafruit BME280 Library | 2.2.4 |
   | Adafruit MPU6050 | 2.2.6 |
   | Adafruit Unified Sensor | 1.1.15 |
   | ArduinoJson | 7.2.1 |
   | BH1750 | 1.3.0 |
   | ESP32Servo | 1.2.1 |
   | RF24 | 1.5.0 |
   | ENS160 - Adafruit Fork | 3.0.1 |
   | TinyGPSPlus | 1.0.3 |
   | VL53L0X | 1.3.1 |

3. Create and save a sketch named `WebDashboard`. Clear the generated code in `WebDashboard.ino` and save the empty file.
4. Copy `tools/web_dashboard.cpp` into the sketch folder. Copy `include/dashboard_secrets.example.h` into that folder as `dashboard_secrets.h` and enter the Wi-Fi network name and password.
5. Reopen `WebDashboard.ino` so the IDE loads the added files. Select **ESP32 Dev Module** and the ESP32's port, then click **Upload**.

### Open the Dashboard

Open the serial monitor at 115200 baud and look for the ESP32's IP address. Open that address in a browser connected to the same network.

## 🔧 Development Tools

These tools support the development process:

- **Real-time debugging** through web interface
- **Parameter experimentation** without code changes
- **System monitoring** during development
- **Integration testing** of complete system

## ⚠️ Safety Notes

- Review the [hardware safety and liability notice](../README.md#hardware-safety-and-liability) before connecting motors or ESCs.
- **Web interface should not replace** proper remote controller for flight operations
- **Use only for ground testing** and development purposes
- **Disable web interface** for production flight operations
- **Use a private test network.** The dashboard's HTTP controls have no authentication.
- Remove the propellers before motor tests. Use **Disarm Motors** to stop an active hover throttle test.
