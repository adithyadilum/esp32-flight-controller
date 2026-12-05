# ESP32 hardware examples

Each example is an independent Arduino sketch. Open the linked `.ino` in Arduino IDE, select **ESP32 Dev Module** and the board's port, then click **Verify** or **Upload**. Use **115200 baud** in Serial Monitor. The examples use Arduino-ESP32 **2.0.17**, the same core version as the [firmware build](../README.md#copy-and-upload-with-arduino-ide).

Install the libraries listed below from Arduino IDE Library Manager and accept the dependency prompts. I²C examples use SDA on GPIO 21 and SCL on GPIO 22.

| Sketch | Purpose | Libraries |
| --- | --- | --- |
| [bmp280_test](sensor_tests/bmp280_test/bmp280_test.ino) | Reports pressure, temperature, and approximate altitude. Checks I²C addresses 0x76 and 0x77. | Adafruit BMP280 Library 2.6.8 |
| [mpu6050_test](sensor_tests/mpu6050_test/mpu6050_test.ino) | Reports accelerometer, gyroscope, and temperature readings. | Adafruit MPU6050 2.2.6 |
| [mpu6050_bmp280_test](sensor_tests/mpu6050_bmp280_test/mpu6050_bmp280_test.ino) | Checks the IMU and barometer on the same I²C bus. | Adafruit MPU6050 2.2.6, Adafruit BMP280 Library 2.6.8 |
| [pca9548a_test](sensor_tests/pca9548a_test/pca9548a_test.ino) | Verifies the I²C multiplexer control register at 0x70 and checks all eight channel selections. | ESP32 core only |
| [gps_test](sensor_tests/gps_test/gps_test.ino) | Parses a 9600 baud NMEA stream. Connect the GPS TX pin to ESP32 GPIO 16 and share ground. | TinyGPSPlus 1.0.3 |
| [imu_calibration](sensor_tests/imu_calibration/imu_calibration.ino) | Reports stationary MPU6050 bias and mounting angles. Keep the board flat and still with the sensor's positive Z axis up. | Adafruit MPU6050 2.2.6 |
| [motor_test](component_tests/motor_test/motor_test.ino) | Bench-tests four ESCs and the legacy RF24 control and telemetry link. | RF24 1.5.0, ESP32Servo 1.2.1, Adafruit MPU6050 2.2.6, Adafruit BME280 Library 2.2.4, Adafruit CCS811 Library 1.1.3, BH1750 1.3.0, TinyGPSPlus 1.0.3 |
| [wifi_esc_test](component_tests/wifi_esc_test/wifi_esc_test.ino) | Checks ESC outputs from a browser connected to an ESP32 access point. | ESP32Servo 1.2.1 |

## ESC bench tests

Review the [hardware safety and liability notice](../README.md#hardware-safety-and-liability) before running either test.

Remove the propellers before either ESC test. `motor_test` sends a maximum-to-minimum calibration sequence on startup. After calibration, set the throttle to minimum and press Button 2 on the [legacy bench transmitter](../archive/legacy_versions/remote_control.cpp) to arm. Button 1 or a lost radio signal returns outputs to minimum. This sketch uses the legacy channel 76 and packet layout.

For `wifi_esc_test`, copy [wifi_esc_secrets.example.h](component_tests/wifi_esc_test/wifi_esc_secrets.example.h) to `wifi_esc_secrets.h` beside the sketch. Set an access point name and an 8–63 character password in the local file. After upload, join the access point and open the address printed to Serial Monitor. Move a slider and release it to set the associated output. Outputs start at minimum and return to minimum when the last station disconnects from the access point.
