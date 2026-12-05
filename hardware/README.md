# Hardware wiring

The stable targets use two ESP32 Dev Modules. The wiring below follows the [stable drone](../firmware/stable/drone/droneFreeRTOS.ino) and [stable remote](../firmware/stable/remote/remoteWithDisplay.ino) sketches.

Review the [hardware safety and liability notice](../README.md#hardware-safety-and-liability) before wiring or powering the hardware.

## Drone controller

| Connection | GPIO | Notes |
| --- | --- | --- |
| ESC 1 | 13 | Front right, counterclockwise |
| ESC 2 | 12 | Back right, clockwise |
| ESC 3 | 14 | Front left, clockwise |
| ESC 4 | 27 | Back left, counterclockwise |
| I?C sensors | SDA 21, SCL 22 | MPU6050, BME280, AHT21, BH1750, ENS160 |
| GPS UART | RX 16, TX 17 | 9600 baud, cross RX and TX |
| UV sensor | 36 | GUVA-S12SD analog output |
| Battery sense | 35 | ADC through a voltage divider |

The ESC signal range is 1000?2000 ?s at 50 Hz. The battery calculation assumes the divider output is one fifth of the pack voltage. The project used 30 k? and 7.5 k? resistors for that ratio. Keep the ADC input within the ESP32's limits.

## Both NRF24L01+ modules

| Signal | GPIO |
| --- | --- |
| CE | 4 |
| CSN | 5 |
| SCK | 18 |
| MOSI | 23 |
| MISO | 19 |

Use a stable 3.3 V supply for the RF modules and a common ground with the ESP32.

## Display remote

| Connection | GPIO |
| --- | --- |
| Joystick 1 X, Y, button | 39, 36, 33 |
| Joystick 2 X, Y, button | 34, 35, 32 |
| Arm toggle | 27 |
| Flight mode toggle | 14 |
| OLED I?C | SDA 21, SCL 22 |

The stable remote probes OLED addresses 0x3C and 0x3D.

## Development indicators

The development FreeRTOS drone defines four navigation lights, a white status light, and a buzzer.

| Output | GPIO |
| --- | --- |
| Front right green | 32 |
| Back right green | 33 |
| Back left red | 25 |
| Front left red | 2 |
| White status | 15 |
| Buzzer | 26 |
