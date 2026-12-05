# Firmware

Build commands run from the repository root. For Arduino IDE, follow the [copy and upload guide](../README.md#copy-and-upload-with-arduino-ide).

| Variant | Drone sketch | Matching remote sketch | Build |
| --- | --- | --- | --- |
| Stable | [droneFreeRTOS.ino](stable/drone/droneFreeRTOS.ino) | [remoteWithDisplay.ino](stable/remote/remoteWithDisplay.ino) | `pio run -e stable_drone -e stable_remote` |
| Development | [droneFreeRTOS.ino](development/drone/droneFreeRTOS.ino) | [remoteWithDisplay.ino](development/remote/remoteWithDisplay.ino) | `pio run -e development_drone -e development_remote` |

Both FreeRTOS drone sketches use [flight_control_math.h](../include/flight_control_math.h). Copy this header beside the `.ino` when using Arduino IDE. The stable packet pair uses 24 bytes for telemetry. The development packet pair uses 28 bytes and includes higher-precision GPS coordinates. Both use 12-byte control packets.

[FastControlRemote.ino](development/remote/FastControlRemote.ino) is an experimental remote with an older radio and control configuration. [flight_controller-v2.cpp](development/drone/flight_controller-v2.cpp) is an experimental Wi-Fi controller. The standalone [web dashboard](../tools/README.md) has its own bench-test workflow.

See [version management](VERSION_MANAGEMENT.md) for how the variants are maintained and [archive/](../archive/) for earlier revisions.
