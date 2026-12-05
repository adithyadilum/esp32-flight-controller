# Firmware version management

The `stable/` directory is the default pair used by PlatformIO. The `development/` directory contains experimental variations, including a GPS telemetry layout with higher coordinate precision and support for navigation lights and a buzzer. The [firmware guide](README.md) lists the compatible pairs and their build commands.

## Maintaining variants

- Match changes to packet layouts and radio settings on both sides of a pair, and document the compatibility impact.
- Build the affected targets and run the [control math tests](../CONTRIBUTING.md#build-and-test-locally).
- Record bench checks for hardware-facing changes before promoting them to the stable pair. Tie hardware changes to the wiring reference and include board and peripheral revisions.
- Use Git history and tags to reference a release or recover an earlier revision. The [archive](../archive/) preserves the project's earlier sketches.

## Historical milestones

- August 7, 2025. The original v4.0 milestone integrated RF control and ESC output. [Status notes](../docs/CURRENT_STATUS_AUGUST_7.md)
- August 18, 2025. Development added higher GPS precision and refined the radio, IMU, and PID loops. [Status notes](../docs/CURRENT_STATUS_AUGUST_18.md)
