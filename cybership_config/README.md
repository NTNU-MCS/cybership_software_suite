# Cybership Config Package

The `cybership_config` package is part of the Cybership Software Suite, providing configuration files for various Cybership vessel components. This package centralizes configuration settings to make it easier to manage parameters across the entire system.

## Contents

`config/<vessel_model>/` holds the values for each vessel:

| File | Used by | Parameters |
|---|---|---|
| `controller_position.yaml` | Position controller | [position_controller](../docs/parameters/position_controller.md) |
| `controller_velocity.yaml` | Velocity controller | [velocity_controller](../docs/parameters/velocity_controller.md) |
| `thrust_allocation.yaml` | Thrust allocation | [thrust_allocation](../docs/parameters/thrust_allocation.md) |
| `guidance_straight_line.yaml` | Straight-line guidance | [straight_line_guidance](../docs/parameters/straight_line_guidance.md) |
| `simulator.yaml` | Simulator | [simulator](../docs/parameters/simulator.md) |

The other files configure the hardware drivers and the localization on the vessel.

## Dependencies

The package has minimal dependencies:
- `ament_cmake` (build dependency)
