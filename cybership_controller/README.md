# Cybership Controller

Position and velocity control, and thrust allocation, for CyberShip vessels.
Guidance is in `cybership_guidance`.

## Levels

Each level turns its input into a command for a level below it.

| Level | Python module | Node | Output topic |
|---|---|---|---|
| Position control | `cybership_controller.position` | `position_control_node.py` | `control/force/command/position` |
| Velocity control | `cybership_controller.velocity` | `velocity_control_node.py` | `control/force/command/velocity` |
| Thrust allocation | `cybership_controller.allocation` | `thrust_allocation_node.py` | `thruster/*/command` |

The output topics are those set by the launch files. The `force_mux` node
selects which force command reaches the thrust allocation, and `velocity_mux`
does the same for velocity commands.

Position and velocity control and thrust allocation are lifecycle nodes. An
inactive controller does not listen or compute, so it uses no CPU. When
activated, it starts from a clean state.

## Choosing a controller

This takes two steps, which do not know of each other: activating the controller,
and selecting its topic in the multiplexer. Do them in this order, so that the
vessel always gets a force:

```bash
ros2 lifecycle set /voyager/velocity_controller activate
ros2 service call /voyager/force_mux/select topic_tools_interfaces/srv/MuxSelect "{topic: control/force/command/velocity}"
ros2 lifecycle set /voyager/position_controller deactivate
```

The dashboard in `cybership_utilities` has buttons for both steps. A controller
that is active without being selected keeps integrating its error, so deactivate
it before selecting it again.

The multiplexer has these topics, and `force_mux/add` adds others:

| Topic | For |
|---|---|
| `control/force/command/position` | Position control |
| `control/force/command/velocity` | Velocity control |
| `control/force/command/teleop` | The joystick |
| `control/force/command/manual` | Straight-line guidance, or your own commands |
| `control/force/command` | Your own commands |

At startup, and after a restart, a controller is active if its launch argument
`autostart` is true and inactive otherwise. The multiplexers start with the topic
in `initial_topic`. With `dp.launch.py`, position control is active and selected.

## Commands must keep coming

Every level stops when the one above it goes silent for 0.5 s, so send commands
faster than 2 Hz, preferably at 10 Hz or more:

| Level | When no command arrives | Parameter |
|---|---|---|
| Thrust allocation | Commands zero to all thrusters | `command_timeout` |
| Simulated thrusters | Stop | `command_timeout` of the simulator |
| Real thrusters | Stop | `safety_timeout` in `cybership_thrusters` |

This does not notice a sender that keeps repeating an old command.

## Controllers

The controllers are plain Python classes without ROS, so guidance nodes can
import them too.

| Class | Law |
|---|---|
| `position.PosePIDController` | PID on pose with feedforward of acceleration and drag |
| `position.FeedbackLinearizationController` | PD on pose, cancels damping and Coriolis forces |
| `position.BodyFramePIDController` | PID on pose in the body frame, cancels damping |
| `velocity.RffVelocityController` | PID on velocity with reference feedforward |

## Launch files

`cybership_bringup` starts the complete dynamic positioning system:

```bash
ros2 launch cybership_bringup dp.launch.py vessel_name:=voyager vessel_model:=voyager
```

The parts can also be launched separately:

```bash
ros2 launch cybership_controller thrust_allocation.launch.py vessel_name:=voyager vessel_model:=voyager
ros2 launch cybership_controller velocity_controller.launch.py vessel_name:=voyager vessel_model:=voyager
ros2 launch cybership_controller position_controller.launch.py vessel_name:=voyager vessel_model:=voyager
```

Gains and vessel dimensions are read from
`cybership_config/config/<vessel_model>/controller_*.yaml`, and the thruster
layout from `thrust_allocation.yaml` in the same folder.

## Parameters

Each node's parameters are defined in `params/`, which also generates the code
that reads and checks them. A node refuses to start when a required parameter is
missing or a value is not allowed. They are described in:

- [position_controller](../docs/parameters/position_controller.md)
- [velocity_controller](../docs/parameters/velocity_controller.md)
- [thrust_allocation](../docs/parameters/thrust_allocation.md)

After changing a file in `params/`, run `docs/parameters/generate.sh`. The tests
check the configuration of every vessel, including for misspelled names.
