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

With `dp.launch.py`, `controller_selector_node.py` keeps one controller active,
position control at startup. Choose another one by the topic of its force:

```bash
ros2 service call /voyager/controller_selector/select topic_tools_interfaces/srv/MuxSelect "{topic: control/force/command/velocity}"
ros2 topic echo --once /voyager/controller_selector/selected
```

It activates the new controller, switches `force_mux` when the controller gives
a force, and then deactivates the old one. If something fails, the old one stays.

To only switch the multiplexer, and leave the controllers as they are, call
`controller_selector/select_topic` in the same way. The controllers can also be
activated and deactivated separately, for example to run one in the background:

```bash
ros2 lifecycle set /voyager/velocity_controller activate
```

The multiplexer has these topics, and `force_mux/add` adds others:

| Topic | For |
|---|---|
| `control/force/command/position` | Position control |
| `control/force/command/velocity` | Velocity control |
| `control/force/command/teleop` | The joystick |
| `control/force/command/manual` | Straight-line guidance, or your own commands |
| `control/force/command` | Your own commands |

A controller launched on its own is active from the start.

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
| `position.PosePIDController` | PID on pose |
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

- [controller_selector](../docs/parameters/controller_selector.md)
- [position_controller](../docs/parameters/position_controller.md)
- [velocity_controller](../docs/parameters/velocity_controller.md)
- [thrust_allocation](../docs/parameters/thrust_allocation.md)

After changing a file in `params/`, run `docs/parameters/generate.sh`. The tests
check the configuration of every vessel, including for misspelled names.
