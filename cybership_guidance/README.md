# Cybership Guidance

Guidance for CyberShip vessels. A guidance node either sends commands to a
controller node, or imports a controller from `cybership_controller` and sends
the force itself.

| Node | What it does | Output topic |
|---|---|---|
| `los_guidance_server.py` | Follows a path of waypoints (action `los_guidance`) and stops when it arrives | `control/velocity/command/los` |
| `straight_line_node.py` | Follows a straight line at a set speed and heading, using its own tracking controller | `control/force/command/manual` |

`los_guidance_client.py` is a demo that sends random waypoints.

## Line-of-sight guidance

```bash
ros2 run cybership_guidance los_guidance_server.py --ros-args -r __ns:=/voyager
```

Its parameters are described in [los_guidance](../docs/parameters/los_guidance.md).

## Straight-line guidance

```bash
ros2 launch cybership_guidance straight_line.launch.py vessel_name:=voyager vessel_model:=voyager
```

`control.law` selects the tracking controller, `feedback_linearization` or
`body_frame_pid`. It is set for each vessel, together with the gains, in
`cybership_config/config/<vessel_model>/guidance_straight_line.yaml`. All
parameters are described in
[straight_line_guidance](../docs/parameters/straight_line_guidance.md), and the
points of the line at the top of `nodes/straight_line_node.py`.
