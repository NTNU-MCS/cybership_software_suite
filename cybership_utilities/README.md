# Cybership Utilities

The **Cybership Utilities** package is part of the CyberShip Software Suite. It provides a set of utility functions and common launch arguments to help integrate and run CyberShip applications within a ROS 2 environment.

## Overview

This package offers:

- **Utility constants:** Predefined vessel model names such as `voyager`, `enterprise`, `drillship`. See [`cybership_utilities.utilities`](./cybership_utilities/utilities.py) for details.
- **Helper functions:**
  - `sanitize_hostname_for_ros2`: Sanitizes hostnames to generate valid ROS 2 node names.
  - `anon`: Generates an anonymous ROS 2 node name using the system hostname and a UUID.
- **Common launch arguments:** A predefined list of launch arguments (e.g., `vessel_model`, `vessel_name`, `param_file`, `use_sim_time`) for use in ROS 2 launch files. See [`cybership_utilities.launch.py`](./cybership_utilities/launch.py).

## Usage

You can use the provided utility functions and launch arguments in your ROS 2 launch files. For example, import the functions from the launch script:

```python
from cybership_utilities import launch
```

Then use `sanitize_hostname_for_ros2` or `anon` in your launch configurations, and include `COMMON_ARGUMENTS` to standardize launch argument handling.

## Dashboard

```bash
ros2 launch cybership_utilities ui.launch.py
```

Open `http://<computer>:8001`. The page connects to ROS 2 through
[rosbridge](https://github.com/RobotWebTools/rosbridge_suite) on port 9090, which the launch file
starts too. It lists the vessels that have odometry. Choosing what drives a
vessel takes two steps:

1. **Lifecycle nodes:** the state of every lifecycle node of the vessel, with the transitions that
   are possible from there.
2. **Topics:** which topic the force and velocity multiplexers pass on. Other topics can be added.

It does not use the `controller_selector` of `cybership_controller`, which does both at once.

| File | Contents |
|---|---|
| `html/app.js` | The page |
| `html/ros.js` | Services, topics, actions, lifecycle nodes and parameters over rosbridge |
| `html/vendor/` | The `roslib` library, so the page works without internet |

Anyone who can reach port 9090 can send any ROS message, so only use it on the lab network.
