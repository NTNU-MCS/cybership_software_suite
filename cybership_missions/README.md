# Cybership Missions

Scripts that run experiments with a vessel or the simulator. They need the
dynamic positioning system to be running:

```bash
ros2 launch cybership_bringup dp.launch.py vessel_name:=voyager vessel_model:=voyager
ros2 run cybership_missions mission.py
```

| Script | What it does | Vessel |
|---|---|---|
| `mission.py` | A short example: poses, a velocity, and waiting. Start from this one | voyager |
| `mission_drillship.py` | Runs a list of position, velocity, force and wait actions. The most recent version | drillship |
| `mission_1.py` | An earlier version of `mission_drillship.py` with another list of actions | voyager |
| `four_corner_client.py` | Visits the corners of a square | voyager |
| `velocity_control_test.py` | Sends velocity commands to test the velocity controller | voyager |
| `pid_position_server.py` | An earlier position controller | voyager |
