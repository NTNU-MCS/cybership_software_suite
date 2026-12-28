# Cybership Simulator

Simulates a vessel with a simplified hull model from
[shoeboxpy](https://github.com/incebellipipo/shoeboxpy). It has the same topics
as the real vessel: it takes `thruster/<name>/command` and publishes
`measurement/odom` and `measurement/pose`.

```bash
ros2 launch cybership_simulator voyager.launch.py vessel_name:=voyager
```

`enterprise.launch.py` and `drillship.launch.py` start the other vessels, and
`multi_vessel.launch.py` starts Voyager and Drillship together. Add
`use_gui:=false` to run without RViz.

## Testing robustness

The simulated vessel is described in
`cybership_config/config/<vessel_model>/simulator.yaml`, separately from what the
controllers believe about it:

| | Simulated vessel | Controller's model |
|---|---|---|
| Thrusters | `simulator.yaml` | `thrust_allocation.yaml` |
| Hull | `simulator.yaml` | `controller_position.yaml`, `controller_velocity.yaml` |

They do not have to agree. To see how a controller copes with a wrong model, for
example move a thruster or change the draft in `simulator.yaml` only.

The parameters are described in [simulator](../docs/parameters/simulator.md).
