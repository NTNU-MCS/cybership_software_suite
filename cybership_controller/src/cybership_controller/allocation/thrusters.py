"""Builds the thrusters and the allocator from the thrust_allocation parameters."""
import numpy as np
import skadipy


def build_actuators(params) -> list:
    actuators = []
    for name in params.thrusters:
        thruster = params.layout.get_entry(name)
        attributes = {
            "name": name,
            "saturation_limit": thruster.saturation_limit,
            "rate_limit": thruster.rate_limit,
        }
        position = skadipy.toolbox.Point(list(thruster.position))
        if thruster.type == "fixed":
            actuators.append(skadipy.actuator.Fixed(
                position=position,
                orientation=skadipy.toolbox.Quaternion(
                    axis=(0.0, 0.0, 1.0), radians=thruster.angle),
                weight=thruster.weight,
                extra_attributes=attributes,
            ))
        else:
            attributes["reference_angle"] = thruster.reference_angle
            attributes["desired_force"] = list(thruster.desired_force)
            actuators.append(skadipy.actuator.Azimuth(
                position=position,
                weight=thruster.weight,
                extra_attributes=attributes,
            ))
    return actuators


def build_allocator(params, actuators: list):
    """Return an allocator for surge, sway and yaw."""
    components = [
        skadipy.allocator.ForceTorqueComponent.X,
        skadipy.allocator.ForceTorqueComponent.Y,
        skadipy.allocator.ForceTorqueComponent.N,
    ]
    if params.allocator.type == "pseudo_inverse":
        allocator = skadipy.allocator.PseudoInverse(
            actuators=actuators, force_torque_components=components)
    else:
        # Imported here because only this allocator needs it
        import skadipy.allocator.reference_filters as reference_filters

        allocator = reference_filters.MinimumMagnitudeAndAzimuth(
            actuators=actuators,
            force_torque_components=components,
            gamma=params.allocator.gamma,
            mu=params.allocator.mu,
            rho=params.allocator.rho,
            time_step=1.0 / params.frequency,
            control_barrier_function=skadipy.safety.ControlBarrierFunctionType.SUMSQUARE,
        )
    allocator.compute_configuration_matrix()
    return allocator


def fill_wrench(msg, force) -> None:
    """Write a thruster's force, with one or two components, to a Wrench."""
    force = np.asarray(force, dtype=np.float64).ravel()
    msg.force.x = float(force[0])
    msg.force.y = float(force[1]) if force.size > 1 else 0.0
