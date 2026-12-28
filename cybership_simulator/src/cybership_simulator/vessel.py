"""A simulated vessel: the hull model with its thrusters, without ROS."""
import math

import numpy as np
from shoeboxpy.model6dof import Shoebox


class Thruster:
    """Limits a command and turns it into a force on the hull."""

    def __init__(self, params):
        self.params = params
        x, y, z = params.position
        if params.type == "fixed":
            directions = [(math.cos(params.angle), math.sin(params.angle), 0.0)]
        else:
            directions = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
        # Force and torque in the body frame per unit of force, one column for
        # each direction the thruster can push in
        self.configuration = np.array(
            [[*d, *np.cross((x, y, z), d)] for d in directions]).T
        self.tau = np.zeros(6)

    def command(self, fx: float, fy: float) -> tuple:
        """Apply a command and return it as limited by the thruster."""
        force = [fx, fy][:self.configuration.shape[1]]
        if self.params.limit > 0.0:
            force = [min(max(f, -self.params.limit), self.params.limit) for f in force]
        if math.hypot(*force) < self.params.deadband:
            force = [0.0] * len(force)
        self.tau = self.configuration @ force * self.params.gain
        return force[0], force[1] if len(force) > 1 else 0.0


class SimulatedVessel:

    def __init__(self, params):
        self.thrusters = {
            name: Thruster(params.layout.get_entry(name)) for name in params.thrusters}
        self.reset(params)

    def reset(self, params) -> None:
        """Return to the initial conditions, with all thrusters stopped."""
        position = params.initial_conditions.position
        velocity = params.initial_conditions.velocity
        self.hull = Shoebox(
            L=params.hull.length,
            B=params.hull.beam,
            T=params.hull.draft,
            GM_phi=params.hull.gm_phi,
            GM_theta=params.hull.gm_theta,
            eta0=np.array([position.x, position.y, 0.0, 0.0, 0.0, position.yaw]),
            nu0=np.array([velocity.surge, velocity.sway, 0.0, 0.0, 0.0, velocity.yaw_rate]),
        )
        for thruster in self.thrusters.values():
            thruster.tau = np.zeros(6)

    def step(self, dt: float) -> None:
        tau = sum(thruster.tau for thruster in self.thrusters.values())
        self.hull.step(tau=tau, dt=dt)


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> tuple:
    """Return the quaternion (x, y, z, w) of roll, then pitch, then yaw."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )
