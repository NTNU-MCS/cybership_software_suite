from types import SimpleNamespace

import numpy as np
import pytest

from cybership_controller.position import PosePIDController
from cybership_controller.position.reference_filter import Rz

HEADINGS = np.radians([0.0, 45.0, 90.0, 135.0, 180.0, -100.0])
MODEL = SimpleNamespace(
    M_eff=np.array([[20.0, 0.0, 0.0], [0.0, 30.0, 1.5], [0.0, 1.5, 2.0]]),
    D=np.diag([5.0, 7.0, 0.5]))
NO_MODEL = SimpleNamespace(M_eff=np.zeros((3, 3)), D=np.zeros((3, 3)))


def controller(model=MODEL, kp=1.6, ki=0.2, kd=0.5):
    return PosePIDController(
        model, kp_pos=kp, ki_pos=ki, kd_pos=kd, kp_yaw=kp, ki_yaw=ki, kd_yaw=kd,
        max_integral_pos=1.0, max_integral_yaw=1.0)


@pytest.mark.parametrize("heading", HEADINGS)
def test_damping_opposes_the_velocity(heading):
    eta = np.array([1.0, 2.0, heading])
    nu = np.array([0.3, -0.2, 0.1])
    tau = controller(NO_MODEL).compute_tau(eta, nu, eta, np.zeros(3), np.zeros(3), dt=0.05)
    np.testing.assert_allclose(tau, -0.5 * nu, atol=1e-12)


@pytest.mark.parametrize("heading", HEADINGS)
def test_same_force_at_every_heading(heading):
    """Turning the vessel and its reference together does not change the force."""
    turn = Rz(heading)

    def force(turn, heading):
        pid = controller()
        for _ in range(20):
            tau = pid.compute_tau(
                eta=turn @ [0.1, -0.2, 0.0] + [0.0, 0.0, heading],
                nu=np.array([0.2, 0.1, -0.05]),
                eta_d=turn @ [0.4, 0.3, 0.0] + [0.0, 0.0, heading + 0.2],
                eta_d_dot=turn @ [0.15, -0.1, 0.02],
                eta_d_ddot=turn @ [0.01, 0.03, -0.01],
                dt=0.05)
        return tau

    np.testing.assert_allclose(force(turn, heading), force(np.eye(3), 0.0), atol=1e-12)


@pytest.mark.parametrize("heading", HEADINGS)
def test_feedforward_moves_the_model_along_the_reference(heading):
    """Without any error, the force gives the model the acceleration of the reference."""
    turn_rate = 0.3
    eta = np.array([0.0, 0.0, heading])
    velocity = np.array([0.2, -0.1, turn_rate])  # In the world frame
    acceleration = np.array([0.03, 0.02, 0.01])
    nu = Rz(heading).T @ velocity
    tau = controller().compute_tau(eta, nu, eta, velocity, acceleration, dt=0.05)

    # The body velocity a moment later, by finite differences
    dt = 1e-6
    nu_next = Rz(heading + turn_rate * dt).T @ (velocity + acceleration * dt)
    nu_dot = np.linalg.solve(MODEL.M_eff, tau - MODEL.D @ nu)
    np.testing.assert_allclose(nu_dot, (nu_next - nu) / dt, atol=1e-5)


@pytest.mark.parametrize("heading", HEADINGS)
def test_position_error_gives_force_towards_the_goal(heading):
    eta = np.array([0.0, 0.0, heading])
    goal = np.array([1.0, 0.5, heading])
    tau = controller(ki=0.0).compute_tau(
        eta, np.zeros(3), goal, np.zeros(3), np.zeros(3), dt=0.05)
    np.testing.assert_allclose(Rz(heading) @ tau, [1.6, 0.8, 0.0], atol=1e-12)
