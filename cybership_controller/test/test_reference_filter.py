import numpy as np
import pytest

from cybership_controller.position import ThirdOrderReferenceFilter

OMEGA = 0.25
DT = 0.05


def step_response(delta, seconds=120.0):
    """Follow a step from 0 to 1 in x, y and yaw."""
    reference = ThirdOrderReferenceFilter(
        dt=DT, omega=[OMEGA] * 3, delta=delta, initial_eta=[0.0, 0.0, 0.0])
    reference.set_eta_r([1.0, 1.0, 1.0])
    path = []
    for _ in range(int(seconds / DT)):
        reference.update()
        path.append(reference.eta_d.copy())
    return np.array(path)


@pytest.mark.parametrize("delta", [0.5, 0.8, 1.0, 1.5])
def test_settles_at_the_goal(delta):
    np.testing.assert_allclose(step_response([delta] * 3)[-1], 1.0, atol=1e-3)


def test_critical_damping_does_not_overshoot():
    assert step_response([1.0] * 3).max() < 1.0 + 1e-6


def test_delta_acts_on_each_axis():
    x, y, yaw = step_response([0.4, 1.0, 2.0]).T
    assert x.max() > 1.01  # Little damping: overshoots
    half = [np.argmax(axis > 0.5) for axis in (x, y, yaw)]
    assert half[0] < half[1] < half[2]  # More damping: slower


@pytest.mark.parametrize("delta", [0.8, 1.0])
def test_dynamics(delta):
    """The poles are those of (s + w)(s^2 + 2 delta w s + w^2)."""
    reference = ThirdOrderReferenceFilter(dt=DT, omega=[OMEGA] * 3, delta=[delta] * 3)
    axis = reference.Ad[np.ix_([0, 3, 6], [0, 3, 6])]
    expected = np.polymul([1, OMEGA], [1, 2 * delta * OMEGA, OMEGA**2])
    np.testing.assert_allclose(np.poly(axis), expected, atol=1e-12)
