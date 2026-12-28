import numpy as np
import pytest
from geometry_msgs.msg import Wrench

from cybership_controller.allocation.thrusters import fill_wrench


@pytest.mark.parametrize(
    "force",
    [
        np.array([[1.0], [2.0]]),  # (2, 1) column vector
        np.array([1.0, 2.0]),  # (2,) flat vector
        np.array([[1.0, 2.0]]),  # (1, 2) row vector
    ],
)
def test_two_components(force):
    msg = Wrench()
    fill_wrench(msg, force)
    assert (msg.force.x, msg.force.y) == (1.0, 2.0)


def test_fixed_thruster_has_no_y_force():
    msg = Wrench()
    fill_wrench(msg, np.array([[1.0]]))
    assert (msg.force.x, msg.force.y) == (1.0, 0.0)
