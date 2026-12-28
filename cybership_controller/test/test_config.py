"""Every vessel's configuration must fit the parameters of the nodes."""
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from cybership_utilities.parameters import check_config

from cybership_controller.position_controller_parameters import position_controller
from cybership_controller.thrust_allocation_parameters import thrust_allocation
from cybership_controller.velocity_controller_parameters import velocity_controller

CONFIG = Path(get_package_share_directory("cybership_config")) / "config"
VESSELS = ["voyager", "enterprise", "drillship"]


@pytest.mark.parametrize("vessel", VESSELS)
@pytest.mark.parametrize("file, parameters", [
    ("controller_position.yaml", position_controller),
    ("controller_velocity.yaml", velocity_controller),
    ("thrust_allocation.yaml", thrust_allocation),
])
def test_config(vessel, file, parameters):
    check_config(parameters, str(CONFIG / vessel / file))
