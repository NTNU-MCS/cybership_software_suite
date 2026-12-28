"""Every vessel's configuration must fit the parameters of the nodes."""
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from cybership_utilities.parameters import check_config

from cybership_simulator.simulator_parameters import simulator

CONFIG = Path(get_package_share_directory("cybership_config")) / "config"
VESSELS = ["voyager", "enterprise", "drillship"]


@pytest.mark.parametrize("vessel", VESSELS)
def test_config(vessel):
    check_config(simulator, str(CONFIG / vessel / "simulator.yaml"))
