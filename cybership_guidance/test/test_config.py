"""Every vessel's configuration must fit the parameters of the nodes."""
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from cybership_utilities.parameters import check_config

from cybership_guidance.straight_line_guidance_parameters import straight_line_guidance

CONFIG = Path(get_package_share_directory("cybership_config")) / "config"
VESSELS = ["voyager", "enterprise", "drillship"]


@pytest.mark.parametrize("vessel", VESSELS)
def test_config(vessel):
    check_config(straight_line_guidance, str(CONFIG / vessel / "guidance_straight_line.yaml"))
