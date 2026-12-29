import launch
import launch.substitutions
import launch_ros.actions
from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS


def generate_launch_description():

    ld = launch.LaunchDescription()

    for arg in ARGUMENTS:
        ld.add_action(arg)

    ld.add_action(launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="cybership_controller",
        executable="controller_selector_node.py",
        name="controller_selector",
        output="screen",
        respawn=True,
        respawn_delay=5,
    ))

    return ld
