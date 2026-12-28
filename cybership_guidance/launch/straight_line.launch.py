import launch
import launch.substitutions
import launch_ros.actions
import launch_ros.substitutions

from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS


def generate_launch_description():

    ld = launch.LaunchDescription()

    for arg in ARGUMENTS:
        ld.add_action(arg)

    ld.add_action(
        launch_ros.actions.Node(
            namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
            package="cybership_guidance",
            executable="straight_line_node.py",
            name="straight_line_guidance",
            parameters=[
                launch.substitutions.PathJoinSubstitution(
                    [
                        launch_ros.substitutions.FindPackageShare("cybership_config"),
                        "config",
                        launch.substitutions.LaunchConfiguration("vessel_model"),
                        "guidance_straight_line.yaml",
                    ]
                )
            ],
            output="screen",
        )
    )

    return ld
