import launch
import launch.actions
import launch.substitutions
import launch_ros.actions
import launch_ros.parameter_descriptions
from cybership_utilities.launch import anon
from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS


def generate_launch_description():

    ld = launch.LaunchDescription()
    arg_param_file = launch.actions.DeclareLaunchArgument(
        name="param",
        default_value=launch.substitutions.PathJoinSubstitution(
            [
                launch_ros.substitutions.FindPackageShare("cybership_config"),
                "config",
                launch.substitutions.LaunchConfiguration("vessel_model"),
                "controller_position.yaml",
            ]
        ),
    )
    ld.add_action(arg_param_file)
    ld.add_action(launch.actions.DeclareLaunchArgument(
        name="autostart",
        default_value="true",
        description="Activate the controller at startup, or leave it inactive",
    ))

    # arguments = list(filter(lambda a: a.name not in ["param_file", "vessel_model"], ARGUMENTS))
    for arg in ARGUMENTS:
        ld.add_action(arg)

    node_position_controller = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="cybership_controller",
        executable="position_control_node.py",
        name=f"position_controller",
        parameters=[
            launch.substitutions.LaunchConfiguration("param"),
            {"autostart": launch_ros.parameter_descriptions.ParameterValue(
                launch.substitutions.LaunchConfiguration("autostart"), value_type=bool)},
        ],
        remappings=[
            (
                "control/force/command",
                "control/force/command/position",
            ),  # Remap force command to position controller output
        ],
        output="screen",
        respawn=True,
        respawn_delay=5,
    )

    node_position_client_node = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="cybership_controller",
        executable="position_control_client_node.py",
        name=f"position_control_client",
        output="screen",
        respawn=True,
        respawn_delay=5,
    )

    ld.add_action(node_position_controller)
    ld.add_action(node_position_client_node)

    return ld
