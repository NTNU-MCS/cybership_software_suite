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
                "controller_velocity.yaml",
            ]
        ),
    )
    ld.add_action(arg_param_file)
    ld.add_action(launch.actions.DeclareLaunchArgument(
        name="initial_topic",
        default_value="control/velocity/command",
        description="Topic that the multiplexer passes on at startup",
    ))
    ld.add_action(launch.actions.DeclareLaunchArgument(
        name="autostart",
        default_value="true",
        description="Activate the controller at startup, or leave it inactive",
    ))
    # arguments = list(filter(lambda a: a.name not in ["param_file", "vessel_model"], ARGUMENTS))
    for arg in ARGUMENTS:
        ld.add_action(arg)

    node_velocity_controller = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="cybership_controller",
        executable="velocity_control_node.py",
        name=f"velocity_controller",
        parameters=[
            launch.substitutions.LaunchConfiguration("param"),
            {"autostart": launch_ros.parameter_descriptions.ParameterValue(
                launch.substitutions.LaunchConfiguration("autostart"), value_type=bool)},
        ],
        remappings=[
            (
                "control/velocity/command",
                "control/velocity/command/mux",
            ),  # Remap to the multiplexer output
            (
                "control/force/command",
                "control/force/command/velocity",
            ),  # Remap force command to velocity controller output
        ],
        output="screen",
        respawn=True,
        respawn_delay=5,
    )

    ld.add_action(node_velocity_controller)

    # Add topic multiplexer node for velocity commands
    node_topic_mux = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="topic_tools",
        executable="mux",
        name=f"velocity_mux",
        parameters=[{"initial_topic": launch.substitutions.LaunchConfiguration("initial_topic")}],
        arguments=[
            "control/velocity/command/mux",           # Output topic
            "control/velocity/command",               # Input topic to listen to
            "control/velocity/command/los",           # Input topic to listen to
            "control/velocity/command/manual",        # Input topic to listen to
        ],
        output="screen",
        respawn=True,
        respawn_delay=5,
    )
    ld.add_action(node_topic_mux)
    ld.add_action(arg_param_file)

    return ld
