import launch
import launch.actions
import launch.substitutions
import launch_ros.actions
from cybership_utilities.launch import anon
from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS


def generate_launch_description():

    ld = launch.LaunchDescription()
    ld.add_action(launch.actions.DeclareLaunchArgument(
        name="initial_topic",
        default_value="control/force/command",
        description="Topic that the multiplexer passes on at startup",
    ))

    node_thrust_allocation = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="cybership_controller",
        executable="thrust_allocation_node.py",
        name=f"thrust_allocation_node",
        parameters=[
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare("cybership_config"),
                    "config",
                    launch.substitutions.LaunchConfiguration("vessel_model"),
                    "thrust_allocation.yaml",
                ]
            ),
        ],
        remappings=[
            (
                "control/force/command",
                "control/force/command/mux",
            ),  # Remap to the multiplexer output
        ],
        output="screen",
        respawn=True,
        respawn_delay=5,
    )

    # Add topic multiplexer node
    node_topic_mux = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration("vessel_name"),
        package="topic_tools",
        executable="mux",
        name=f"force_mux",
        parameters=[{"initial_topic": launch.substitutions.LaunchConfiguration("initial_topic")}],
        arguments=[
            "control/force/command/mux",           # Output topic
            "control/force/command",               # Input topic to listen to
            "control/force/command/teleop",        # Input topic to listen to
            "control/force/command/manual",        # Input topic to listen to
            "control/force/command/velocity",      # Input topic to listen to
            "control/force/command/position",      # Input topic to listen to
        ],
        output="screen",
        respawn=True,
        respawn_delay=5,
    )

    ld.add_action(node_thrust_allocation)
    ld.add_action(node_topic_mux)

    return ld
