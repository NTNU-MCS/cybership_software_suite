import launch
import launch.actions
import launch.substitutions
import launch.launch_description_sources
import launch_ros.actions

from cybership_utilities.launch import anon
from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS


def generate_launch_description():

    ld = launch.LaunchDescription()

    include_force_controller = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare("cybership_controller"),
                    "launch",
                    "thrust_allocation.launch.py",
                ]
            )
        ),
        launch_arguments=[
            ("vessel_name", launch.substitutions.LaunchConfiguration("vessel_name")),
            ("vessel_model", launch.substitutions.LaunchConfiguration("vessel_model")),
        ],
    )

    include_velocity_controller = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare("cybership_controller"),
                    "launch",
                    "velocity_controller.launch.py",
                ]
            )
        ),
        launch_arguments=[
            ("vessel_name", launch.substitutions.LaunchConfiguration("vessel_name")),
            ("vessel_model", launch.substitutions.LaunchConfiguration("vessel_model")),
            ("autostart", "false"),  # Left to the controller selector
        ],
    )

    include_position_controller = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare("cybership_controller"),
                    "launch",
                    "position_controller.launch.py",
                ]
            )
        ),
        launch_arguments=[
            ("vessel_name", launch.substitutions.LaunchConfiguration("vessel_name")),
            ("vessel_model", launch.substitutions.LaunchConfiguration("vessel_model")),
            ("autostart", "false"),  # Left to the controller selector
        ],
    )

    # Activates one controller at a time, position control at startup
    include_controller_selector = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare("cybership_controller"),
                    "launch",
                    "controller_selector.launch.py",
                ]
            )
        ),
        launch_arguments=[
            ("vessel_name", launch.substitutions.LaunchConfiguration("vessel_name")),
            ("vessel_model", launch.substitutions.LaunchConfiguration("vessel_model")),
        ],
    )

    # Give each include its own scope. The controller launch files declare the
    # same "param" argument, and without a scope the first default is reused by
    # the next one, so both controllers would load the same config file.
    for include in (
        include_force_controller,
        include_velocity_controller,
        include_position_controller,
        include_controller_selector,
    ):
        ld.add_action(launch.actions.GroupAction([include], scoped=True))

    return ld
