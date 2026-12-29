import pathlib

import launch
import launch.actions
import launch.event_handlers
import launch.events
import launch.substitutions
import launch_ros.actions
import launch_ros.event_handlers
import launch_ros.events.lifecycle
import lifecycle_msgs.msg
from ament_index_python.packages import get_package_share_directory

from cybership_utilities.launch import anon
from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS


def ekf_is_lifecycle_node() -> bool:
    """robot_localization became a lifecycle node in ROS 2 Lyrical."""
    share = pathlib.Path(get_package_share_directory('robot_localization'))
    return 'rclcpp_lifecycle' in (share / 'package.xml').read_text()


def activate_at_every_start(node):
    """Configure and activate a lifecycle node, also after a respawn.

    The autostart option of launch_ros only acts on the first start. The delay
    is for restarts after a crash: ROS still lists the service of the dead
    process, and a request sent before the new one is discovered gets lost.
    """
    def change_state(transition):
        return launch.actions.EmitEvent(event=launch_ros.events.lifecycle.ChangeState(
            lifecycle_node_matcher=launch.events.matches_action(node),
            transition_id=transition))

    return [
        launch.actions.RegisterEventHandler(launch.event_handlers.OnProcessStart(
            target_action=node,
            on_start=[launch.actions.TimerAction(
                period=2.0,
                actions=[change_state(lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE)])])),
        launch.actions.RegisterEventHandler(launch_ros.event_handlers.OnStateTransition(
            target_lifecycle_node=node,
            start_state='configuring',
            goal_state='inactive',
            entities=[change_state(lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE)])),
    ]


def generate_launch_description():

    ld = launch.LaunchDescription()

    is_lifecycle_node = ekf_is_lifecycle_node()
    node_type = launch_ros.actions.LifecycleNode if is_lifecycle_node else launch_ros.actions.Node

    node_robot_localization = node_type(
        namespace=launch.substitutions.LaunchConfiguration('vessel_name'),
        package='robot_localization',
        executable='ekf_node',
        name=f'robot_localization_node_{anon()}',
        parameters=[launch.substitutions.LaunchConfiguration('param_file')],
        output='screen',
        respawn=True,
        respawn_delay=5,
        remappings=[
            ('odometry/filtered', 'measurement/odom'),
        ]
    )

    observer_pkg_dir = launch_ros.substitutions.FindPackageShare(
        'cybership_observer')

    ned_world_include = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [observer_pkg_dir, 'launch', 'ned_world_tf.launch.py']
            )
        ),
    )
    ld.add_action(ned_world_include)


    for arg in ARGUMENTS:
        ld.add_action(arg)

    if is_lifecycle_node:
        for action in activate_at_every_start(node_robot_localization):
            ld.add_action(action)
    ld.add_action(node_robot_localization)
    return ld