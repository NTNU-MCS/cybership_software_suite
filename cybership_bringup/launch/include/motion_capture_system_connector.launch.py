import launch
import launch.actions
import launch.substitutions
import launch_ros.actions

from cybership_utilities.launch import anon
from cybership_utilities.launch import COMMON_ARGUMENTS as ARGUMENTS

def generate_launch_description():

    node_mocap_connector = launch_ros.actions.Node(
        namespace=launch.substitutions.LaunchConfiguration('vessel_name'),
        name=f'mocap_connector_node_{anon()}',
        package='mocap4r2_qualisys_driver',
        executable='qualisys_driver',
        output='screen',
        parameters=[
            launch.substitutions.LaunchConfiguration('param_file'),
            # Connect to QTM and start streaming right away
            {'autostart': 'activate'},
        ],
        respawn=True,
        respawn_delay=5
    )

    ld = launch.LaunchDescription()

    for arg in ARGUMENTS:
        ld.add_action(arg)

    ld.add_action(node_mocap_connector)

    return ld
