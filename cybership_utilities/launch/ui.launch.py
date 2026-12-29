from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    http_port = LaunchConfiguration("http_port")
    ws_port = LaunchConfiguration("ws_port")

    html_dir = PathJoinSubstitution([FindPackageShare("cybership_utilities"), "html"])

    # Simple static file server for the Web UI (serves index.html)
    http_server = ExecuteProcess(
        cmd=["python3", "-m", "http.server", http_port],
        cwd=html_dir,
        output="screen",
    )

    # Connects the browser to ROS 2
    rosbridge = Node(
        package="rosbridge_server",
        executable="rosbridge_websocket",
        name="rosbridge_websocket",
        output="screen",
        parameters=[{
            "port": ParameterValue(ws_port, value_type=int),
            # A node that does not answer must not block the rest of the page
            "call_services_in_new_thread": True,
            "default_call_service_timeout": 5.0,
            "send_action_goals_in_new_thread": True,
        }],
    )

    # Tells the browser which vessels there are
    rosapi = Node(package="rosapi", executable="rosapi_node", name="rosapi", output="screen")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "http_port", default_value="8001", description="Port for the static HTTP server"
            ),
            DeclareLaunchArgument(
                "ws_port", default_value="9090", description="Port of rosbridge. The page expects 9090"
            ),
            LogInfo(
                msg=[
                    TextSubstitution(text="Serving UI at http://localhost:"),
                    http_port,
                    TextSubstitution(text="/index.html | rosbridge at ws://localhost:"),
                    ws_port,
                ]
            ),
            http_server,
            rosbridge,
            rosapi,
        ]
    )
