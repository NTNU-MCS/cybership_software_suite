#!/usr/bin/env python3
"""
ROS2 Action Server for LOS Guidance using cybership_interfaces/LOSGuidance

Publishes velocity commands and requests zero velocity when a goal ends.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.action import CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future
from rcl_interfaces.msg import SetParametersResult

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist, Vector3, Point
from visualization_msgs.msg import Marker
from tf_transformations import euler_from_quaternion

from cybership_interfaces.action import LOSGuidance

# Import underlying LOS guidance implementation
from cybership_controller.guidance.los import LOSGuidance as BaseLOSGuidance
import numpy as np
from scipy.interpolate import splev


class LOSGuidanceROS(Node):
    """Follows a path by sending velocity commands to the velocity controller"""

    def __init__(self):
        super().__init__('los_guidance_server', namespace="cybership")

        self.declare_parameter('desired_speed', 0.3)
        self.declare_parameter('lookahead', 1.4)
        self.declare_parameter('heading_gain', 1.0)
        # Distance to the last waypoint at which the goal is reached
        self.declare_parameter('arrival_radius', 0.3)

        # Vehicle pose
        self._position = None
        self._yaw = None

        # Setup publishers and subscribers
        self._marker_pub = self.create_publisher(
            Marker, 'visualization_marker', 10)
        self._odom_sub = self.create_subscription(
            Odometry, 'measurement/odom', self.odom_callback, 10)

        self._cmd_pub = self.create_publisher(
            Twist, 'control/velocity/command/los', 10)

        # Action Server
        self._action_server = ActionServer(
            self,
            LOSGuidance,
            'los_guidance',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=MutuallyExclusiveCallbackGroup())

        # Guidance loop state
        self.active_goal_handle = None
        self._goal_done = None
        self.guidance = None
        self.last_wp = None
        self.guidance_hz = 2
        self.guidance_timer = None
        self.path_msg = None

        # Allow runtime tuning of controller/guidance parameters.
        self.add_on_set_parameters_callback(self.on_parameter_update)

        self.get_logger().info('LOS Guidance Action Server started')

    def on_parameter_update(self, params):
        positive_only = {'desired_speed', 'lookahead', 'arrival_radius'}
        non_negative = {'heading_gain'}

        for param in params:
            if param.name in positive_only and float(param.value) <= 0.0:
                return SetParametersResult(
                    successful=False, reason=f"{param.name} must be > 0.0")
            if param.name in non_negative and float(param.value) < 0.0:
                return SetParametersResult(
                    successful=False, reason=f"{param.name} must be >= 0.0")

        # If guidance is active, apply changed guidance parameters immediately.
        if self.guidance is not None:
            for param in params:
                if param.name == 'desired_speed':
                    self.guidance.V_d = float(param.value)
                elif param.name == 'lookahead':
                    self.guidance.delta = float(param.value)

        if params:
            changed = ', '.join([p.name for p in params])
            self.get_logger().info(f"Updated parameters: {changed}")

        return SetParametersResult(successful=True)

    def odom_callback(self, msg: Odometry):
        # Update position and heading
        self._position = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        # Convert quaternion to yaw using tf_transformations
        quat = [q.x, q.y, q.z, q.w]
        _, _, yaw = euler_from_quaternion(quat)
        self._yaw = yaw

    def goal_callback(self, goal_request: LOSGuidance.Goal) -> GoalResponse:
        if len(goal_request.path.poses) < 2:
            self.get_logger().warn("Path has fewer than 2 poses — rejecting goal.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def prepare_waypoints(self, path_msg: Path, extend: bool = True, n_intermediate: int = 2) -> np.ndarray:
        waypoints = [(pose.pose.position.x, pose.pose.position.y)
                     for pose in path_msg.poses]

        if extend:
            # Add intermediate points
            extended_waypoints = []
            for i in range(len(waypoints) - 1):
                p1 = waypoints[i]
                p2 = waypoints[i + 1]
                extended_waypoints.append(p1)
                # Add intermediate points
                for j in range(1, n_intermediate + 1):
                    mid_point = (
                        p1[0] + (p2[0] - p1[0]) * j / (n_intermediate + 1),
                        p1[1] + (p2[1] - p1[1]) * j / (n_intermediate + 1)
                    )
                    extended_waypoints.append(mid_point)
            extended_waypoints.append(waypoints[-1])
            waypoints = extended_waypoints

        return np.array(waypoints)

    def guidance_loop_timer(self):
        """Non-blocking guidance loop executed periodically via timer."""
        if self.active_goal_handle is None:
            return

        goal_handle = self.active_goal_handle

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            self.get_logger().info("LOS guidance canceled.")
            self._cmd_pub.publish(Twist())  # stop the vessel
            self._finish_goal(success=False)
            return

        if self._position is None or self._yaw is None:
            return

        x, y = self._position
        dt = 1.0 / self.guidance_hz
        chi_d, vel_cmd, extras = self.guidance.guidance(x, y, dt=dt)

        self.publish_velocity_command(chi_d, vel_cmd)

        # Feedback
        feedback = LOSGuidance.Feedback()
        feedback.heading = chi_d
        feedback.vel_cmd = Vector3(x=vel_cmd[0], y=vel_cmd[1], z=0.0)
        goal_handle.publish_feedback(feedback)

        self.publish_arrow_marker(x, y, vel_cmd)
        self.publish_lookahead_marker(
            extras["lookahead_point"][0], extras["lookahead_point"][1])

        # Check completion
        distance = math.hypot(x - self.last_wp[0], y - self.last_wp[1])
        if distance < float(self.get_parameter('arrival_radius').value):
            goal_handle.succeed()
            self.get_logger().info("LOS guidance finished successfully.")
            self._cmd_pub.publish(Twist())  # stop the vessel
            self._finish_goal(success=True)

    def publish_velocity_command(self, chi_d: float, vel_cmd: np.ndarray):
        twist = Twist()
        # Forward speed along the current heading, never backwards
        v_forward = vel_cmd[0] * \
            math.cos(self._yaw) + vel_cmd[1] * math.sin(self._yaw)
        twist.linear.x = max(v_forward, 0.0)
        # Compute and normalize heading error
        heading_error = math.atan2(
            math.sin(chi_d - self._yaw), math.cos(chi_d - self._yaw))
        twist.angular.z = float(
            self.get_parameter('heading_gain').value) * heading_error
        self._cmd_pub.publish(twist)

    def _finish_goal(self, success: bool):
        """Stop the guidance loop and let execute_callback return."""
        self.destroy_timer(self.guidance_timer)
        self.guidance_timer = None
        self.active_goal_handle = None
        self._goal_done.set_result(success)

    async def execute_callback(self, goal_handle):
        """Start guidance towards the goal and wait until it is finished.

        The guidance loop runs in a timer. rclpy ends the goal when this
        callback returns, so it waits without blocking the executor.
        """
        if self.active_goal_handle is not None:
            self.get_logger().info("LOS guidance goal replaced by a new goal.")
            self.active_goal_handle.abort()
            self._finish_goal(success=False)

        path_msg: Path = goal_handle.request.path
        self.path_msg = path_msg
        waypoints = self.prepare_waypoints(
            path_msg, extend=True, n_intermediate=2)

        # Initialize guidance
        V_d = float(self.get_parameter('desired_speed').value)
        delta = float(self.get_parameter('lookahead').value)
        self.guidance = BaseLOSGuidance(waypoints, V_d=V_d, delta=delta)
        self.last_wp = waypoints[-1]

        # Visualize spline path
        self.publish_spline_marker(self.guidance)
        self.publish_path_marker(path_msg)

        # The timer callback completes the goal
        self.active_goal_handle = goal_handle
        self._goal_done = done = Future()
        self.guidance_timer = self.create_timer(
            1.0 / self.guidance_hz, self.guidance_loop_timer)

        return LOSGuidance.Result(success=await done)

    def publish_path_marker(self, path_msg: Path):
        marker = Marker()
        marker.header = path_msg.header
        marker.ns = 'los_path'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.points = [Point(x=pose.pose.position.x,
                               y=pose.pose.position.y,
                               z=0.0)
                         for pose in path_msg.poses]
        self._marker_pub.publish(marker)

    def publish_arrow_marker(self, x, y, vel_cmd):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'los_arrow'
        marker.id = 1
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.1
        # Use a copy of vel_cmd for scaling to avoid in-place modification
        vel_arrow = vel_cmd * 3
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.5
        marker.color.a = 1.0
        start = Point(x=x, y=y, z=0.0)
        end = Point(x=x + vel_arrow[0], y=y + vel_arrow[1], z=0.0)
        marker.points = [start, end]
        self._marker_pub.publish(marker)

    def publish_spline_marker(self, guidance):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'los_spline'
        marker.id = 2
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05
        marker.color.r = 0.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        # Sample spline path points
        ts = np.linspace(0, 1, 1000)
        spline_pts = np.array(splev(ts, guidance.tck)).T
        marker.points = [Point(x=pt[0], y=pt[1], z=0.0) for pt in spline_pts]
        self._marker_pub.publish(marker)

    def publish_lookahead_marker(self, x_la, y_la):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'los_lookahead'
        m.id = 3
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.scale.x = 0.25   # diameter in meters
        m.scale.y = 0.25
        m.scale.z = 0.25
        m.color.r = 1.0
        m.color.g = 0.85
        m.color.b = 0.0
        m.color.a = 1.0  # golden/yellow
        m.pose.position.x = float(x_la)
        m.pose.position.y = float(y_la)
        m.pose.position.z = 0.0
        self._marker_pub.publish(m)

    def publish_lookahead_line(self, x, y, x_la, y_la):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'los_lookahead'
        m.id = 4
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.03
        m.color.r = 1.0
        m.color.g = 0.85
        m.color.b = 0.0
        m.color.a = 0.9
        start = Point(x=float(x),    y=float(y),    z=0.0)
        end = Point(x=float(x_la), y=float(y_la), z=0.0)
        m.points = [start, end]
        self._marker_pub.publish(m)
