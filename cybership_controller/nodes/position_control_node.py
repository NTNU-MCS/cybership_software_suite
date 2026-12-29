#!/usr/bin/env python3

# ----------------------------------------------------------------------------
# This code is part of the MCSimPython toolbox and repository
# Created By: Jan-Erik Hygen
# Created Date: 2023-01-30,
# Revised: 2025-01-31 Kristian Magnus Roen   Now fitting the MC-Gym for csad.
# Revised: 2025-03-26 Emir Cem Gezer Applied to the Cybership Software Suite
# Tested:
# Copyright (C) 2025: NTNU, Trondheim
# Licensed under GPL-3.0-or-later
# ---------------------------------------------------------------------------
"""Moves to and holds a pose with the PosePIDController.

Goals arrive through the navigate_to_pose action, and are refused while the
node is inactive. When it is activated, and when a goal is canceled, it holds
the vessel where it is. A new goal replaces the previous one. The parameters
are described in params/position_controller.yaml.
"""
import math

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401, lets tf2 transform PoseStamped
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.task import Future
from shoeboxpy.model3dof import Shoebox
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from cybership_controller.controller_node import ControllerNode, ErrorMetrics
from cybership_controller.position import PosePIDController, ThirdOrderReferenceFilter
from cybership_controller.position_controller_parameters import position_controller
from cybership_controller.utils import wrap_to_pi, yaw_from_quaternion


class PositionControlNode(ControllerNode):

    def __init__(self):
        super().__init__("position_controller", position_controller)

        self.controller = None
        self.ref_filter = None  # Created at the vessel's pose, from odometry
        self.latest_odom = None
        self._first_odom = None  # Future, done when there is odometry
        self.target = None  # [x, y, yaw]

        self._goal_handle = None
        self._goal_done = None
        self._within_tolerance_since = None

        self.debug_pose_pub = self.create_publisher(
            PoseStamped, "control/pose/debug/reference_pose", 10)
        self.debug_vel_pub = self.create_publisher(
            TwistStamped, "control/pose/debug/reference_velocity", 10)
        self.debug_error_pose_pub = self.create_publisher(
            PoseStamped, "control/pose/debug/tracking_error_position", 10)
        self.debug_error_vel_pub = self.create_publisher(
            TwistStamped, "control/pose/debug/tracking_error_velocity", 10)
        self.metrics = ErrorMetrics(
            self, "control/pose/debug/performance_metrics",
            "Position tracking error (meters)")
        self.marker_pub = self.create_publisher(Marker, "visualization_marker", 10)

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

        self.start()

    # ---- controller ----

    def create_inputs(self) -> list:
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        return [
            self.create_subscription(
                Odometry, "measurement/odom", self.odom_callback, 10),
            self.tf_listener.tf_sub,
            self.tf_listener.tf_static_sub,
        ]

    def configure(self) -> None:
        control = self.params.control
        gains = dict(
            model=Shoebox(
                L=self.params.vessel.length,
                B=self.params.vessel.beam,
                T=self.params.vessel.draft,
            ),
            kp_pos=control.p_gain.pos,
            ki_pos=control.i_gain.pos,
            kd_pos=control.d_gain.vel,
            kp_yaw=control.p_gain.yaw,
            ki_yaw=control.i_gain.yaw,
            kd_yaw=control.d_gain.yaw,
            max_integral_pos=control.max_integral_error.pos,
            max_integral_yaw=control.max_integral_error.yaw,
        )
        if self.controller is None:
            self.controller = PosePIDController(**gains)
        else:
            self.controller.configure(**gains)
        self.metrics.configure(
            self.params.metrics.window_size, self.params.metrics.interval)
        if self.ref_filter is not None:
            self._create_filter(self.ref_filter.eta_d)

    def _create_filter(self, eta) -> None:
        self.ref_filter = ThirdOrderReferenceFilter(
            dt=self.params.dt,
            omega=list(self.params.filter.omega),
            delta=list(self.params.filter.delta),
            initial_eta=eta,
        )

    def reset(self) -> None:
        self.controller.reset()
        self.metrics.reset()
        # Start again from where the vessel is
        self.latest_odom = None
        self._first_odom = Future()
        self.ref_filter = None
        self.target = None

    def deactivated(self) -> None:
        self._stop_waiting(self._first_odom)
        if self._goal_handle is not None:
            self._finish_goal("canceled" if self._goal_handle.is_cancel_requested else "abort")

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg
        self._stop_waiting(self._first_odom)
        if self.ref_filter is None:
            eta = self._measured_pose()
            self._create_filter(eta)
            if self.target is None:
                self.target = eta

    def _measured_pose(self) -> np.ndarray:
        pose = self.latest_odom.pose.pose
        return np.array(
            [pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation)])

    def compute_tau(self):
        if self.ref_filter is None:
            return None  # No odometry yet

        eta = self._measured_pose()
        twist = self.latest_odom.twist.twist
        nu = np.array([twist.linear.x, twist.linear.y, twist.angular.z])

        self.check_goal_progress(eta)

        self.ref_filter.set_eta_r(self.target)
        self.ref_filter.update()

        tau = self.controller.compute_tau(
            eta=eta,
            nu=nu,
            eta_d=self.ref_filter.eta_d,
            eta_d_dot=self.ref_filter.eta_d_dot,
            eta_d_ddot=self.ref_filter.eta_d_ddot,
            dt=self.params.dt,
        )
        self.publish_debug()
        self.metrics.add(float(np.linalg.norm(self.controller.error[:2])))
        return tau

    # ---- goals ----

    def goal_callback(self, _) -> GoalResponse:
        if self.active:
            return GoalResponse.ACCEPT
        self.get_logger().warning("Goal refused, the position controller is not active")
        return GoalResponse.REJECT

    async def execute_callback(self, goal_handle):
        """Take on a goal and wait until it is finished.

        check_goal_progress completes the goal from the control loop. rclpy ends
        the goal when this callback returns, so it waits without blocking.
        """
        pose = goal_handle.request.pose
        if not await self._has_odometry(timeout=2.0):
            self.get_logger().error("Goal aborted, there is no odometry")
            goal_handle.abort()
            return NavigateToPose.Result()

        # The controller works in the frame of the odometry. "odom" is accepted
        # as another name for it.
        frame = self.latest_odom.header.frame_id
        try:
            if pose.header.frame_id not in (frame, "odom", "/odom"):
                pose = self.tf_buffer.transform(pose, frame, timeout=Duration(seconds=0.2))
        except (TransformException, ValueError) as error:
            self.get_logger().error(
                f"Cannot transform the goal from '{pose.header.frame_id}' to '{frame}': {error}")
            goal_handle.abort()
            return NavigateToPose.Result()
        pose.header.frame_id = frame

        if self._goal_handle is not None:
            self._finish_goal("abort")  # Replaced by the new goal

        self.target = np.array([
            pose.pose.position.x,
            pose.pose.position.y,
            yaw_from_quaternion(pose.pose.orientation),
        ])
        self.get_logger().info(
            "New goal: x={:.2f} m, y={:.2f} m, yaw={:.2f} rad".format(*self.target))
        self.publish_target_marker(pose)

        self._goal_handle = goal_handle
        self._within_tolerance_since = None
        self._goal_done = done = Future()
        await done
        return NavigateToPose.Result()

    async def _has_odometry(self, timeout: float) -> bool:
        """Wait for the first odometry; a goal can arrive right after activation."""
        if self.latest_odom is None:
            first_odom = self._first_odom
            timer = self.create_timer(timeout, lambda: self._stop_waiting(first_odom))
            await first_odom
            self.destroy_timer(timer)
        return self.active and self.latest_odom is not None

    @staticmethod
    def _stop_waiting(future: Future) -> None:
        if not future.done():
            future.set_result(None)

    def _finish_goal(self, outcome: str) -> None:
        """End the goal; ``outcome`` is succeed, abort or canceled."""
        getattr(self._goal_handle, outcome)()
        self.get_logger().info(f"Goal finished: {outcome}")
        self._goal_handle = None
        self._goal_done.set_result(None)

    def _hold(self, eta: np.ndarray) -> None:
        """Hold a pose, without going on with the motion towards the last goal."""
        self.controller.reset()  # The integral would keep pushing in the old direction
        self.target = eta
        self._create_filter(eta)
        pose = PoseStamped()
        pose.header = self.latest_odom.header
        pose.pose = self.latest_odom.pose.pose
        self.publish_target_marker(pose)

    def check_goal_progress(self, eta: np.ndarray) -> None:
        if self._goal_handle is None:
            return
        if self._goal_handle.is_cancel_requested:
            self._finish_goal("canceled")
            self._hold(eta)
            return

        distance = float(np.linalg.norm(self.target[:2] - eta[:2]))
        error_yaw = abs(wrap_to_pi(self.target[2] - eta[2]))

        feedback = NavigateToPose.Feedback()
        now = self.get_clock().now()
        feedback.current_pose.header.stamp = now.to_msg()
        feedback.current_pose.header.frame_id = self.latest_odom.header.frame_id
        feedback.current_pose.pose = self.latest_odom.pose.pose
        feedback.distance_remaining = distance
        self._goal_handle.publish_feedback(feedback)

        tolerance = self.params.control.tolerance
        if distance >= tolerance.pos or error_yaw >= tolerance.yaw:
            self._within_tolerance_since = None
            return
        if self._within_tolerance_since is None:
            self._within_tolerance_since = now
        held = (now - self._within_tolerance_since).nanoseconds / 1e9
        if held >= self.params.control.success_hold_time:
            self._finish_goal("succeed")

    # ---- debugging ----

    def publish_debug(self) -> None:
        """Publish the reference and the errors, if anyone listens."""
        stamp = self.get_clock().now().to_msg()

        for pub, (x, y, yaw) in (
            (self.debug_pose_pub, self.ref_filter.eta_d),
            (self.debug_error_pose_pub, self.controller.error),
        ):
            if pub.get_subscription_count() > 0:
                msg = PoseStamped()
                msg.header.stamp = stamp
                msg.header.frame_id = "world"
                msg.pose.position.x, msg.pose.position.y = float(x), float(y)
                msg.pose.orientation.z = math.sin(yaw / 2)
                msg.pose.orientation.w = math.cos(yaw / 2)
                pub.publish(msg)

        for pub, velocity in (
            (self.debug_vel_pub, self.ref_filter.eta_d_dot),
            (self.debug_error_vel_pub, self.controller.error_rate),
        ):
            if pub.get_subscription_count() > 0:
                msg = TwistStamped()
                msg.header.stamp = stamp
                msg.header.frame_id = "base_link"
                msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = (
                    float(value) for value in velocity)
                pub.publish(msg)

    def publish_target_marker(self, pose: PoseStamped) -> None:
        """Show the goal as a red arrow in RViz."""
        marker = Marker()
        marker.header = pose.header
        marker.ns = "target_pose"
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = pose.pose
        marker.scale.x = 0.5  # Length
        marker.scale.y = marker.scale.z = 0.1  # Width
        marker.color.a = marker.color.r = 1.0
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = PositionControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
