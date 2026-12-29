#!/usr/bin/env python3
"""Simulates a vessel, with the same topics as the real one.

The parameters are described in params/simulator.yaml.
"""
import time
from functools import partial

import rclpy
from geometry_msgs.msg import (
    PoseWithCovarianceStamped,
    TransformStamped,
    Wrench,
    WrenchStamped,
)
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

from cybership_simulator.simulator_parameters import simulator
from cybership_simulator.vessel import SimulatedVessel, quaternion_from_euler


class SimulatorNode(Node):

    def __init__(self):
        super().__init__("simulator")

        self._param_listener = simulator.ParamListener(self)
        self.params = params = self._param_listener.get_params()

        self.vessel = SimulatedVessel(params)
        self.dt = params.dt
        self.sim_time = 0.0

        self.tf_broadcaster = TransformBroadcaster(self)
        self.publisher_odom = self.create_publisher(Odometry, "measurement/odom", 1)
        self.publisher_pose = self.create_publisher(
            PoseWithCovarianceStamped, "measurement/pose", 1)
        self.publisher_clock = self.create_publisher(Clock, "/clock", 10)

        # Reused for every step
        self._clock_msg = Clock()
        self._odom_msg = Odometry()
        self._odom_msg.header.frame_id = params.world_frame_id
        self._odom_msg.child_frame_id = self._frame(params, params.body_frame_id)
        self._pose_msg = PoseWithCovarianceStamped()
        self._pose_msg.header = self._odom_msg.header
        self._pose_msg.pose = self._odom_msg.pose
        self._transform_msg = TransformStamped()
        self._transform_msg.header = self._odom_msg.header
        self._transform_msg.child_frame_id = self._odom_msg.child_frame_id

        self._last_command = {}  # Time of the last command of each running thruster
        self._issued_pubs = {}
        for name in params.thrusters:
            self._issued_pubs[name] = self.create_publisher(
                WrenchStamped, f"thruster/{name}/issued", 1)
            self.create_subscription(
                Wrench, f"thruster/{name}/command",
                partial(self.command_callback, name), 10)

        self.create_service(Empty, "simulator/reset", self.reset_callback)
        self.create_timer(self.dt, self.step)

    @staticmethod
    def _frame(params, link: str) -> str:
        prefix = params.tf_prefix.strip().rstrip("/")
        return f"{prefix}/{link}" if prefix else link

    def command_callback(self, name: str, msg: Wrench) -> None:
        self._last_command[name] = time.monotonic()
        self._apply_command(name, msg)

    def stop_silent_thrusters(self) -> None:
        """Stop the thrusters that no longer get commands."""
        oldest = time.monotonic() - self.params.command_timeout
        for name, last in list(self._last_command.items()):
            if last < oldest:
                self.get_logger().warning(
                    f"No command for thruster {name} for {self.params.command_timeout} s, "
                    "stopping it")
                del self._last_command[name]
                self._apply_command(name, Wrench())

    def _apply_command(self, name: str, msg: Wrench) -> None:
        if self._param_listener.is_old(self.params):
            self.params = self._param_listener.get_params()
        thruster = self.vessel.thrusters[name]
        thruster.params = self.params.layout.get_entry(name)

        issued = WrenchStamped()
        issued.header.frame_id = self._frame(self.params, thruster.params.frame_id)
        issued.header.stamp = self.get_clock().now().to_msg()
        issued.wrench.force.x, issued.wrench.force.y = thruster.command(
            msg.force.x, msg.force.y)
        self._issued_pubs[name].publish(issued)

    def reset_callback(self, request, response):
        self.vessel.reset(self._param_listener.get_params())
        self.sim_time = 0.0
        return response

    def step(self) -> None:
        self.stop_silent_thrusters()
        self.vessel.step(self.dt)
        self.sim_time += self.dt
        self.publish_clock()
        self.publish_state()

    def publish_clock(self) -> None:
        seconds = int(self.sim_time)
        self._clock_msg.clock.sec = seconds
        self._clock_msg.clock.nanosec = int((self.sim_time - seconds) * 1e9)
        self.publisher_clock.publish(self._clock_msg)

    def publish_state(self) -> None:
        # The pose and transform messages share the header set here
        self._odom_msg.header.stamp = self.get_clock().now().to_msg()

        x, y, z, roll, pitch, yaw = self.vessel.hull.eta.tolist()
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)

        position = self._odom_msg.pose.pose.position
        position.x, position.y, position.z = x, y, z
        orientation = self._odom_msg.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = qx, qy, qz, qw

        linear = self._odom_msg.twist.twist.linear
        angular = self._odom_msg.twist.twist.angular
        (linear.x, linear.y, linear.z,
         angular.x, angular.y, angular.z) = self.vessel.hull.nu.tolist()

        self.publisher_odom.publish(self._odom_msg)
        self.publisher_pose.publish(self._pose_msg)

        translation = self._transform_msg.transform.translation
        translation.x, translation.y, translation.z = x, y, z
        self._transform_msg.transform.rotation = orientation
        self.tf_broadcaster.sendTransform(self._transform_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimulatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
