#!/usr/bin/env python3

# ----------------------------------------------------------------------------
# This code is part of the Cybership Software Suite
# Created By: Emir Cem Gezer
# Created Date: 2025-03-26
# Copyright (C) 2025: NTNU, Trondheim
# Licensed under GPL-3.0-or-later
# ---------------------------------------------------------------------------
"""Follows velocity commands with the RffVelocityController.

While inactive it ignores commands. The parameters are described in params/velocity_controller.yaml.
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from shoeboxpy.model3dof import Shoebox

from cybership_controller.controller_node import ControllerNode, ErrorMetrics
from cybership_controller.velocity import RffVelocityController
from cybership_controller.velocity_controller_parameters import velocity_controller


def _twist(velocity) -> Twist:
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = (float(value) for value in velocity)
    return msg


class VelocityControlNode(ControllerNode):

    def __init__(self):
        super().__init__("velocity_control_node", velocity_controller)

        self.controller = None
        self.nu = None  # Measured velocity [u, v, r]
        self.nu_cmd = np.zeros(3)  # Commanded velocity [u, v, r]

        self.debug_reference_pub = self.create_publisher(
            Twist, "control/velocity/debug/reference_velocity", 10)
        self.debug_error_pub = self.create_publisher(
            Twist, "control/velocity/debug/tracking_error_velocity", 10)
        self.metrics = ErrorMetrics(
            self, "control/velocity/debug/performance_metrics", "Velocity tracking error")

        self.start()

    def create_inputs(self) -> list:
        return [
            self.create_subscription(
                Twist, "control/velocity/command", self.command_callback, 10),
            self.create_subscription(
                Odometry, "measurement/odom", self.odom_callback, 1),
        ]

    def configure(self) -> None:
        vessel = Shoebox(
            L=self.params.vessel.length,
            B=self.params.vessel.beam,
            T=self.params.vessel.draft,
        )
        control = self.params.control

        def diagonal(gain):
            return np.diag([gain.surge, gain.sway, gain.yaw])

        previous = self.controller
        self.controller = RffVelocityController(config={
            "M": vessel.M_eff,
            "D": vessel.D,
            "Kp": diagonal(control.p_gain),
            "Ki": diagonal(control.i_gain),
            "Kd": diagonal(control.d_gain),
            "I_max": control.i_max,
            "filter_alpha": control.filter_alpha,
        })
        if previous is not None:
            self.controller.copy_state(previous)
        self.metrics.configure(
            self.params.metrics.window_size, self.params.metrics.interval)

    def reset(self) -> None:
        self.controller.reset()
        self.metrics.reset()
        self.nu = None
        self.nu_cmd = np.zeros(3)

    def command_callback(self, msg: Twist) -> None:
        self.nu_cmd = np.array([msg.linear.x, msg.linear.y, msg.angular.z])

    def odom_callback(self, msg: Odometry) -> None:
        twist = msg.twist.twist
        self.nu = np.array([twist.linear.x, twist.linear.y, twist.angular.z])

    def compute_tau(self):
        if self.nu is None:
            return None  # No odometry yet

        error = self.nu_cmd - self.nu
        if self.debug_reference_pub.get_subscription_count() > 0:
            self.debug_reference_pub.publish(_twist(self.nu_cmd))
        if self.debug_error_pub.get_subscription_count() > 0:
            self.debug_error_pub.publish(_twist(error))
        self.metrics.add(float(np.linalg.norm(error)))

        return self.controller.update(
            current_velocity=self.nu, desired_velocity=self.nu_cmd, dt=self.params.dt)


def main(args=None):
    rclpy.init(args=args)
    node = VelocityControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
