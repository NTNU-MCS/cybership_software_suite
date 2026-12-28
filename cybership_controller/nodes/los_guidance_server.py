#!/usr/bin/env python3
"""
ROS2 Action Server for LOS Guidance using cybership_interfaces/LOSGuidance,
publishing velocity commands
"""
import rclpy

from cybership_controller.guidance.ros_action_server import LOSGuidanceVelocityROS


def main(args=None):
    rclpy.init(args=args)
    node = LOSGuidanceVelocityROS()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
