#!/usr/bin/env python3
"""Lifecycle node that turns a body-frame force into thruster commands.

When no force arrives for command_timeout, all thrusters are commanded to zero,
so that the vessel does not go on with the last force of a sender that stopped.

The parameters are described in params/thrust_allocation.yaml. Changes to them
take effect the next time the node is configured.
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Wrench
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

from cybership_controller.allocation.thrusters import (
    build_actuators,
    build_allocator,
    fill_wrench,
)
from cybership_controller.lifecycle import refuse_invalid_transitions
from cybership_controller.thrust_allocation_parameters import thrust_allocation


class ThrustAllocationNode(LifecycleNode):

    def __init__(self):
        super().__init__("thrust_allocation_node")
        refuse_invalid_transitions(self)

        self._param_listener = thrust_allocation.ParamListener(self)

        self.actuators = []
        self.allocator = None
        self._clear_command()

        self._timer = None
        self._force_sub = None
        self._pubs = []

        if self._param_listener.get_params().autostart:
            self.trigger_configure()
            self.trigger_activate()

    def on_configure(self, state) -> TransitionCallbackReturn:
        self.params = self._param_listener.get_params()

        self.actuators = build_actuators(self.params)
        self.allocator = build_allocator(self.params, self.actuators)

        self._force_sub = self.create_subscription(
            Wrench, "control/force/command", self.force_callback, 10)
        self._pubs = [
            self.create_publisher(Wrench, f"thruster/{name}/command", 10)
            for name in self.params.thrusters
        ]
        return TransitionCallbackReturn.SUCCESS

    def _clear_command(self) -> None:
        self.tau_cmd = np.zeros((6, 1), dtype=np.float32)
        self._last_command = None  # Time of the last force, None if there is none to follow

    def on_activate(self, state) -> TransitionCallbackReturn:
        self._clear_command()
        self._timer = self.create_timer(
            1.0 / self.params.frequency, self.timer_callback)
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._stop_timer()
        if self.params.publish_zero_on_deactivate:
            for pub in self._pubs:
                pub.publish(Wrench())
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        self._stop_timer()
        self.destroy_subscription(self._force_sub)
        self._force_sub = None
        for pub in self._pubs:
            self.destroy_publisher(pub)
        self._pubs = []
        self.actuators = []
        self.allocator = None
        return TransitionCallbackReturn.SUCCESS

    def _stop_timer(self) -> None:
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None

    def force_callback(self, msg: Wrench) -> None:
        self._last_command = time.monotonic()
        self.tau_cmd = np.array(
            [
                msg.force.x, msg.force.y, msg.force.z,
                msg.torque.x, msg.torque.y, msg.torque.z,
            ],
            dtype=np.float32,
        ).reshape((6, 1))

    def timer_callback(self) -> None:
        if (self._last_command is not None
                and time.monotonic() - self._last_command > self.params.command_timeout):
            self.get_logger().warning(
                f"No force for {self.params.command_timeout} s, stopping the thrusters")
            self._clear_command()
        if self._last_command is None:
            # Not allocated: thrusters could still work against each other
            for pub in self._pubs:
                pub.publish(Wrench())
            return

        try:
            self.allocator.allocate(tau=self.tau_cmd)
        except Exception as exc:
            self.get_logger().error(f"Allocation failed: {exc}")
            return

        for pub, actuator in zip(self._pubs, self.actuators):
            msg = Wrench()
            fill_wrench(msg, actuator.force)
            pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ThrustAllocationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
