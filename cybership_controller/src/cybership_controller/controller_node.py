"""What the controller nodes have in common."""
from abc import ABC, abstractmethod
from collections import deque

import numpy as np
from geometry_msgs.msg import Wrench
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.node import Node

from cybership_interfaces.msg import PerformanceMetrics

from .lifecycle import refuse_invalid_transitions


class ControllerNode(LifecycleNode, ABC):
    """Lifecycle node that runs a controller and publishes the force it computes.

    While active, it listens to its inputs and runs the control loop. While
    inactive it does neither, and uses no CPU. Each activation starts from a
    clean state. Parameter changes take effect at the next step.
    """

    def __init__(self, name: str, parameters):
        """Create the node; ``parameters`` is a generated parameter class."""
        super().__init__(name)
        refuse_invalid_transitions(self)
        self._param_listener = parameters.ParamListener(self)
        self.params = self._param_listener.get_params()
        self.active = False
        self._control_timer = None
        self._inputs = []

        self._force_pub = self.create_publisher(Wrench, "control/force/command", 10)

    @abstractmethod
    def configure(self) -> None:
        """Apply ``self.params``. Must keep the state of the controller."""

    @abstractmethod
    def reset(self) -> None:
        """Forget everything accumulated while running, also measurements."""

    @abstractmethod
    def create_inputs(self) -> list:
        """Subscribe to the inputs and return the subscriptions."""

    @abstractmethod
    def compute_tau(self):
        """Return the body-frame force ``[Fx, Fy, Mz]``, or None for no command."""

    def deactivated(self) -> None:
        """Called after the controller has been deactivated."""

    def start(self) -> None:
        """Activate the controller if ``autostart`` is set; call when the subclass is ready."""
        if self.params.autostart:
            self.trigger_configure()
            self.trigger_activate()

    # ---- lifecycle ----

    def on_configure(self, state) -> TransitionCallbackReturn:
        self.params = self._param_listener.get_params()
        self.configure()
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        self.params = self._param_listener.get_params()
        self.configure()
        self.reset()
        self._inputs = self.create_inputs()
        self._control_timer = self.create_timer(self.params.dt, self._step)
        self.active = True
        self.get_logger().info("Active")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._stop()
        self.get_logger().info("Inactive")
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state) -> TransitionCallbackReturn:
        if self.active:
            self._stop()
        return TransitionCallbackReturn.SUCCESS

    def _stop(self) -> None:
        self.active = False
        self.destroy_timer(self._control_timer)
        self._control_timer = None
        for subscription in self._inputs:
            self.destroy_subscription(subscription)
        self._inputs = []
        self._publish_force((0.0, 0.0, 0.0))
        self.deactivated()

    # ---- control loop ----

    def _step(self) -> None:
        if self._param_listener.is_old(self.params):
            self._update_parameters()
        tau = self.compute_tau()
        if tau is not None:
            self._publish_force(tau)

    def _update_parameters(self) -> None:
        dt = self.params.dt
        self.params = self._param_listener.get_params()
        self.configure()
        if self.params.dt != dt:
            self.destroy_timer(self._control_timer)
            self._control_timer = self.create_timer(self.params.dt, self._step)
        self.get_logger().info("Parameters updated")

    def _publish_force(self, tau) -> None:
        msg = Wrench()
        msg.force.x, msg.force.y, msg.torque.z = (float(value) for value in tau)
        self._force_pub.publish(msg)


class ErrorMetrics:
    """Publishes statistics of the most recent tracking errors."""

    def __init__(self, node: Node, topic: str, message: str):
        self._node = node
        self._message = message
        self._pub = node.create_publisher(PerformanceMetrics, topic, 10)
        self._errors = deque()
        self._last_published = 0.0
        self._interval = 1.0

    def configure(self, window_size: int, interval: float) -> None:
        self._errors = deque(self._errors, maxlen=window_size)
        self._interval = interval

    def reset(self) -> None:
        self._errors.clear()
        self._last_published = 0.0

    def add(self, error: float) -> None:
        self._errors.append(error)
        now = self._node.get_clock().now()
        seconds = now.nanoseconds / 1e9
        if seconds - self._last_published < self._interval:
            return
        self._last_published = seconds

        errors = np.array(self._errors)
        msg = PerformanceMetrics()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._node.get_namespace().strip("/")
        msg.message = self._message
        msg.mean = float(np.mean(errors))
        msg.median = float(np.median(errors))
        msg.rms = float(np.sqrt(np.mean(np.square(errors))))
        msg.min = float(np.min(errors))
        msg.max = float(np.max(errors))
        msg.stddev = float(np.std(errors))
        self._pub.publish(msg)
        self._node.get_logger().info(
            f"{self._message} - Mean: {msg.mean:.3f}, RMS: {msg.rms:.3f}, Max: {msg.max:.3f}")
