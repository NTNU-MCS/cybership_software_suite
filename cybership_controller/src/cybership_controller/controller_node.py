"""What the controller nodes have in common."""
from abc import ABC, abstractmethod
from collections import deque

import numpy as np
from geometry_msgs.msg import Wrench
from rclpy.node import Node
from std_srvs.srv import SetBool

from cybership_interfaces.msg import PerformanceMetrics


class ControllerNode(Node, ABC):
    """Runs a controller periodically and publishes the force it computes.

    Parameter changes take effect at the next step. The change_state service
    turns the controller on, starting from a clean state, or off.
    """

    def __init__(self, name: str, parameters):
        """Create the node; ``parameters`` is a generated parameter class."""
        super().__init__(name)
        self._param_listener = parameters.ParamListener(self)
        self.params = self._param_listener.get_params()
        self.enabled = True
        self._control_timer = None

        self._force_pub = self.create_publisher(Wrench, "control/force/command", 10)
        self.create_service(
            SetBool, f"{self.get_name()}/change_state", self._change_state_callback)

    @abstractmethod
    def configure(self) -> None:
        """Apply ``self.params``. Must keep the state of the controller."""

    @abstractmethod
    def reset(self) -> None:
        """Forget everything accumulated while running."""

    @abstractmethod
    def compute_tau(self):
        """Return the body-frame force ``[Fx, Fy, Mz]``, or None for no command."""

    def disabled(self) -> None:
        """Called after the controller has been turned off."""

    def start(self) -> None:
        """Start the control loop; call when the subclass is ready."""
        self.configure()
        self._control_timer = self.create_timer(self.params.dt, self._step)

    def _step(self) -> None:
        if self._param_listener.is_old(self.params):
            self._update_parameters()
        if not self.enabled:
            return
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

    def _change_state_callback(self, request, response):
        self.enabled = request.data
        if self.enabled:
            self.reset()
        else:
            self._publish_force((0.0, 0.0, 0.0))
            self.disabled()
        response.success = True
        response.message = f"Controller {'enabled' if self.enabled else 'disabled'}"
        self.get_logger().info(response.message)
        return response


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
