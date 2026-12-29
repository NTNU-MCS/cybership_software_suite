#!/usr/bin/env python3
"""An example mission: go to poses, follow a velocity, and wait.

Copy this file and change run() to make your own mission. It needs dp.launch.py
to be running. For another vessel than Voyager, add:

    --ros-args -r __ns:=/drillship
"""
import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from topic_tools_interfaces.srv import MuxSelect

POSITION_CONTROL = "position_controller"
VELOCITY_CONTROL = "velocity_controller"

# The topic on which each controller sends its force
FORCE_TOPICS = {
    POSITION_CONTROL: "control/force/command/position",
    VELOCITY_CONTROL: "control/force/command/velocity",
}


class MissionError(Exception):
    """The mission cannot continue."""


class Mission(Node):

    def __init__(self):
        super().__init__("mission", namespace="voyager")
        # The mission stops if the vessel gets further than this from the origin (m)
        self.limit = self.declare_parameter("limit", 3.5).value

        self.position = None  # (x, y)
        self.create_subscription(Odometry, "measurement/odom", self._odom_callback, 10)
        self._velocity_pub = self.create_publisher(Twist, "control/velocity/command", 10)
        self._goals = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._select = self.create_client(MuxSelect, "force_mux/select")
        self._get_state = {
            name: self.create_client(GetState, f"{name}/get_state") for name in FORCE_TOPICS}
        self._change_state = {
            name: self.create_client(ChangeState, f"{name}/change_state")
            for name in FORCE_TOPICS}

    def run(self) -> None:
        """The mission itself. Positions are in m, angles in rad, times in s."""
        self.go_to(1.0, 1.0, yaw=0.0)
        self.wait(5.0)
        self.follow_velocity(surge=0.1, sway=0.0, yaw_rate=0.0, seconds=10.0)
        self.go_to(0.0, 0.0, yaw=0.0)

    # ---- what a mission can do ----

    def go_to(self, x: float, y: float, yaw: float, timeout: float = 90.0) -> None:
        """Go to a pose in the world frame, and return when the vessel is there."""
        self.get_logger().info(f"Going to x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
        self._use(POSITION_CONTROL)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "world"
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        handle = self._result(self._goals.send_goal_async(goal), 5.0, "the goal")
        if not handle.accepted:
            raise MissionError("The position controller refused the goal")
        try:
            result = self._result(handle.get_result_async(), timeout, "arriving")
        except MissionError:
            handle.cancel_goal_async()
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise MissionError("The position controller gave up the goal")

    def follow_velocity(
            self, surge: float, sway: float, yaw_rate: float, seconds: float) -> None:
        """Follow a velocity in the body frame, then command zero velocity."""
        self.get_logger().info(
            f"Velocity surge={surge:.2f}, sway={sway:.2f}, yaw rate={yaw_rate:.2f}")
        self._use(VELOCITY_CONTROL)

        command = Twist()
        command.linear.x = float(surge)
        command.linear.y = float(sway)
        command.angular.z = float(yaw_rate)
        timer = self.create_timer(0.1, lambda: self._velocity_pub.publish(command))
        try:
            self.wait(seconds)
        finally:
            self.destroy_timer(timer)
            self._velocity_pub.publish(Twist())

    def wait(self, seconds: float) -> None:
        """Let the vessel continue with what it is doing."""
        self._spin(seconds, lambda: False)

    # ---- how it works ----

    def start(self) -> None:
        """Wait until the vessel is ready, and then run the mission."""
        self.get_logger().info("Waiting for the vessel")
        clients = [self._select, *self._get_state.values(), *self._change_state.values()]
        while not (self.position is not None and self._goals.server_is_ready()
                   and all(client.service_is_ready() for client in clients)):
            rclpy.spin_once(self, timeout_sec=0.5)
        self.run()
        self.get_logger().info("Mission completed")

    def hold(self) -> None:
        """Stop, and let the position controller hold the vessel."""
        self._velocity_pub.publish(Twist())
        self.limit = math.inf  # The vessel may be outside the allowed area
        try:
            # Activating it makes it hold the vessel where it is. If it is active
            # already, it could still be on its way to the last goal.
            self._set_active(POSITION_CONTROL, False)
            self._use(POSITION_CONTROL)
        except MissionError as error:
            self.get_logger().error(f"Cannot hold the vessel: {error}")

    def _use(self, controller: str) -> None:
        """Let one controller drive the vessel.

        The previous controller stops last, so there always is a force.
        """
        self._set_active(controller, True)
        topic = FORCE_TOPICS[controller]
        request = self._select.call_async(MuxSelect.Request(topic=topic))
        if not self._result(request, 5.0, "selecting the force").success:
            raise MissionError(f"Cannot select {topic}")
        for other in FORCE_TOPICS:
            if other != controller:
                self._set_active(other, False)

    def _set_active(self, controller: str, active: bool) -> None:
        """Activate or deactivate a controller, which is a lifecycle node."""
        def state():
            request = self._get_state[controller].call_async(GetState.Request())
            return self._result(request, 5.0, f"state of {controller}").current_state.id

        if (state() == State.PRIMARY_STATE_ACTIVE) == active:
            return
        request = ChangeState.Request()
        request.transition.id = (
            Transition.TRANSITION_ACTIVATE if active else Transition.TRANSITION_DEACTIVATE)
        future = self._change_state[controller].call_async(request)
        if not self._result(future, 5.0, f"changing {controller}").success:
            raise MissionError(f"{controller} refused to change its state")

    def _result(self, future, timeout: float, what: str):
        if not self._spin(timeout, future.done):
            raise MissionError(f"Timeout: {what}")
        return future.result()

    def _spin(self, seconds: float, done) -> bool:
        """Handle messages until ``done()`` or the time is up."""
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while not done():
            if self.get_clock().now().nanoseconds > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
            if max(map(abs, self.position)) > self.limit:
                raise MissionError("The vessel left the allowed area")
        return True

    def _odom_callback(self, msg: Odometry) -> None:
        self.position = (msg.pose.pose.position.x, msg.pose.pose.position.y)


def main(args=None):
    rclpy.init(args=args)
    mission = Mission()
    try:
        mission.start()
    except MissionError as error:
        mission.get_logger().error(f"Mission stopped: {error}")
        mission.hold()
        sys.exit(1)
    except KeyboardInterrupt:
        pass
    finally:
        mission.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
