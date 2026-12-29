#!/usr/bin/env python3
"""Chooses the force that drives the vessel, and with it the active controller.

The force multiplexer passes one force topic on to the thrust allocation. Two
services choose it, both with the topic as the request:

- controller_selector/select also activates the controller that publishes on the
  topic, and deactivates the others. For a topic without a controller, such as
  the one for teleoperation, all controllers are deactivated.
- controller_selector/select_topic only switches the multiplexer. Controllers
  stay as they are.

The topic controller_selector/selected tells which topic is chosen, also when
the multiplexer was switched directly. It is empty when that is not known. The
parameters are described in params/controller_selector.yaml.
"""
import rclpy
from geometry_msgs.msg import Wrench
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node, NodeNameNonExistentError
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import String
from topic_tools_interfaces.srv import MuxSelect

from cybership_controller.controller_selector_parameters import controller_selector

TIMEOUT = 1.0  # For an answer or a first force (s)
ABSENT_CHECKS = 2  # A controller that did not answer this often has restarted


class SelectionError(Exception):
    """The selection could not be made."""


class ControllerSelectorNode(Node):

    def __init__(self):
        super().__init__("controller_selector")
        params = controller_selector.ParamListener(self).get_params()
        self._controllers = dict(zip(params.topics, params.controllers))
        self._initial = params.initial
        # Checks in a row in which a controller did not answer
        self._absent = dict.fromkeys(params.controllers, ABSENT_CHECKS)
        self._selected = None  # Topic, "" if unknown, None before the first selection
        self._mismatch = None  # What the multiplexer did in the last check, if unexpected
        self._busy = None  # Future, done when the running task ends

        # Callbacks wait for answers, which arrive in other callbacks
        group = self._group = ReentrantCallbackGroup()
        self._get_state = {
            name: self.create_client(GetState, f"{name}/get_state", callback_group=group)
            for name in params.controllers}
        self._change_state = {
            name: self.create_client(ChangeState, f"{name}/change_state", callback_group=group)
            for name in params.controllers}
        self._mux = self.create_client(MuxSelect, "force_mux/select", callback_group=group)

        self._selected_pub = self.create_publisher(
            String, "~/selected",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(MuxSelect, "~/select", self._select_callback, callback_group=group)
        self.create_service(
            MuxSelect, "~/select_topic", self._select_topic_callback, callback_group=group)
        self.create_timer(1.0, self._supervise, callback_group=group)

    # ---- selecting ----

    async def _select_callback(self, request, response):
        return await self._answer(self._select, request, response)

    async def _select_topic_callback(self, request, response):
        return await self._answer(self._select_topic, request, response)

    async def _answer(self, select, request, response):
        await self._acquire()
        try:
            response.prev_topic = self._selected or ""
            await select(self._relative(request.topic))
            response.success = True
        except SelectionError as error:
            self.get_logger().error(f"Cannot select {request.topic}: {error}")
            response.success = False
        finally:
            self._release()
        return response

    async def _select(self, topic: str) -> None:
        """Select a topic; on failure the previous one stays selected."""
        previous = self._selected
        controller = self._controllers.get(topic)
        if controller is not None:
            # The previous controller drives the vessel until the new one works
            await self._activate(controller)
            try:
                # At startup there may be no odometry yet, so no force either
                if previous is not None and not await self._gives_force(topic):
                    raise SelectionError(f"{controller} gives no force, is there odometry?")
                await self._switch_mux(topic)
            except SelectionError:
                if topic != previous:
                    await self._deactivate(controller)
                raise
            await self._deactivate_all_but(controller)
        else:
            # Deactivated controllers command zero force. Let that through first,
            # because nothing may be publishing on the new topic yet.
            await self._deactivate_all_but(None)
            try:
                await self._switch_mux(topic)
            except SelectionError:
                if previous in self._controllers:
                    await self._activate(self._controllers[previous])
                raise

        self._set_selected(topic)

    async def _select_topic(self, topic: str) -> None:
        """Switch the multiplexer, and leave the controllers as they are."""
        await self._switch_mux(topic)
        self._set_selected(topic)

    def _set_selected(self, topic: str) -> None:
        self._selected = topic
        self._mismatch = None
        self._selected_pub.publish(String(data=topic))
        self.get_logger().info(f"Selected {topic or 'an unknown topic'}")

    def _relative(self, topic: str) -> str:
        """The name of a topic without the namespace of the vessel."""
        return topic.removeprefix(self.get_namespace().rstrip("/") + "/")

    async def _switch_mux(self, topic: str) -> None:
        response = await self._call(self._mux, MuxSelect.Request(topic=topic))
        if response is None or not response.success:
            raise SelectionError("the force multiplexer does not accept it")

    async def _gives_force(self, topic: str) -> bool:
        received = Future()
        subscription = self.create_subscription(
            Wrench, topic, lambda _: received.done() or received.set_result(True), 1,
            callback_group=self._group)
        result = await self._wait(received)
        self.destroy_subscription(subscription)
        return result is not None

    # ---- the multiplexer, which others can switch too ----

    def _topic_in_mux(self):
        """The topic that the multiplexer passes on, or None if there is none.

        It has no way to ask for it, but it subscribes to that topic only. It has
        an output only when someone publishes on the topic.
        """
        if self.count_publishers("control/force/command/mux") == 0:
            return None
        try:
            subscriptions = self.get_subscriber_names_and_types_by_node(
                "force_mux", self.get_namespace())
        except NodeNameNonExistentError:
            return None
        topics = [name for name, types in subscriptions if "geometry_msgs/msg/Wrench" in types]
        return self._relative(topics[0]) if len(topics) == 1 else None

    def _check_mux(self) -> None:
        """Notice when the multiplexer was switched directly."""
        found = self._topic_in_mux()
        if found is None:
            if not self._selected or self.count_publishers(self._selected) == 0:
                self._mismatch = None
                return  # As expected, nobody publishes on the selected topic
            found = ""
        if found == self._selected:
            self._mismatch = None
        elif found == self._mismatch:  # Twice, because the multiplexer needs a moment
            self._set_selected(found)
        else:
            self._mismatch = found

    # ---- controllers ----

    async def _activate(self, controller: str) -> None:
        if await self._state(controller) == State.PRIMARY_STATE_UNCONFIGURED:
            await self._transition(controller, Transition.TRANSITION_CONFIGURE)
        if await self._state(controller) == State.PRIMARY_STATE_INACTIVE:
            await self._transition(controller, Transition.TRANSITION_ACTIVATE)
        if await self._state(controller) != State.PRIMARY_STATE_ACTIVE:
            raise SelectionError(f"{controller} does not become active")

    async def _deactivate(self, controller: str) -> None:
        if await self._state(controller) == State.PRIMARY_STATE_ACTIVE:
            await self._transition(controller, Transition.TRANSITION_DEACTIVATE)

    async def _deactivate_all_but(self, controller) -> None:
        for other in self._controllers.values():
            if other != controller:
                await self._deactivate(other)

    async def _state(self, controller: str):
        response = await self._call(self._get_state[controller], GetState.Request())
        return None if response is None else response.current_state.id

    async def _transition(self, controller: str, transition: int) -> None:
        request = ChangeState.Request()
        request.transition.id = transition
        await self._call(self._change_state[controller], request)

    async def _supervise(self) -> None:
        """Make the first selection, and set up controllers that (re)started.

        A controller that someone deactivated or cleaned up is left alone.
        """
        if self._busy is not None:
            return
        await self._acquire()
        try:
            if self._selected is None:
                if self._mux.service_is_ready():
                    await self._select(self._initial)
                return
            self._check_mux()
            for topic, controller in self._controllers.items():
                state = await self._state(controller)
                restarted = self._absent[controller] >= ABSENT_CHECKS
                self._absent[controller] = 0 if state is not None else self._absent[controller] + 1
                if restarted and state == State.PRIMARY_STATE_UNCONFIGURED:
                    if topic == self._selected:
                        await self._activate(controller)
                        self.get_logger().info(f"Activated {controller} again")
                    else:
                        await self._transition(controller, Transition.TRANSITION_CONFIGURE)
        except SelectionError as error:
            self.get_logger().warning(f"Trying again: {error}", throttle_duration_sec=10.0)
        finally:
            self._release()

    # ---- one task at a time, and nothing waits forever ----

    async def _acquire(self) -> None:
        while self._busy is not None:
            await self._busy
        self._busy = Future()

    def _release(self) -> None:
        busy, self._busy = self._busy, None
        busy.set_result(None)

    async def _call(self, client, request):
        """Call a service; None if it does not answer."""
        if not client.service_is_ready():
            return None
        future = client.call_async(request)
        response = await self._wait(future)
        if response is None:
            client.remove_pending_request(future)
        return response

    async def _wait(self, future):
        """The result of the future, or None after TIMEOUT."""
        done = Future()

        def finish(_=None):
            if not done.done():
                done.set_result(None)

        future.add_done_callback(finish)
        timer = self.create_timer(TIMEOUT, finish, callback_group=self._group)
        await done
        self.destroy_timer(timer)
        return future.result() if future.done() else None


def main(args=None):
    rclpy.init(args=args)
    node = ControllerSelectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
