"""Helpers for lifecycle nodes."""
from lifecycle_msgs.srv import ChangeState


def refuse_invalid_transitions(node) -> None:
    """Answer an impossible transition, such as activating twice, with a failure.

    Without this it raises an exception and stops the node on ROS 2 Humble and
    Jazzy.
    """
    for service in node.services:
        if service.srv_type is ChangeState:
            service.callback = _refusing(node, service.callback)


def _refusing(node, change_state):
    def callback(request, response):
        try:
            return change_state(request, response)
        except RuntimeError as error:  # RCLError
            node.get_logger().warning(f"Transition refused: {error}")
            response.success = False
            return response
    return callback
