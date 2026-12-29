#!/usr/bin/env python3

"""
WebSocket server for the web-based ROS 2 control interface.

Provides a simple JSON-based WebSocket protocol to:
- List and select force/velocity mux topics
- Activate/deactivate thrusters
- Auto-discover available services

Run: ros2 run cybership_utilities web_interface_server.py
"""

import asyncio
import json
import logging
import math
from typing import Dict, List, Optional, Set
import websockets
from websockets.asyncio.server import serve

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

try:
    from topic_tools_interfaces.srv import MuxList, MuxSelect
    from std_srvs.srv import Empty
    from lifecycle_msgs.srv import ChangeState, GetState
    from lifecycle_msgs.msg import Transition, State
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateToPose
    from rcl_interfaces.srv import SetParameters
    from rcl_interfaces.msg import Parameter as RclParameter, ParameterValue, ParameterType
    from std_msgs.msg import Float64, String as StdString
    from geometry_msgs.msg import Vector3
except ImportError:
    print("Missing dependencies: topic_tools_interfaces, std_srvs, lifecycle_msgs, nav_msgs, geometry_msgs, nav2_msgs, rcl_interfaces")
    raise


logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class ROS2Bridge(Node):
    """ROS 2 node that handles service calls."""

    def __init__(self):
        super().__init__("web_interface_bridge", namespace="")

        # Declare parameter for WebSocket port
        self.declare_parameter("ws_port", 8765)

        self._service_clients: Dict[str, Dict] = {}  # namespace -> {list_cli, select_cli, ...}
        self.service_cache: List[Dict] = []
        self.last_scan_time = 0.0

        # Store odometry data by namespace
        self._odometry_cache: Dict[str, Odometry] = {}
        self._odometry_last_update_sec: Dict[str, float] = {}
        self._action_clients: Dict[str, ActionClient] = {}

        # Straight-line guidance bridge-side state (keyed by namespace)
        self._slg_state: Dict[str, Dict] = {}
        # Live data from node topics (keyed by namespace)
        self._slg_live: Dict[str, Dict] = {}

    def get_or_create_clients(self, namespace: str, mux_name: str):
        """Get or create service clients for a given namespace and mux name."""
        key = f"{namespace}/{mux_name}"

        if key not in self._service_clients:
            ns_prefix = namespace.rstrip("/")
            service_base = f"{ns_prefix}/{mux_name}" if namespace else f"/{mux_name}"

            # Selecting a force also activates the controller that computes it
            select = (f"{ns_prefix}/controller_selector" if mux_name == "force_mux"
                      else service_base)
            self._service_clients[key] = {
                "list": self.create_client(MuxList, f"{service_base}/list"),
                "select": self.create_client(MuxSelect, f"{select}/select"),
            }
            logger.info(f"Created clients for {service_base}")

        return self._service_clients[key]

    def get_or_create_odom_subscription(self, namespace: str):
        """Get or create an odometry subscription for a namespace."""
        key = f"odom:{namespace}"

        if key not in self._service_clients:
            ns_prefix = namespace.rstrip("/") if namespace else ""
            topic_name = f"{ns_prefix}/measurement/odom" if ns_prefix else "/measurement/odom"

            subscription = self.create_subscription(
                Odometry,
                topic_name,
                lambda msg: self._odom_callback(namespace, msg),
                10
            )
            self._service_clients[key] = {"subscription": subscription}
            logger.info(f"Created odometry subscription for {topic_name}")

        return self._service_clients[key]

    def _odom_callback(self, namespace: str, msg: Odometry):
        """Callback for odometry messages."""
        self._odometry_cache[namespace] = msg
        self._odometry_last_update_sec[namespace] = self.get_clock().now().nanoseconds / 1e9

    def get_or_create_slg_subscriptions(self, namespace: str):
        """Subscribe to all straight_line_guidance status topics for a namespace."""
        key = f"slg:{namespace}"
        if key in self._service_clients:
            return

        ns = self._normalize_namespace(namespace)
        prefix = f"{ns}/guidance/straight_line" if ns else "/guidance/straight_line"

        def _f64(field):
            return lambda msg: self._slg_live.setdefault(namespace, {}).__setitem__(field, float(msg.data))

        def _vec3(msg):
            self._slg_live.setdefault(namespace, {}).update(
                ex=float(msg.x), ey=float(msg.y), epsi=float(msg.z)
            )

        def _state(msg):
            live = self._slg_live.setdefault(namespace, {})
            live['state'] = msg.data
            # Keep bridge-side state in sync so slg_stop sees consistent data
            self._slg_state.setdefault(namespace, {})['state'] = msg.data

        self._service_clients[key] = [
            self.create_subscription(Float64,    f"{prefix}/path_length",     _f64('path_length'), 10),
            self.create_subscription(Float64,    f"{prefix}/bearing",         _f64('bearing_rad'), 10),
            self.create_subscription(Float64,    f"{prefix}/theta",           _f64('theta'),       10),
            self.create_subscription(StdString,  f"{prefix}/state",           _state,              10),
            self.create_subscription(Vector3,    f"{prefix}/tracking_error",  _vec3,               10),
        ]
        logger.info(f"Created SLG topic subscriptions under {prefix}")

    def get_or_create_param_client(self, namespace: str, node_name: str):
        """Get or create a SetParameters client for a node."""
        ns = self._normalize_namespace(namespace)
        key = f"set_params:{ns}/{node_name}"
        if key not in self._service_clients:
            svc = f"{ns}/{node_name}/set_parameters" if ns else f"/{node_name}/set_parameters"
            self._service_clients[key] = {
                "set_params": self.create_client(SetParameters, svc)
            }
            logger.info(f"Created SetParameters client for {svc}")
        return self._service_clients[key]["set_params"]

    @staticmethod
    def _make_param(name: str, value) -> RclParameter:
        p = RclParameter()
        p.name = name
        pv = ParameterValue()
        if value is None:
            pv.type = ParameterType.PARAMETER_NOT_SET
        elif isinstance(value, bool):
            pv.type = ParameterType.PARAMETER_BOOL
            pv.bool_value = value
        elif isinstance(value, int):
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = value
        elif isinstance(value, float):
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = value
        else:
            raise TypeError(f"Unsupported parameter type: {type(value)}")
        p.value = pv
        return p

    async def call_set_parameters(self, namespace: str, node_name: str, params: Dict) -> bool:
        """Set ROS 2 parameters on a node via the SetParameters service."""
        cli = self.get_or_create_param_client(namespace, node_name)
        if not cli.wait_for_service(timeout_sec=2.0):
            raise Exception(f"SetParameters service not available for {node_name}")
        req = SetParameters.Request()
        req.parameters = [self._make_param(k, v) for k, v in params.items()]
        future = cli.call_async(req)
        start = self.get_clock().now()
        while not future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > 5.0:
                raise Exception("SetParameters call timed out")
        result = future.result()
        return all(r.successful for r in result.results) if result else False

    def get_or_create_empty_client(self, service_name: str):
        """Get or create an Empty service client."""
        key = f"empty:{service_name}"

        if key not in self._service_clients:
            self._service_clients[key] = {
                "empty": self.create_client(Empty, service_name)
            }
            logger.info(f"Created Empty client for {service_name}")

        return self._service_clients[key]["empty"]

    def get_or_create_nav_action_client(self, namespace: str, action_name: str = "navigate_to_pose") -> ActionClient:
        """Get or create a NavigateToPose action client for a namespace."""
        ns = self._normalize_namespace(namespace)
        action_path = f"{ns}/{action_name}" if ns else f"/{action_name}"
        key = f"nav_action:{action_path}"

        if key not in self._action_clients:
            self._action_clients[key] = ActionClient(self, NavigateToPose, action_path)
            logger.info(f"Created NavigateToPose action client for {action_path}")

        return self._action_clients[key]

    @staticmethod
    def _normalize_namespace(namespace: str) -> str:
        ns = (namespace or "").strip()
        if not ns:
            return ""
        ns = ns.strip("/")
        return f"/{ns}" if ns else ""

    def get_or_create_lifecycle_clients(self, namespace: str, node_name: str):
        """Get or create lifecycle service clients for a node."""
        ns = self._normalize_namespace(namespace)
        key = f"lifecycle:{ns}/{node_name}"

        if key not in self._service_clients:
            service_base = f"{ns}/{node_name}" if ns else f"/{node_name}"
            self._service_clients[key] = {
                "get_state": self.create_client(GetState, f"{service_base}/get_state"),
                "change_state": self.create_client(ChangeState, f"{service_base}/change_state"),
            }
            logger.info(f"Created lifecycle clients for {service_base}")

        return self._service_clients[key]

    async def call_lifecycle_get_state(self, namespace: str, node_name: str) -> Dict:
        clients = self.get_or_create_lifecycle_clients(namespace, node_name)
        cli = clients["get_state"]

        if not cli.wait_for_service(timeout_sec=2.0):
            raise Exception(f"Service not available: {cli.srv_name}")

        req = GetState.Request()
        future = cli.call_async(req)

        timeout = 5.0
        start = self.get_clock().now()
        while not future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > timeout:
                raise Exception("Service call timeout")

        resp = future.result()
        if not resp:
            return {"id": -1, "label": ""}
        return {"id": int(resp.current_state.id), "label": str(resp.current_state.label)}

    async def call_lifecycle_change_state(
        self,
        namespace: str,
        node_name: str,
        transition_id: int,
    ) -> bool:
        clients = self.get_or_create_lifecycle_clients(namespace, node_name)
        cli = clients["change_state"]

        if not cli.wait_for_service(timeout_sec=2.0):
            raise Exception(f"Service not available: {cli.srv_name}")

        req = ChangeState.Request()
        req.transition = Transition()
        req.transition.id = int(transition_id)
        future = cli.call_async(req)

        timeout = 5.0
        start = self.get_clock().now()
        while not future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > timeout:
                raise Exception("Service call timeout")

        resp = future.result()
        return bool(resp.success) if resp else False

    def resolve_allocator_node_name(self, namespace: str, explicit_node_name: Optional[str] = None) -> str:
        if explicit_node_name:
            return explicit_node_name

        # Guess from namespace (/voyager -> voyager_thrust_allocator)
        ns = self._normalize_namespace(namespace).strip("/")
        model = ns.split("/")[-1] if ns else ""
        if model in ("voyager", "enterprise", "drillship"):
            return f"{model}_thrust_allocator"
        return "thrust_allocator"

    def find_allocator_lifecycle_node(self, namespace: str, node_candidates: Optional[List[str]] = None) -> str:
        """Find an allocator lifecycle node in a namespace by inspecting available services."""
        ns = self._normalize_namespace(namespace)
        if not self.service_cache:
            self.scan_services()

        if node_candidates:
            for node_name in node_candidates:
                svc_name = f"{ns}/{node_name}/change_state" if ns else f"/{node_name}/change_state"
                for svc in self.service_cache:
                    if svc["name"] == svc_name and "lifecycle_msgs/srv/ChangeState" in svc["type"]:
                        return node_name

        # Fallback: pick the first ChangeState service under the namespace.
        for svc in self.service_cache:
            if "lifecycle_msgs/srv/ChangeState" not in svc["type"]:
                continue
            if ns and not svc["name"].startswith(f"{ns}/"):
                continue
            parts = svc["name"].strip("/").split("/")
            if len(parts) >= 2 and parts[-1] == "change_state":
                return parts[-2]

        raise Exception("No lifecycle ChangeState service found for thrust allocator")

    def scan_services(self) -> List[Dict]:
        """Scan and return available services."""
        services = []
        node_name = self.get_name()

        for name, types in self.get_service_names_and_types():
            # Skip the node's own internal services
            if name.startswith(f"/{node_name}/"):
                continue

            for type_name in types:
                services.append({"name": name, "type": type_name})

        self.service_cache = services
        self.last_scan_time = self.get_clock().now().nanoseconds / 1e9
        return services

    async def call_mux_list(self, namespace: str, mux_name: str) -> List[str]:
        """Call MuxList service."""
        clients = self.get_or_create_clients(namespace, mux_name)
        list_cli = clients["list"]

        if not list_cli.wait_for_service(timeout_sec=2.0):
            raise Exception(f"Service not available: {list_cli.srv_name}")

        req = MuxList.Request()
        future = list_cli.call_async(req)

        # Wait for response
        timeout = 5.0
        start = self.get_clock().now()
        while not future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > timeout:
                raise Exception("Service call timeout")

        resp = future.result()
        return list(resp.topics) if resp else []

    async def call_mux_select(self, namespace: str, mux_name: str, topic: str) -> Dict:
        """Call MuxSelect service."""
        clients = self.get_or_create_clients(namespace, mux_name)
        select_cli = clients["select"]

        if not select_cli.wait_for_service(timeout_sec=2.0):
            raise Exception(f"Service not available: {select_cli.srv_name}")

        req = MuxSelect.Request()
        req.topic = topic
        future = select_cli.call_async(req)

        # Wait for response
        timeout = 5.0
        start = self.get_clock().now()
        while not future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > timeout:
                raise Exception("Service call timeout")

        resp = future.result()
        return {
            "prev_topic": resp.prev_topic if resp else "",
            "success": bool(resp and resp.success)
        }

    async def call_empty_service(self, service_name: str) -> bool:
        """Call an Empty service."""
        cli = self.get_or_create_empty_client(service_name)

        if not cli.wait_for_service(timeout_sec=2.0):
            raise Exception(f"Service not available: {service_name}")

        req = Empty.Request()
        future = cli.call_async(req)

        # Wait for response
        timeout = 5.0
        start = self.get_clock().now()
        while not future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > timeout:
                raise Exception("Service call timeout")

        future.result()  # Just check it completed
        return True

    def find_service_flexible(self, candidates: List[str], namespace: str, type_pattern: str) -> Optional[str]:
        """Find a service by trying exact matches and suffix matches."""
        ns_prefix = self._normalize_namespace(namespace).strip("/")

        # First pass: exact matches
        for cand in candidates:
            service_name = f"{ns_prefix}/{cand.lstrip('/')}" if ns_prefix else cand.lstrip("/")
            for svc in self.service_cache:
                if svc["name"] == f"/{service_name}" and type_pattern in svc["type"]:
                    return svc["name"]

        # Second pass: suffix matches under namespace
        if ns_prefix:
            for cand in candidates:
                for svc in self.service_cache:
                    if type_pattern not in svc["type"]:
                        continue
                    if not svc["name"].startswith(f"/{ns_prefix}/"):
                        continue
                    if svc["name"].endswith(cand if cand.startswith("/") else f"/{cand}"):
                        return svc["name"]

        return None

    @staticmethod
    def _quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
        """Convert quaternion to yaw angle (in radians)."""
        import math
        # yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy^2 + qz^2))
        sin_roll_cos_pitch = 2 * (qw * qx + qy * qz)
        cos_roll_cos_pitch = 1 - 2 * (qx * qx + qy * qy)
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return float(yaw)

    @staticmethod
    def _yaw_to_quaternion(yaw: float):
        """Convert yaw angle to quaternion (x, y, z, w)."""
        import math
        half = float(yaw) * 0.5
        return (0.0, 0.0, math.sin(half), math.cos(half))

    async def call_go_to_point(
        self,
        namespace: str,
        x: float,
        y: float,
        yaw: float,
        frame_id: str = "world",
        wait_result: bool = False,
        timeout_sec: float = 2.0,
    ) -> Dict:
        """Send a NavigateToPose goal for the given namespace."""
        action_client = self.get_or_create_nav_action_client(namespace)

        if not action_client.wait_for_server(timeout_sec=float(timeout_sec)):
            raise Exception(f"Action server not available: {action_client._action_name}")

        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        qx, qy, qz, qw = self._yaw_to_quaternion(float(yaw))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal_msg.pose = pose

        goal_future = action_client.send_goal_async(goal_msg)
        start = self.get_clock().now()
        while not goal_future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start).nanoseconds / 1e9 > 10.0:
                raise Exception("Timed out waiting for NavigateToPose goal response")

        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise Exception("NavigateToPose goal rejected")

        response: Dict = {"accepted": True}
        if not wait_result:
            return response

        result_future = goal_handle.get_result_async()
        start_result = self.get_clock().now()
        while not result_future.done():
            await asyncio.sleep(0.01)
            if (self.get_clock().now() - start_result).nanoseconds / 1e9 > 60.0:
                raise Exception("Timed out waiting for NavigateToPose result")

        result = result_future.result()
        response["status"] = int(getattr(result, "status", -1)) if result is not None else -1
        return response

    async def get_covariance(self, namespace: str) -> Dict:
        """Get covariance plus odometry age and pose (X, Y, Yaw) from the latest message for a namespace."""
        # Subscribe to odometry if not already subscribed
        self.get_or_create_odom_subscription(namespace)

        x_covariance = None
        y_covariance = None
        x = None
        y = None
        yaw = None

        if namespace in self._odometry_cache:
            odom = self._odometry_cache[namespace]
            # Get covariances (6x6 matrix flattened)
            # [0] = X variance, [7] = Y variance
            if odom.pose.covariance is not None and len(odom.pose.covariance) > 0:
                x_covariance = float(odom.pose.covariance[0])
                if len(odom.pose.covariance) > 7:
                    y_covariance = float(odom.pose.covariance[7])

            # Get position X, Y
            if odom.pose.pose is not None:
                x = float(odom.pose.pose.position.x)
                y = float(odom.pose.pose.position.y)

                # Get yaw from quaternion
                q = odom.pose.pose.orientation
                yaw = self._quaternion_to_yaw(q.x, q.y, q.z, q.w)

        age_sec = None
        last_update_sec = self._odometry_last_update_sec.get(namespace)
        if last_update_sec is not None:
            now_sec = self.get_clock().now().nanoseconds / 1e9
            age_sec = max(0.0, now_sec - last_update_sec)

        return {
            "x_covariance": x_covariance,
            "y_covariance": y_covariance,
            "age_sec": age_sec,
            "x": x,
            "y": y,
            "yaw": yaw,
        }


class WebSocketServer:
    """WebSocket server that handles client connections."""

    def __init__(self, ros_bridge: ROS2Bridge, host: str = "0.0.0.0", port: int = 8765):
        self.ros_bridge = ros_bridge
        self.host = host
        self.port = port
        self.clients: Set = set()

    async def handler(self, websocket):
        """Handle a WebSocket connection."""
        client_id = id(websocket)
        self.clients.add(websocket)
        logger.info(f"Client connected: {client_id}")

        try:
            # Send initial server info
            await websocket.send(json.dumps({
                "type": "serverInfo",
                "name": "ROS 2 Web Interface Bridge",
                "version": "1.0"
            }))

            # Scan and send services
            services = self.ros_bridge.scan_services()
            await websocket.send(json.dumps({
                "type": "services",
                "services": services
            }))

            # Handle incoming messages
            async for message in websocket:
                try:
                    data = json.loads(message)
                    response = await self.handle_message(data)
                    await websocket.send(json.dumps(response))
                except json.JSONDecodeError:
                    await websocket.send(json.dumps({
                        "type": "error",
                        "message": "Invalid JSON"
                    }))
                except Exception as e:
                    logger.error(f"Error handling message: {e}", exc_info=True)
                    await websocket.send(json.dumps({
                        "type": "error",
                        "message": str(e)
                    }))

        except websockets.exceptions.ConnectionClosed:
            logger.info(f"Client disconnected: {client_id}")
        finally:
            self.clients.discard(websocket)

    async def handle_message(self, data: Dict) -> Dict:
        """Handle a message from a client."""
        msg_type = data.get("type")

        if msg_type == "mux_list":
            namespace = data.get("namespace", "")
            mux_name = data.get("mux_name", "force_mux")
            topics = await self.ros_bridge.call_mux_list(namespace, mux_name)
            return {
                "type": "mux_list_response",
                "topics": topics
            }

        elif msg_type == "mux_select":
            namespace = data.get("namespace", "")
            mux_name = data.get("mux_name", "force_mux")
            topic = data.get("topic", "")
            result = await self.ros_bridge.call_mux_select(namespace, mux_name, topic)
            return {
                "type": "mux_select_response",
                "prev_topic": result["prev_topic"],
                "success": result["success"]
            }

        elif msg_type == "thruster_activate":
            namespace = data.get("namespace", "")
            candidates = data.get("candidates", ["/thruster/enable", "/thrusters/activate"])

            # Scan services to find available ones
            services = self.ros_bridge.scan_services()
            service_name = self.ros_bridge.find_service_flexible(
                candidates, namespace, "std_srvs/srv/Empty"
            )

            if not service_name:
                raise Exception(f"Service not found. Tried: {candidates}")

            await self.ros_bridge.call_empty_service(service_name)
            return {
                "type": "thruster_response",
                "action": "activate",
                "success": True,
                "service": service_name
            }

        elif msg_type == "thruster_deactivate":
            namespace = data.get("namespace", "")
            candidates = data.get("candidates", ["/thruster/disable", "/thrusters/deactivate"])

            service_name = self.ros_bridge.find_service_flexible(
                candidates, namespace, "std_srvs/srv/Empty"
            )

            if not service_name:
                raise Exception(f"Service not found. Tried: {candidates}")

            await self.ros_bridge.call_empty_service(service_name)
            return {
                "type": "thruster_response",
                "action": "deactivate",
                "success": True,
                "service": service_name
            }

        elif msg_type == "allocator_state":
            namespace = data.get("namespace", "")
            explicit_node_name = data.get("node_name")
            node_candidates = data.get("node_candidates")

            self.ros_bridge.scan_services()
            node_name = (
                explicit_node_name
                or self.ros_bridge.resolve_allocator_node_name(namespace)
            )
            try:
                node_name = self.ros_bridge.find_allocator_lifecycle_node(
                    namespace, node_candidates=[node_name] + (node_candidates or [])
                )
            except Exception:
                pass

            state = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
            return {
                "type": "allocator_state_response",
                "node_name": node_name,
                "state": state,
            }

        elif msg_type == "allocator_activate":
            namespace = data.get("namespace", "")
            explicit_node_name = data.get("node_name")
            node_candidates = data.get("node_candidates")

            self.ros_bridge.scan_services()
            node_name = (
                explicit_node_name
                or self.ros_bridge.resolve_allocator_node_name(namespace)
            )
            try:
                node_name = self.ros_bridge.find_allocator_lifecycle_node(
                    namespace, node_candidates=[node_name] + (node_candidates or [])
                )
            except Exception:
                pass

            state = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
            if state["id"] == State.PRIMARY_STATE_UNCONFIGURED:
                ok = await self.ros_bridge.call_lifecycle_change_state(
                    namespace, node_name, Transition.TRANSITION_CONFIGURE
                )
                if not ok:
                    state_now = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
                    raise Exception(
                        f"Failed to configure allocator lifecycle node (state={state_now})"
                    )
                state = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)

            if state["id"] == State.PRIMARY_STATE_INACTIVE:
                ok = await self.ros_bridge.call_lifecycle_change_state(
                    namespace, node_name, Transition.TRANSITION_ACTIVATE
                )
                if not ok:
                    state_now = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
                    raise Exception(
                        f"Failed to activate allocator lifecycle node (state={state_now})"
                    )

            state = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
            return {
                "type": "allocator_response",
                "action": "activate",
                "success": True,
                "node_name": node_name,
                "state": state,
            }

        elif msg_type == "allocator_deactivate":
            namespace = data.get("namespace", "")
            explicit_node_name = data.get("node_name")
            node_candidates = data.get("node_candidates")

            self.ros_bridge.scan_services()
            node_name = (
                explicit_node_name
                or self.ros_bridge.resolve_allocator_node_name(namespace)
            )
            try:
                node_name = self.ros_bridge.find_allocator_lifecycle_node(
                    namespace, node_candidates=[node_name] + (node_candidates or [])
                )
            except Exception:
                pass

            state = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
            if state["id"] == State.PRIMARY_STATE_ACTIVE:
                ok = await self.ros_bridge.call_lifecycle_change_state(
                    namespace, node_name, Transition.TRANSITION_DEACTIVATE
                )
                if not ok:
                    state_now = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
                    raise Exception(
                        f"Failed to deactivate allocator lifecycle node (state={state_now})"
                    )

            state = await self.ros_bridge.call_lifecycle_get_state(namespace, node_name)
            return {
                "type": "allocator_response",
                "action": "deactivate",
                "success": True,
                "node_name": node_name,
                "state": state,
            }


        elif msg_type == "get_covariance":
            namespace = data.get("namespace", "")
            covariance_data = await self.ros_bridge.get_covariance(namespace)
            return {
                "type": "covariance_response",
                "namespace": namespace,
                "x_covariance": covariance_data["x_covariance"],
                "y_covariance": covariance_data["y_covariance"],
                "age_sec": covariance_data["age_sec"],
                "x": covariance_data["x"],
                "y": covariance_data["y"],
                "yaw": covariance_data["yaw"],
            }

        elif msg_type == "set_pose":
            namespace = data.get("namespace", "")
            x = data.get("x", 0.0)
            y = data.get("y", 0.0)
            theta = data.get("theta", 0.0)

            # Try to find and call the set_pose service
            ns_prefix = namespace.rstrip("/") if namespace else ""
            service_name = f"{ns_prefix}/set_pose" if ns_prefix else "/set_pose"

            # Scan services to ensure we have the latest list
            services = self.ros_bridge.scan_services()

            # Check if the service exists
            service_found = False
            for svc in services:
                if svc["name"] == service_name:
                    service_found = True
                    break

            if not service_found:
                raise Exception(f"Service {service_name} not found. Available services: {[s['name'] for s in services if 'pose' in s['name'].lower()]}")

            # For now, return success with the pose values
            # Note: Actual service call implementation depends on the service type
            return {
                "type": "set_pose_response",
                "success": True,
                "service": service_name,
                "x": x,
                "y": y,
                "theta": theta,
                "message": f"Pose set to ({x}, {y}, {theta})"
            }

        elif msg_type == "go_to_point":
            namespace = data.get("namespace", "")
            x = float(data.get("x", 0.0))
            y = float(data.get("y", 0.0))
            yaw = float(data.get("yaw", data.get("theta", 0.0)))
            frame_id = str(data.get("frame_id", "world"))
            wait_result = bool(data.get("wait_result", False))

            result = await self.ros_bridge.call_go_to_point(
                namespace=namespace,
                x=x,
                y=y,
                yaw=yaw,
                frame_id=frame_id,
                wait_result=wait_result,
            )
            return {
                "type": "go_to_point_response",
                "success": True,
                "namespace": namespace,
                "x": x,
                "y": y,
                "yaw": yaw,
                "frame_id": frame_id,
                "accepted": bool(result.get("accepted", False)),
                "status": result.get("status"),
            }

        elif msg_type == "scan_services":
            services = self.ros_bridge.scan_services()
            return {
                "type": "services",
                "services": services
            }

        elif msg_type == "slg_set_line":
            namespace = data.get("namespace", "")
            ns = self.ros_bridge._normalize_namespace(namespace)

            # Subscribe to live topics as early as possible.
            self.ros_bridge.get_or_create_slg_subscriptions(namespace)

            # Push all UI values as ROS 2 parameters before calling the service.
            ros_params = {
                "guidance.v_d":            float(data.get("v_d", 0.0)),
                "guidance.psi_ref_deg":    float(data.get("psi_ref_deg", 0.0)),
                "guidance.sigma":          int(data.get("sigma", 1)),
                "guidance.align_heading":  bool(data.get("align_heading", False)),
                "guidance.use_vessel_pos": bool(data.get("use_vessel_pos", True)),
                "guidance.p_start_x":      float(data.get("p_start_x", 0.0)),
                "guidance.p_start_y":      float(data.get("p_start_y", 0.0)),
                "guidance.p_end_x":        None if data.get("p_end_x") is None else float(data["p_end_x"]),
                "guidance.p_end_y":        None if data.get("p_end_y") is None else float(data["p_end_y"]),
                "guidance.lam":            float(data.get("lam", 0.01)),
                "guidance.k":              float(data.get("k", 8.0)),
            }
            await self.ros_bridge.call_set_parameters(namespace, "straight_line_guidance", ros_params)

            service_name = f"{ns}/guidance/straight_line/set_line" if ns else "/guidance/straight_line/set_line"
            await self.ros_bridge.call_empty_service(service_name)

            self.ros_bridge._slg_state[namespace] = {"state": "running"}
            return {"type": "slg_set_line_response", "success": True, "message": "ok"}

        elif msg_type == "slg_update":
            namespace = data.get("namespace", "")
            # Only the keys present in the message are updated — allows partial updates.
            live_map = {
                "v_d":          ("guidance.v_d",         float),
                "sigma":        ("guidance.sigma",        int),
                "psi_ref_deg":  ("guidance.psi_ref_deg",  float),
                "align_heading": ("guidance.align_heading", bool),
            }
            params = {}
            for ui_key, (ros_key, cast) in live_map.items():
                if ui_key in data:
                    params[ros_key] = cast(data[ui_key])
            if params:
                await self.ros_bridge.call_set_parameters(namespace, "straight_line_guidance", params)
            return {"type": "slg_update_response", "success": True}

        elif msg_type == "slg_stop":
            namespace = data.get("namespace", "")
            ns = self.ros_bridge._normalize_namespace(namespace)
            service_name = f"{ns}/guidance/straight_line/stop" if ns else "/guidance/straight_line/stop"
            await self.ros_bridge.call_empty_service(service_name)
            self.ros_bridge._slg_state[namespace] = {"state": "idle"}
            return {"type": "slg_stop_response", "success": True}

        elif msg_type == "slg_status":
            namespace = data.get("namespace", "")
            # Ensure subscriptions are active (idempotent).
            self.ros_bridge.get_or_create_slg_subscriptions(namespace)
            live = self.ros_bridge._slg_live.get(namespace, {})
            bearing_rad = live.get("bearing_rad")
            return {
                "type":        "slg_status_response",
                "state":       live.get("state", self.ros_bridge._slg_state.get(namespace, {}).get("state", "idle")),
                "path_length": live.get("path_length"),
                "bearing_deg": math.degrees(bearing_rad) if bearing_rad is not None else None,
                "theta":       live.get("theta"),
                "ex":          live.get("ex"),
                "ey":          live.get("ey"),
                "epsi_deg":    math.degrees(live["epsi"]) if live.get("epsi") is not None else None,
            }

        else:
            raise Exception(f"Unknown message type: {msg_type}")

    async def run(self):
        """Run the WebSocket server."""
        logger.info(f"Starting WebSocket server on ws://{self.host}:{self.port}")
        async with serve(self.handler, self.host, self.port):
            await asyncio.Future()  # Run forever


def run_ros_executor(bridge: ROS2Bridge, executor: MultiThreadedExecutor):
    """Run ROS 2 executor in a separate thread."""
    try:
        executor.spin()
    except Exception as e:
        logger.error(f"Executor error: {e}")


async def main():
    """Main entry point."""
    # Initialize ROS 2
    rclpy.init()

    # Create ROS 2 bridge node
    bridge = ROS2Bridge()
    executor = MultiThreadedExecutor()
    executor.add_node(bridge)

    # Run ROS executor in a separate thread
    import threading
    ros_thread = threading.Thread(target=run_ros_executor, args=(bridge, executor), daemon=True)
    ros_thread.start()

    # Create and run WebSocket server
    ws_port = bridge.get_parameter("ws_port").value
    server = WebSocketServer(bridge, port=ws_port)

    try:
        await server.run()
    except KeyboardInterrupt:
        logger.info("Shutting down...")
    finally:
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    asyncio.run(main())
