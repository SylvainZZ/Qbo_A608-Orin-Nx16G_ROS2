"""ROS 2 bridge: independent, supervised read-only HA session."""
from __future__ import annotations

import json
from typing import Any, Dict

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from builtin_interfaces.msg import Time as RosTime

from qbo_ha_interfaces.msg import EntityState, HaConnectionStatus
from qbo_ha_interfaces.srv import CallHaService, GetEntityState, GetAllStates

from .ha_runtime import AsyncRuntime
from .ha_session import ConnectionSupervisor
from .ha_websocket import HAError


def _ros_now(node: Node) -> RosTime:
    sec, nsec = node.get_clock().now().seconds_nanoseconds()
    t = RosTime()
    t.sec = sec
    t.nanosec = nsec
    return t


def _raw_to_entity_state(raw: Dict[str, Any], node: Node) -> EntityState:
    """Convert a HA state dict to an EntityState ROS2 message."""
    msg = EntityState()
    msg.stamp = _ros_now(node)
    msg.entity_id = raw.get("entity_id", "")
    msg.domain = msg.entity_id.split(".")[0] if "." in msg.entity_id else ""
    attrs = raw.get("attributes") or {}
    msg.friendly_name = str(attrs.get("friendly_name", msg.entity_id))
    msg.state = str(raw.get("state", ""))
    msg.attributes = json.dumps(attrs)
    msg.area_id = ""  # populated by optional entity-registry cache (future work)
    return msg


class HaBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("ha_bridge")
        self.declare_parameter("ha_ws_url", "")
        self.declare_parameter("ha_token", "")
        self.declare_parameter("reconnect_delay_s", 5.0)
        self.declare_parameter("all_states_period_s", 0.0)

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._pub_state = self.create_publisher(EntityState, "~/entity_state", 50)
        self._pub_conn = self.create_publisher(HaConnectionStatus, "~/connection", latched)

        # Configuration is validated before starting the background thread.
        # Secrets remain in private configuration; never put them in logs.
        self._supervisor = ConnectionSupervisor(
            self.get_parameter("ha_ws_url").value,
            self.get_parameter("ha_token").value,
            reconnect_delay_s=self.get_parameter("reconnect_delay_s").value,
            snapshot_period_s=self.get_parameter("all_states_period_s").value,
            on_status=self._publish_conn_status,
            on_snapshot=self._publish_snapshot,
            on_event=self._on_state_changed,
        )
        self.create_service(CallHaService, "~/call_service", self._srv_call_service)
        self.create_service(GetEntityState, "~/get_entity_state", self._srv_get_entity_state)
        self.create_service(GetAllStates, "~/get_all_states", self._srv_get_all_states)
        self._runtime = AsyncRuntime(self._supervisor)
        self.get_logger().info("Home Assistant bridge started in READ_ONLY mode")

    def _publish_snapshot(self, states):
        for raw in states:
            self._pub_state.publish(_raw_to_entity_state(raw, self))

    def _on_state_changed(self, raw_event):
        data = raw_event["event"]["data"]
        new_state = data["new_state"]
        if new_state is None:
            # Local tombstone for a HA state_changed event with new_state=null,
            # not a fabricated measurement or physical device state.
            new_state = {"entity_id": data["entity_id"], "state": "removed", "attributes": {}}
        self._pub_state.publish(_raw_to_entity_state(new_state, self))

    def _publish_conn_status(self, status):
        msg = HaConnectionStatus()
        msg.stamp = _ros_now(self)
        msg.connected = status.ready
        msg.ha_url = ""  # retained for wire compatibility; never expose private URL
        msg.message = status.state + (": " + status.reason if status.reason else "")
        self._pub_conn.publish(msg)
        self.get_logger().info("HA status: " + msg.message)

    def _srv_call_service(
        self,
        request: CallHaService.Request,
        response: CallHaService.Response,
    ) -> CallHaService.Response:
        # B1 safety interlock. Keep the existing ROS service available to
        # return an explicit refusal, but do not schedule any HA coroutine.
        # No ROS parameter, request field or reconnect can unlock this path.
        response.success = False
        response.error_message = "READ_ONLY: Home Assistant writes are disabled during qualification"
        response.result = ""
        return response

    def _srv_get_entity_state(self, request, response):
        response.success = False
        try:
            raw = self._runtime.read(self._supervisor.get_state, request.entity_id)
            if raw is None:
                response.error_message = "ENTITY_NOT_FOUND"
            else:
                response.entity_state = _raw_to_entity_state(raw, self)
                response.success = True
        except HAError as exc:
            response.error_message = exc.code
        except Exception:
            response.error_message = "INTERNAL_ERROR"
        return response

    def _srv_get_all_states(self, request, response):
        response.success = False
        try:
            states = self._runtime.read(self._supervisor.get_states)
            domain_filter = request.domain_filter.strip()
            response.states = [
                _raw_to_entity_state(raw, self) for raw in states
                if not domain_filter or raw["entity_id"].startswith(domain_filter + ".")
            ]
            response.success = True
        except HAError as exc:
            response.error_message = exc.code
        except Exception:
            response.error_message = "INTERNAL_ERROR"
        return response

    def destroy_node(self):
        if not self._runtime.stop():
            self.get_logger().error("HA runtime did not stop within its deadline")
            raise RuntimeError("HA_RUNTIME_STOP_FAILED")
        return super().destroy_node()
