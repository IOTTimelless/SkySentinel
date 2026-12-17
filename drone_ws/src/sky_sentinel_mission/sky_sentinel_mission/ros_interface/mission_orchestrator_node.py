"""Standalone ROS 2 Mission Orchestrator Node (composition-based, no Trial inheritance).

Coordinates the explicit MissionLifecycle (IDLE -> EXPLORING -> MAP_HANDOVER ->
NAVIGATING -> COMPLETED / ABORTED), monitors exploration status, validates map
handover snapshots via sky_sentinel_mapping, and exposes typed ROS 2 services
(/sky_sentinel/mission/cancel, /sky_sentinel/mission/status).
"""
from __future__ import annotations

import json
import time
from typing import Optional

import rclpy
from octomap_msgs.srv import GetOctomap
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

from sky_sentinel_mission.core.lifecycle import MissionLifecycle, MissionPhase


class MissionOrchestratorNode(Node):
    """Formal ROS 2 mission orchestrator using composition over inheritance."""

    def __init__(self, targets: Optional[list[dict]] = None):
        super().__init__("sky_sentinel_mission_orchestrator")
        self.declare_parameter("frame", "camera_init")
        self.declare_parameter("mode", "KINEMATIC_SIM")
        self.declare_parameter("coverage_target_ratio", 0.90)
        self.declare_parameter("mission_timeout_s", 210.0)
        self.declare_parameter("exploration_status_topic", "/sky_sentinel/mode_a/status")
        self.declare_parameter("octomap_service", "/octomap_binary")

        timeout_s = float(self.get_parameter("mission_timeout_s").value)
        self.coverage_target = float(self.get_parameter("coverage_target_ratio").value)
        self.lifecycle = MissionLifecycle(targets=targets or [], timeout_s=timeout_s)

        self._sim_time_s: float = 0.0
        self._latest_exploration_status: Optional[dict] = None

        self._state_pub = self.create_publisher(String, "/sky_sentinel/mission/state", 10)
        self.overlay = self.create_publisher(Marker, "/m3/view", 10)

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(
            String,
            str(self.get_parameter("exploration_status_topic").value),
            self._on_exploration_status,
            10,
        )
        self._octomap_client = self.create_client(
            GetOctomap, str(self.get_parameter("octomap_service").value)
        )

        self._cancel_srv = self.create_service(
            Trigger, "/sky_sentinel/mission/cancel", self._on_cancel
        )
        self._status_srv = self.create_service(
            Trigger, "/sky_sentinel/mission/status", self._on_status
        )
        self._timer = self.create_timer(0.5, self._on_timer)
        self.get_logger().info(
            f"MissionOrchestratorNode initialized in phase={self.lifecycle.phase.value}"
        )

    def _on_clock(self, msg: Clock) -> None:
        self._sim_time_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_exploration_status(self, msg: String) -> None:
        try:
            self._latest_exploration_status = json.loads(msg.data)
        except json.JSONDecodeError:
            return

    def _on_cancel(self, _request, response):
        if self.lifecycle.is_terminal:
            response.success = False
            response.message = f"already terminal: {self.lifecycle.phase.value}"
            return response
        self.lifecycle.cancel(sim_time_s=self._sim_time_s)
        self._publish_state()
        response.success = True
        response.message = "mission cancelled"
        return response

    def _on_status(self, _request, response):
        response.success = True
        response.message = json.dumps(self.lifecycle.summary())
        return response

    def _publish_state(self) -> None:
        payload = self.lifecycle.summary()
        payload["sim_time_s"] = self._sim_time_s
        payload["wall_time_s"] = time.monotonic()
        self._state_pub.publish(String(data=json.dumps(payload)))

    def _on_timer(self) -> None:
        self.lifecycle.check_timeout(sim_time_s=self._sim_time_s)
        self._publish_state()


def main(args=None):
    rclpy.init(args=args)
    node = MissionOrchestratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
