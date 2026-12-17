"""Standalone ROS 2 3D layered planning worker node.

Loads a versioned .bt OctoMap snapshot via sky_sentinel_mapping.Volume, applies
incremental occupied voxel keys (with optional occluded-column invalidation),
runs Underlay LayeredGlobalPlanner via LayeredPlannerAdapter, and certifies every
candidate route against swept-sphere clearance.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from sky_sentinel_mapping.core.volume import Volume
from sky_sentinel_navigation.adapters.global_planner import LayeredPlannerAdapter


class PlanningWorkerNode(Node):
    """Persistent ROS 2 planning worker with incremental map overlay and clearance retry."""

    def __init__(
        self,
        map_bt_path: str | Path | None = None,
        *,
        invalidate_occluded_columns: bool | None = None,
        node_name: str = "sky_sentinel_planning_worker",
    ):
        super().__init__(node_name)
        self.declare_parameter("map_bt_path", str(map_bt_path or ""))
        self.declare_parameter(
            "invalidate_occluded_columns",
            True if invalidate_occluded_columns is None else bool(invalidate_occluded_columns),
        )
        self.declare_parameter("request_topic", "/r1/request")
        self.declare_parameter("candidate_topic", "/r1/candidate")
        self.declare_parameter("default_start", [0.0, 0.0, 1.5])
        self.declare_parameter("default_goal", [2.0, 0.0, 1.5])
        self.declare_parameter("clearance_retry_steps", 6)

        bt_str = str(map_bt_path) if map_bt_path else str(self.get_parameter("map_bt_path").value)
        if not bt_str:
            raise ValueError("map_bt_path parameter is required for PlanningWorkerNode")

        self.shadow = (
            bool(invalidate_occluded_columns)
            if invalidate_occluded_columns is not None
            else bool(self.get_parameter("invalidate_occluded_columns").value)
        )
        self.default_start = list(self.get_parameter("default_start").value)
        self.default_goal = list(self.get_parameter("default_goal").value)
        self.retry_steps = int(self.get_parameter("clearance_retry_steps").value)

        self.vol = Volume(Path(bt_str))
        self.planner = LayeredPlannerAdapter(self.vol)

        req_topic = str(self.get_parameter("request_topic").value)
        cand_topic = str(self.get_parameter("candidate_topic").value)
        self.pub = self.create_publisher(String, cand_topic, 10)
        self.sub = self.create_subscription(String, req_topic, self.solve, 10)
        self.get_logger().info(
            f"PlanningWorkerNode ready: map={bt_str}, shadow={self.shadow}, "
            f"req={req_topic}, cand={cand_topic}"
        )

    def solve(self, msg: String) -> None:
        try:
            req = json.loads(msg.data)
            revision = req["revision"]
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f"Ignoring malformed planning request: {exc}")
            return
        self.vol.reset_to_base()
        self.vol.apply_occupied_keys(
            req.get("keys", []), invalidate_column_free=self.shadow
        )
        start = req.get("start", self.default_start)
        goal = req.get("goal", self.default_goal)
        route = self.planner.plan(start, goal, 0.0)
        if route.get("reason") == "swept sphere intersects blocked volume":
            # Increase only candidate-node clearance; keep endpoint and edge certification fixed.
            max_margin = math.hypot(self.vol.res * math.sqrt(2.0), 0.25) / 2.0
            for margin in np.linspace(0.03, max_margin, self.retry_steps):
                route = self.planner.plan(start, goal, 0.0, edge_margin=float(margin))
                if route["feasible"] or route.get("reason") == "no layered route":
                    break
        payload = dict(
            goal_id=req.get("goal_id", ""),
            revision=revision,
            route=route,
            generated=time.monotonic(),
        )
        self.pub.publish(String(data=json.dumps(payload)))

    def destroy_node(self) -> bool:
        self.planner.close()
        return super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--map", dest="map_bt", default=None)
    parser.add_argument("--no-shadow", action="store_true")
    known, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = PlanningWorkerNode(
        map_bt_path=known.map_bt,
        invalidate_occluded_columns=(False if known.no_shadow else None),
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
