"""Control ownership and Mode A / Mode B mutual exclusion guard for M1."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple


FORBIDDEN_PX4_CONTROL_TOPICS: Tuple[str, ...] = (
    "/fmu/in/offboard_control_mode",
    "/fmu/in/trajectory_setpoint",
    "/fmu/in/vehicle_command",
)

MODE_B_CONFLICT_NODES: Tuple[str, ...] = (
    "layered_path_offboard",
    "layered_global_planner",
    "local_cost_volume_apf",
    "global_replan_manager",
)

LEGACY_MODE_A_PX4_NODES: Tuple[str, ...] = (
    "fuel_pos_cmd_to_px4",
    "mode_a_offboard_mission",
)

AUTHORIZED_SITL_MOTION_NODES: Tuple[str, ...] = (
    "sky_sentinel_sitl_motion_node",
    "sitl_motion_node",
)


@dataclass(frozen=True)
class IsolationCheckResult:
    ok: bool
    enable_real_control: bool
    px4_control_publishers: Dict[str, int]
    conflicting_nodes: List[str]
    reasons: List[str]

    def to_dict(self) -> Dict[str, object]:
        return {
            "ok": self.ok,
            "enable_real_control": self.enable_real_control,
            "px4_control_publishers": dict(self.px4_control_publishers),
            "conflicting_nodes": list(self.conflicting_nodes),
            "reasons": list(self.reasons),
        }


def audit_control_isolation(
    *,
    enable_real_control: bool,
    px4_topic_pub_counts: Dict[str, int],
    active_node_names: Sequence[str],
    px4_topic_pub_nodes: Optional[Dict[str, Sequence[str]]] = None,
) -> IsolationCheckResult:
    """Fail-closed audit ensuring M1 only allows the sole authorized SITL motion node on /fmu/in/*."""
    reasons: List[str] = []
    if enable_real_control:
        reasons.append("enable_real_control must remain false during M1 (M0.6.3 safety lock)")

    pub_counts: Dict[str, int] = {}
    for topic in FORBIDDEN_PX4_CONTROL_TOPICS:
        cnt = int(px4_topic_pub_counts.get(topic, 0))
        pub_counts[topic] = cnt
        if cnt == 1 and px4_topic_pub_nodes is not None:
            pubs = [str(n).lstrip("/") for n in px4_topic_pub_nodes.get(topic, ())]
            if len(pubs) == 1 and pubs[0] in AUTHORIZED_SITL_MOTION_NODES and not enable_real_control:
                continue
        if cnt > 0:
            reasons.append(f"forbidden PX4 control publisher detected on {topic} (count={cnt})")

    normalized_nodes = {name.lstrip("/") for name in active_node_names}
    conflicts: List[str] = []
    for forbidden_node in MODE_B_CONFLICT_NODES + LEGACY_MODE_A_PX4_NODES:
        if forbidden_node in normalized_nodes:
            conflicts.append(forbidden_node)
            reasons.append(f"conflicting control/mode node active: {forbidden_node}")

    return IsolationCheckResult(
        ok=(len(reasons) == 0),
        enable_real_control=enable_real_control,
        px4_control_publishers=pub_counts,
        conflicting_nodes=conflicts,
        reasons=reasons,
    )
