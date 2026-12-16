"""Explicit mission lifecycle state machine: IDLE -> EXPLORING -> MAP_HANDOVER -> NAVIGATING -> COMPLETED / ABORTED."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import time
from typing import Optional


class MissionPhase(str, Enum):
    IDLE = "IDLE"
    EXPLORING = "EXPLORING"
    MAP_HANDOVER = "MAP_HANDOVER"
    NAVIGATING = "NAVIGATING"
    COMPLETED = "COMPLETED"
    ABORTED = "ABORTED"


TERMINAL_PHASES = frozenset({MissionPhase.COMPLETED, MissionPhase.ABORTED})

ALLOWED_TRANSITIONS: dict[MissionPhase, frozenset[MissionPhase]] = {
    MissionPhase.IDLE: frozenset({MissionPhase.EXPLORING, MissionPhase.ABORTED}),
    MissionPhase.EXPLORING: frozenset({MissionPhase.MAP_HANDOVER, MissionPhase.ABORTED}),
    MissionPhase.MAP_HANDOVER: frozenset({MissionPhase.NAVIGATING, MissionPhase.ABORTED}),
    MissionPhase.NAVIGATING: frozenset({MissionPhase.COMPLETED, MissionPhase.ABORTED}),
    MissionPhase.COMPLETED: frozenset(),
    MissionPhase.ABORTED: frozenset(),
}


@dataclass(frozen=True)
class MissionTransition:
    from_phase: MissionPhase
    to_phase: MissionPhase
    reason: str
    wall_time_s: float
    sim_time_s: float


@dataclass
class TargetRecord:
    target_id: str
    xyz: list[float]
    yaw_rad: float
    target_type: str = "inspection"
    status: str = "PENDING"
    detail: dict = field(default_factory=dict)


class MissionLifecycle:
    """Enforces valid exploration-to-navigation mission transitions, timeouts, and cancellation."""

    def __init__(self, targets: Optional[list[dict]] = None, timeout_s: float = 210.0):
        self.phase: MissionPhase = MissionPhase.IDLE
        self.timeout_s: float = float(timeout_s)
        self.started_wall_s: Optional[float] = None
        self.abort_reason: str = ""
        self.snapshot_version: str = ""
        self.history: list[MissionTransition] = []
        self.targets: list[TargetRecord] = [
            TargetRecord(
                target_id=str(t["id"]),
                xyz=list(map(float, t["xyz"])),
                yaw_rad=float(t.get("yaw", 0.0)),
                target_type=str(t.get("type", "inspection")),
            )
            for t in (targets or [])
        ]
        self.active_target_index: int = -1

    @property
    def is_terminal(self) -> bool:
        return self.phase in TERMINAL_PHASES

    def transition(
        self, target: MissionPhase, reason: str, *, sim_time_s: float = 0.0, wall_time_s: Optional[float] = None
    ) -> MissionTransition:
        now = time.monotonic() if wall_time_s is None else float(wall_time_s)
        if self.phase in TERMINAL_PHASES:
            raise ValueError(f"cannot transition out of terminal phase {self.phase.value}")
        if target not in ALLOWED_TRANSITIONS[self.phase]:
            raise ValueError(f"illegal mission transition {self.phase.value} -> {target.value}")
        if self.started_wall_s is None and target == MissionPhase.EXPLORING:
            self.started_wall_s = now
        if target == MissionPhase.ABORTED:
            self.abort_reason = reason
            for t in self.targets:
                if t.status in ("PENDING", "ACTIVE"):
                    t.status = "ABORTED"
        record = MissionTransition(self.phase, target, reason, now, float(sim_time_s))
        self.phase = target
        self.history.append(record)
        return record

    def start_exploration(self, *, sim_time_s: float = 0.0) -> MissionTransition:
        return self.transition(MissionPhase.EXPLORING, "exploration_started", sim_time_s=sim_time_s)

    def begin_map_handover(self, reason: str = "exploration_complete", *, sim_time_s: float = 0.0) -> MissionTransition:
        return self.transition(MissionPhase.MAP_HANDOVER, reason, sim_time_s=sim_time_s)

    def start_navigation(self, snapshot_version: str, *, sim_time_s: float = 0.0) -> MissionTransition:
        if not snapshot_version:
            raise ValueError("snapshot_version is required before entering NAVIGATING")
        self.snapshot_version = str(snapshot_version)
        return self.transition(
            MissionPhase.NAVIGATING, f"snapshot_bound:{snapshot_version[:12]}", sim_time_s=sim_time_s
        )

    def activate_target(self, index: int) -> TargetRecord:
        if self.phase != MissionPhase.NAVIGATING:
            raise ValueError(f"cannot activate target in phase {self.phase.value}")
        self.active_target_index = index
        rec = self.targets[index]
        rec.status = "ACTIVE"
        return rec

    def mark_target_arrived(self, index: int, detail: Optional[dict] = None) -> TargetRecord:
        if self.phase != MissionPhase.NAVIGATING:
            raise ValueError(f"cannot mark arrival in phase {self.phase.value}")
        rec = self.targets[index]
        rec.status = "ARRIVED"
        if detail:
            rec.detail.update(detail)
        return rec

    def complete(self, *, sim_time_s: float = 0.0) -> MissionTransition:
        if any(t.status != "ARRIVED" for t in self.targets):
            raise ValueError("cannot complete mission before all targets arrive")
        return self.transition(MissionPhase.COMPLETED, "all_targets_arrived", sim_time_s=sim_time_s)

    def abort(self, reason: str, *, sim_time_s: float = 0.0) -> Optional[MissionTransition]:
        if self.is_terminal:
            return None
        return self.transition(MissionPhase.ABORTED, reason, sim_time_s=sim_time_s)

    def cancel(self, *, sim_time_s: float = 0.0) -> Optional[MissionTransition]:
        return self.abort("cancelled_by_request", sim_time_s=sim_time_s)

    def check_timeout(self, *, wall_time_s: Optional[float] = None, sim_time_s: float = 0.0) -> bool:
        if self.is_terminal or self.started_wall_s is None:
            return False
        now = time.monotonic() if wall_time_s is None else float(wall_time_s)
        if now - self.started_wall_s > self.timeout_s:
            self.abort("mission_timeout", sim_time_s=sim_time_s)
            return True
        return False

    def summary(self) -> dict:
        return {
            "phase": self.phase.value,
            "abort_reason": self.abort_reason,
            "snapshot_version": self.snapshot_version,
            "targets_total": len(self.targets),
            "targets_arrived": sum(1 for t in self.targets if t.status == "ARRIVED"),
            "transitions": [
                {
                    "from": tr.from_phase.value,
                    "to": tr.to_phase.value,
                    "reason": tr.reason,
                    "sim_time_s": tr.sim_time_s,
                }
                for tr in self.history
            ],
        }
