"""Safety and freshness gates for the GCS-2 control surface."""
from dataclasses import dataclass
import math


class ControlRejection(ValueError):
    pass


@dataclass(frozen=True)
class CommandDecision:
    command: str


class ControlPolicy:
    SAFE_COMMANDS = {"TAKEOFF", "HOVER", "PAUSE", "RESUME", "CANCEL_PATH", "LAND", "ABORT"}
    MAX_WAYPOINTS = 512

    def __init__(self, mode: str = "SITL_CONTROL", status_timeout_s: float = 2.0):
        self.mode = str(mode).upper()
        self.status_timeout_s = float(status_timeout_s)
        self._last_revision = -1

    def _status_ok(self, status):
        return bool(status and status.get("online") and float(status.get("age_s", math.inf)) < self.status_timeout_s)

    def validate_command(self, command: str, status) -> CommandDecision:
        cmd = str(command or "").strip().upper()
        if self.mode != "SITL_CONTROL":
            raise ControlRejection("control is disabled unless gateway mode is SITL_CONTROL")
        if cmd not in self.SAFE_COMMANDS:
            raise ControlRejection(f"unsupported motion command: {cmd or '<empty>'}")
        if not self._status_ok(status):
            raise ControlRejection("motion status is missing or stale")
        return CommandDecision(cmd)

    def validate_path(self, payload: dict) -> int:
        if self.mode != "SITL_CONTROL":
            raise ControlRejection("path execution is disabled unless gateway mode is SITL_CONTROL")
        revision = int(payload.get("path_revision", -1))
        waypoints = payload.get("waypoints")
        if revision <= self._last_revision:
            raise ControlRejection("path revision is stale or duplicated")
        if not isinstance(waypoints, list) or not (1 <= len(waypoints) <= self.MAX_WAYPOINTS):
            count = len(waypoints) if isinstance(waypoints, list) else 0
            raise ControlRejection(f"planned path has {count} points, max {self.MAX_WAYPOINTS}")
        for point in waypoints:
            if not isinstance(point, dict) or not all(math.isfinite(float(point.get(k))) for k in ("x", "y", "z")):
                raise ControlRejection("each waypoint requires finite x, y and z")
        return revision

    def accept_revision(self, revision: int) -> None:
        self._last_revision = max(self._last_revision, int(revision))
