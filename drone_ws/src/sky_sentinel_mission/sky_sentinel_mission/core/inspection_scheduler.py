"""Multi-target inspection scheduler with priority ordering, deduplication, pause/cancel, and checkpoints."""
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from sky_sentinel_mission.core.inspection_models import (
    DeviceInspectionOutcome,
    DeviceLifecycleState,
    InspectionTargetSpec,
)


class InspectionScheduler:
    """Orders, tracks, pauses/resumes, and checkpoints multi-device inspection targets."""

    def __init__(
        self,
        mission_id: str,
        targets: List[InspectionTargetSpec],
        start_xy: Tuple[float, float] = (4.0, 14.0),
        checkpoint_path: Optional[Path] = None,
    ) -> None:
        self.mission_id = mission_id
        self.checkpoint_path = checkpoint_path
        self._paused = False
        self._cancelled = False
        self._completed_ids: set[str] = set()
        self._outcomes: Dict[str, DeviceInspectionOutcome] = {}
        self._queue: List[InspectionTargetSpec] = self._plan_order(targets, start_xy)

    @staticmethod
    def _plan_order(
        targets: List[InspectionTargetSpec],
        start_xy: Tuple[float, float],
    ) -> List[InspectionTargetSpec]:
        """Priority-first (lower number = higher priority), nearest-neighbor tie-breaking."""
        seen = set()
        unique: List[InspectionTargetSpec] = []
        for t in targets:
            if t.device_id in seen:
                continue
            seen.add(t.device_id)
            unique.append(t)

        ordered: List[InspectionTargetSpec] = []
        remaining = list(unique)
        cur_x, cur_y = start_xy
        while remaining:
            min_prio = min(t.priority for t in remaining)
            tier = [t for t in remaining if t.priority == min_prio]
            nxt = min(
                tier,
                key=lambda t: math.hypot(t.observation_pose[0] - cur_x, t.observation_pose[1] - cur_y),
            )
            ordered.append(nxt)
            remaining.remove(nxt)
            cur_x, cur_y = nxt.observation_pose[0], nxt.observation_pose[1]
        return ordered

    @property
    def paused(self) -> bool:
        return self._paused

    @property
    def cancelled(self) -> bool:
        return self._cancelled

    def pause(self) -> None:
        self._paused = True

    def resume(self) -> None:
        self._paused = False

    def cancel(self) -> None:
        self._cancelled = True

    def cancel_target(self, device_id: str, reason: str = 'target_cancelled') -> bool:
        for t in list(self._queue):
            if t.device_id == device_id and device_id not in self._completed_ids:
                self._queue.remove(t)
                self.record_outcome(
                    DeviceInspectionOutcome(
                        device_id=t.device_id,
                        device_type=t.device_type,
                        lifecycle_state=DeviceLifecycleState.SKIPPED,
                        observation_pose=t.observation_pose,
                        failure_reason=reason,
                        state_history=[DeviceLifecycleState.PENDING.value, DeviceLifecycleState.SKIPPED.value],
                    )
                )
                return True
        return False

    def next_target(self) -> Optional[InspectionTargetSpec]:
        if self._cancelled or self._paused:
            return None
        for t in self._queue:
            if t.device_id not in self._completed_ids:
                return t
        return None

    def record_outcome(self, outcome: DeviceInspectionOutcome) -> None:
        self._completed_ids.add(outcome.device_id)
        self._outcomes[outcome.device_id] = outcome
        self.save_checkpoint()

    def remaining_targets(self) -> List[InspectionTargetSpec]:
        return [t for t in self._queue if t.device_id not in self._completed_ids]

    def ordered_outcomes(self) -> List[DeviceInspectionOutcome]:
        return [self._outcomes[t.device_id] for t in self._queue if t.device_id in self._outcomes]

    def save_checkpoint(self) -> None:
        if self.checkpoint_path is None:
            return
        self.checkpoint_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'mission_id': self.mission_id,
            'completed_ids': sorted(self._completed_ids),
            'outcomes': {k: v.to_dict() for k, v in self._outcomes.items()},
        }
        tmp = self.checkpoint_path.with_suffix('.tmp')
        tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding='utf-8')
        tmp.replace(self.checkpoint_path)

    def load_checkpoint(self) -> int:
        """Restore previously completed targets after an unexpected interruption."""
        if self.checkpoint_path is None or not self.checkpoint_path.is_file():
            return 0
        data = json.loads(self.checkpoint_path.read_text(encoding='utf-8'))
        if data.get('mission_id') != self.mission_id:
            return 0
        restored = 0
        for dev_id, raw in data.get('outcomes', {}).items():
            if dev_id in self._completed_ids:
                continue
            outcome = DeviceInspectionOutcome(
                device_id=raw['device_id'],
                device_type=raw['device_type'],
                lifecycle_state=DeviceLifecycleState(raw['lifecycle_state']),
                observation_pose=tuple(raw['observation_pose']),
                inspection_id=raw.get('inspection_id', ''),
                detection_status=raw.get('detection_status', 'NOT_RUN'),
                detected_device_type=raw.get('detected_device_type', 'unknown'),
                device_state=raw.get('device_state', 'UNKNOWN'),
                anomaly_type=raw.get('anomaly_type', 'UNKNOWN'),
                diagnostic_status=raw.get('diagnostic_status', 'UNKNOWN'),
                confidence=float(raw.get('confidence', 0.0)),
                estimated_reading=raw.get('estimated_reading'),
                image_timestamp_sec=float(raw.get('image_timestamp_sec', 0.0)),
                image_path=raw.get('image_path', ''),
                annotated_image_path=raw.get('annotated_image_path', ''),
                retry_count=int(raw.get('retry_count', 0)),
                failure_reason=raw.get('failure_reason', ''),
                duration_sec=float(raw.get('duration_sec', 0.0)),
                state_history=list(raw.get('state_history', [])),
            )
            self._completed_ids.add(dev_id)
            self._outcomes[dev_id] = outcome
            restored += 1
        return restored
