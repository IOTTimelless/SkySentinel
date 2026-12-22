"""Typed domain models for SkySentinel M5 autonomous industrial inspection missions."""
from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Any, Dict, List, Optional, Tuple


class DeviceLifecycleState(str, Enum):
    PENDING = 'PENDING'
    NAVIGATING = 'NAVIGATING'
    ARRIVED = 'ARRIVED'
    ALIGNING = 'ALIGNING'
    CAPTURING = 'CAPTURING'
    PERCEIVING = 'PERCEIVING'
    EVALUATING = 'EVALUATING'
    COMPLETED = 'COMPLETED'
    NAVIGATION_FAILED = 'NAVIGATION_FAILED'
    ALIGNMENT_FAILED = 'ALIGNMENT_FAILED'
    CAPTURE_FAILED = 'CAPTURE_FAILED'
    IMAGE_QUALITY_FAILED = 'IMAGE_QUALITY_FAILED'
    PERCEPTION_FAILED = 'PERCEPTION_FAILED'
    ANOMALY_DETECTED = 'ANOMALY_DETECTED'
    RETRYING = 'RETRYING'
    SKIPPED = 'SKIPPED'
    ABORTED = 'ABORTED'


TERMINAL_DEVICE_STATES = {
    DeviceLifecycleState.COMPLETED,
    DeviceLifecycleState.ANOMALY_DETECTED,
    DeviceLifecycleState.SKIPPED,
    DeviceLifecycleState.ABORTED,
    DeviceLifecycleState.NAVIGATION_FAILED,
    DeviceLifecycleState.PERCEPTION_FAILED,
}


@dataclass
class InspectionTargetSpec:
    device_id: str
    device_type: str
    world_position: Tuple[float, float, float]
    observation_pose: Tuple[float, float, float, float]  # (x, y, z, yaw_rad)
    priority: int = 1
    inspection_requirements: str = 'standard_visual_check'
    timeout_sec: float = 45.0
    retry_limit: int = 2
    waypoints_to_target: List[Tuple[float, float, float]] = field(default_factory=list)
    initial_yaw_offset_rad: float = 0.0  # Optional deliberate misalignment for alignment testing


@dataclass
class PerceptionSnapshot:
    success: bool
    inspection_id: str = ''
    device_type: str = 'unknown'
    detection_status: str = 'ANALYSIS_FAILED'
    device_state: str = 'UNKNOWN'
    anomaly_type: str = 'UNKNOWN'
    diagnostic_status: str = 'UNKNOWN'
    confidence: float = 0.0
    estimated_reading: float = math.nan
    quality_acceptable: bool = False
    quality_reason: str = ''
    image_timestamp_sec: float = 0.0
    image_path: str = ''
    annotated_image_path: str = ''
    diagnostic_message: str = ''
    inference_time_ms: float = 0.0


@dataclass
class DeviceInspectionOutcome:
    device_id: str
    device_type: str
    lifecycle_state: DeviceLifecycleState
    observation_pose: Tuple[float, float, float, float]
    inspection_id: str = ''
    detection_status: str = 'NOT_RUN'
    detected_device_type: str = 'unknown'
    device_state: str = 'UNKNOWN'
    anomaly_type: str = 'UNKNOWN'
    diagnostic_status: str = 'UNKNOWN'
    confidence: float = 0.0
    estimated_reading: Optional[float] = None
    image_timestamp_sec: float = 0.0
    image_path: str = ''
    annotated_image_path: str = ''
    retry_count: int = 0
    failure_reason: str = ''
    duration_sec: float = 0.0
    state_history: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return {
            'device_id': self.device_id,
            'device_type': self.device_type,
            'lifecycle_state': self.lifecycle_state.value,
            'observation_pose': list(self.observation_pose),
            'inspection_id': self.inspection_id,
            'detection_status': self.detection_status,
            'detected_device_type': self.detected_device_type,
            'device_state': self.device_state,
            'anomaly_type': self.anomaly_type,
            'diagnostic_status': self.diagnostic_status,
            'confidence': round(float(self.confidence), 3),
            'estimated_reading': self.estimated_reading,
            'image_timestamp_sec': round(float(self.image_timestamp_sec), 3),
            'image_path': self.image_path,
            'annotated_image_path': self.annotated_image_path,
            'retry_count': self.retry_count,
            'failure_reason': self.failure_reason,
            'duration_sec': round(float(self.duration_sec), 2),
            'state_history': list(self.state_history),
        }


@dataclass
class InspectionMissionReport:
    mission_id: str
    mission_state: str
    mission_start_time: float
    mission_end_time: float
    home_pose: Tuple[float, float, float, float]
    returned_home: bool
    records: List[DeviceInspectionOutcome] = field(default_factory=list)
    events: List[Dict[str, Any]] = field(default_factory=list)
    navigation_only: bool = False

    @property
    def total_devices(self) -> int:
        return len(self.records)

    @property
    def completed_devices(self) -> int:
        return sum(
            1 for r in self.records
            if r.lifecycle_state in (DeviceLifecycleState.COMPLETED, DeviceLifecycleState.ANOMALY_DETECTED)
        )

    @property
    def abnormal_devices(self) -> int:
        return sum(1 for r in self.records if r.lifecycle_state == DeviceLifecycleState.ANOMALY_DETECTED)

    @property
    def skipped_devices(self) -> int:
        return sum(1 for r in self.records if r.lifecycle_state == DeviceLifecycleState.SKIPPED)

    @property
    def failed_devices(self) -> int:
        return sum(
            1 for r in self.records
            if r.lifecycle_state in (
                DeviceLifecycleState.NAVIGATION_FAILED,
                DeviceLifecycleState.ALIGNMENT_FAILED,
                DeviceLifecycleState.CAPTURE_FAILED,
                DeviceLifecycleState.IMAGE_QUALITY_FAILED,
                DeviceLifecycleState.PERCEPTION_FAILED,
                DeviceLifecycleState.ABORTED,
            )
        )

    @property
    def inspection_duration(self) -> float:
        return max(0.0, self.mission_end_time - self.mission_start_time)

    def to_dict(self) -> Dict[str, Any]:
        return {
            'mission_id': self.mission_id,
            'mission_state': self.mission_state,
            'mission_start_time': round(self.mission_start_time, 3),
            'mission_end_time': round(self.mission_end_time, 3),
            'inspection_duration_sec': round(self.inspection_duration, 2),
            'home_pose': list(self.home_pose),
            'returned_home': self.returned_home,
            'navigation_only': self.navigation_only,
            'arrived_devices': sum('ARRIVED' in r.state_history for r in self.records),
            'total_devices': self.total_devices,
            'completed_devices': self.completed_devices,
            'abnormal_devices': self.abnormal_devices,
            'failed_devices': self.failed_devices,
            'skipped_devices': self.skipped_devices,
            'records': [r.to_dict() for r in self.records],
            'events': list(self.events),
        }
