"""Typed data structures for SkySentinel visual perception (strictly GT-free)."""
from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple


@dataclass
class PerceptionConfig:
    model_name: str = 'skysentinel_cv_multi_expert'
    model_version: str = '1.0.0'
    min_image_width: int = 320
    min_image_height: int = 240
    min_sharpness_laplacian: float = 45.0
    min_mean_brightness: float = 22.0
    max_mean_brightness: float = 225.0
    max_underexposed_ratio: float = 0.65
    max_overexposed_ratio: float = 0.45
    max_occlusion_ratio: float = 0.65
    min_detection_confidence: float = 0.50
    gauge_overpressure_mpa: float = 8.0
    valve_min_orange_pixels: int = 900
    valve_leak_min_pixels: int = 25
    cabinet_indicator_min_pixels: int = 45
    cabinet_door_open_orange_min_pixels: int = 40


@dataclass
class QualityReport:
    status: str  # OK | IMAGE_QUALITY_LOW
    acceptable: bool
    sharpness: float
    mean_brightness: float
    underexposed_ratio: float
    overexposed_ratio: float
    occlusion_ratio: float
    width: int
    height: int
    reason: str = ''


@dataclass
class Detection:
    device_type: str  # valve | gauge | cabinet | unknown
    confidence: float
    bbox: Tuple[int, int, int, int]  # (x, y, w, h)
    evidence: str = ''
    aux: dict = field(default_factory=dict)


@dataclass
class StateAssessment:
    device_state: str  # NORMAL | ABNORMAL | UNKNOWN
    anomaly_type: str  # NONE | VALVE_LEAK | GAUGE_OVERPRESSURE | CABINET_DOOR_OPEN | CABINET_RED_ALARM | CABINET_DOOR_OPEN_AND_ALARM | UNKNOWN
    confidence: float
    estimated_reading: float = math.nan
    evidence: str = ''


@dataclass
class PerceptionOutput:
    inspection_id: str
    device_id: str
    device_type: str
    detection_status: str  # DETECTED | NOT_DETECTED | IMAGE_QUALITY_LOW | ANALYSIS_FAILED
    device_state: str  # NORMAL | ABNORMAL | UNKNOWN
    anomaly_type: str
    diagnostic_status: str  # NORMAL | ANOMALY_SUSPECTED | UNKNOWN | NEEDS_REINSPECTION | IMAGE_QUALITY_LOW
    confidence: float
    estimated_reading: float
    quality: QualityReport
    detections: List[Detection] = field(default_factory=list)
    diagnostic_message: str = ''
    inference_time_ms: float = 0.0
    image_timestamp_sec: float = 0.0
    image_path: str = ''
    annotated_image_path: str = ''
    model_name: str = 'skysentinel_cv_multi_expert'
    model_version: str = '1.0.0'
    annotated_bgr: Optional[object] = None
