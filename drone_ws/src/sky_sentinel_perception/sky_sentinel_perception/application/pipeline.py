"""End-to-end GT-free industrial visual perception pipeline."""
import math
import time
import uuid

import cv2
import numpy as np

from sky_sentinel_perception.core.anomaly_detector import AnomalyDiagnoser
from sky_sentinel_perception.core.equipment_detector import EquipmentDetector
from sky_sentinel_perception.core.image_quality import ImageQualityAssessor
from sky_sentinel_perception.core.models import PerceptionConfig, PerceptionOutput
from sky_sentinel_perception.core.state_recognizer import EquipmentStateRecognizer


class PerceptionPipeline:
    """Runs Quality Gate -> Equipment Detection -> State Recognition -> Anomaly Diagnosis -> Annotation."""

    def __init__(self, config: PerceptionConfig | None = None) -> None:
        self.cfg = config or PerceptionConfig()
        self.quality = ImageQualityAssessor(self.cfg)
        self.detector = EquipmentDetector(self.cfg)
        self.recognizer = EquipmentStateRecognizer(self.cfg)
        self.diagnoser = AnomalyDiagnoser()

    def process(
        self,
        bgr: np.ndarray,
        inspection_id: str = '',
        device_id: str = '',
        image_timestamp_sec: float = 0.0,
    ) -> PerceptionOutput:
        """Process a raw BGR camera frame.

        Note: `device_id` and `inspection_id` are metadata correlation tags only and are
        NEVER read by image quality, equipment detection, or state recognition.
        """
        t0 = time.perf_counter()
        insp_id = inspection_id or f'insp_{uuid.uuid4().hex[:8]}'

        q_report = self.quality.assess(bgr)
        if not q_report.acceptable:
            diag_status, diag_msg, conf = self.diagnoser.diagnose(q_report, None, None)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            annotated = self._annotate(bgr, q_report, [], diag_status, 'unknown', 'UNKNOWN', 'UNKNOWN', conf, math.nan)
            return PerceptionOutput(
                inspection_id=insp_id,
                device_id=device_id,
                device_type='unknown',
                detection_status='IMAGE_QUALITY_LOW',
                device_state='UNKNOWN',
                anomaly_type='UNKNOWN',
                diagnostic_status=diag_status,
                confidence=conf,
                estimated_reading=math.nan,
                quality=q_report,
                detections=[],
                diagnostic_message=diag_msg,
                inference_time_ms=round(elapsed_ms, 2),
                image_timestamp_sec=image_timestamp_sec,
                model_name=self.cfg.model_name,
                model_version=self.cfg.model_version,
                annotated_bgr=annotated,
            )

        detections = self.detector.detect(bgr)
        if not detections:
            diag_status, diag_msg, conf = self.diagnoser.diagnose(q_report, None, None)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            annotated = self._annotate(bgr, q_report, [], diag_status, 'unknown', 'UNKNOWN', 'UNKNOWN', conf, math.nan)
            return PerceptionOutput(
                inspection_id=insp_id,
                device_id=device_id,
                device_type='unknown',
                detection_status='NOT_DETECTED',
                device_state='UNKNOWN',
                anomaly_type='UNKNOWN',
                diagnostic_status=diag_status,
                confidence=conf,
                estimated_reading=math.nan,
                quality=q_report,
                detections=[],
                diagnostic_message=diag_msg,
                inference_time_ms=round(elapsed_ms, 2),
                image_timestamp_sec=image_timestamp_sec,
                model_name=self.cfg.model_name,
                model_version=self.cfg.model_version,
                annotated_bgr=annotated,
            )

        primary = detections[0]
        state = self.recognizer.recognize(bgr, primary)
        diag_status, diag_msg, conf = self.diagnoser.diagnose(q_report, primary, state)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        annotated = self._annotate(
            bgr,
            q_report,
            detections,
            diag_status,
            primary.device_type,
            state.device_state,
            state.anomaly_type,
            conf,
            state.estimated_reading,
        )
        return PerceptionOutput(
            inspection_id=insp_id,
            device_id=device_id,
            device_type=primary.device_type,
            detection_status='DETECTED',
            device_state=state.device_state,
            anomaly_type=state.anomaly_type,
            diagnostic_status=diag_status,
            confidence=conf,
            estimated_reading=state.estimated_reading,
            quality=q_report,
            detections=detections,
            diagnostic_message=diag_msg,
            inference_time_ms=round(elapsed_ms, 2),
            image_timestamp_sec=image_timestamp_sec,
            model_name=self.cfg.model_name,
            model_version=self.cfg.model_version,
            annotated_bgr=annotated,
        )

    @staticmethod
    def _annotate(
        bgr: np.ndarray,
        quality,
        detections,
        diag_status: str,
        device_type: str,
        device_state: str,
        anomaly_type: str,
        confidence: float,
        reading: float,
    ) -> np.ndarray:
        if bgr is None or not isinstance(bgr, np.ndarray) or bgr.ndim != 3:
            canvas = np.zeros((240, 320, 3), dtype=np.uint8)
        else:
            canvas = bgr.copy()

        color_map = {
            'NORMAL': (40, 220, 80),
            'ANOMALY_SUSPECTED': (30, 40, 245),
            'IMAGE_QUALITY_LOW': (0, 165, 255),
            'NEEDS_REINSPECTION': (0, 200, 255),
            'UNKNOWN': (200, 180, 50),
        }
        banner_color = color_map.get(diag_status, (220, 220, 220))

        for det in detections:
            x, y, w, h = det.bbox
            cv2.rectangle(canvas, (x, y), (x + w, y + h), banner_color, 3)
            tag = f'{det.device_type.upper()} {det.confidence:.2f}'
            cv2.putText(canvas, tag, (x, max(24, y - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, banner_color, 2)

        # Header HUD bar
        cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 44), (18, 24, 30), -1)
        reading_str = f' | {reading:.2f} MPa' if not math.isnan(reading) else ''
        hud = f'{diag_status} | {device_type} | {device_state} ({anomaly_type}){reading_str} | conf={confidence:.2f}'
        cv2.putText(canvas, hud, (12, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.62, banner_color, 2)
        if not quality.acceptable:
            cv2.putText(
                canvas,
                f'QUALITY REJECTED: {quality.reason}',
                (12, min(canvas.shape[0] - 16, 76)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 165, 255),
                2,
            )
        return canvas
