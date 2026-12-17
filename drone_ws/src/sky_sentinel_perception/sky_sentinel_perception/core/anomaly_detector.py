"""Business-layer anomaly diagnosis separated from raw visual detection."""
from typing import Tuple

from sky_sentinel_perception.core.models import Detection, QualityReport, StateAssessment


class AnomalyDiagnoser:
    """Maps image quality, visual detection, and state assessment to diagnostic status.

    Explicitly separates visual anomaly cues from confirmed physical equipment faults.
    """

    def diagnose(
        self,
        quality: QualityReport,
        detection: Detection | None,
        state: StateAssessment | None,
    ) -> Tuple[str, str, float]:
        if not quality.acceptable:
            return (
                'IMAGE_QUALITY_LOW',
                f'Image rejected by quality gate: {quality.reason}. Re-capture required.',
                0.0,
            )
        if detection is None:
            return (
                'UNKNOWN',
                'No supported industrial equipment reliably detected in frame.',
                0.0,
            )
        if state is None or state.device_state == 'UNKNOWN':
            return (
                'NEEDS_REINSPECTION',
                f'Detected {detection.device_type} ({detection.confidence:.2f}) but state indeterminate: '
                f'{state.evidence if state else "no_state"}.',
                round(detection.confidence * 0.5, 3),
            )
        combined_conf = round(min(detection.confidence, state.confidence), 3)
        if state.device_state == 'ABNORMAL':
            if combined_conf < 0.60:
                return (
                    'NEEDS_REINSPECTION',
                    f'Low-confidence visual anomaly ({state.anomaly_type}, conf={combined_conf:.2f}); '
                    f're-inspection recommended ({state.evidence}).',
                    combined_conf,
                )
            return (
                'ANOMALY_SUSPECTED',
                f'Visual anomaly cue detected on {detection.device_type}: {state.anomaly_type} '
                f'(evidence: {state.evidence}; requires engineering verification).',
                combined_conf,
            )
        return (
            'NORMAL',
            f'{detection.device_type} appears normal ({state.evidence}).',
            combined_conf,
        )
