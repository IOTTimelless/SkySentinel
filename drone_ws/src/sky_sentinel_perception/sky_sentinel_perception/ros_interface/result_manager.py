"""Artifact persistence and ROS 2 message/marker builders for perception results."""
import json
import math
from pathlib import Path
from typing import Optional

from builtin_interfaces.msg import Time as TimeMsg
import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
from sky_sentinel_msgs.msg import DeviceDetection, ImageQuality, PerceptionResult
from visualization_msgs.msg import Marker, MarkerArray


def _sec_to_time_msg(sec_float: float) -> TimeMsg:
    msg = TimeMsg()
    if sec_float > 0.0 and math.isfinite(sec_float):
        secs = int(sec_float)
        msg.sec = secs
        msg.nanosec = int(round((sec_float - secs) * 1e9))
    return msg


class PerceptionResultManager:
    """Saves raw/annotated evidence images + JSON records and builds ROS 2 outputs."""

    def __init__(self, default_output_dir: str) -> None:
        self.default_output_dir = Path(default_output_dir)
        self._marker_seq = 0

    def save_artifacts(
        self,
        raw_bgr: np.ndarray,
        output,
        output_dir: str = '',
    ) -> tuple[str, str]:
        target_dir = Path(output_dir) if output_dir else self.default_output_dir
        target_dir.mkdir(parents=True, exist_ok=True)
        stem = f'{output.inspection_id}_{output.device_id or output.device_type}'
        raw_path = target_dir / f'{stem}_raw.jpg'
        ann_path = target_dir / f'{stem}_annotated.jpg'
        json_path = target_dir / f'{stem}_result.json'

        cv2.imwrite(str(raw_path), raw_bgr)
        if output.annotated_bgr is not None:
            cv2.imwrite(str(ann_path), output.annotated_bgr)
        output.image_path = str(raw_path)
        output.annotated_image_path = str(ann_path)

        payload = {
            'inspection_id': output.inspection_id,
            'device_id': output.device_id,
            'device_type': output.device_type,
            'detection_status': output.detection_status,
            'device_state': output.device_state,
            'anomaly_type': output.anomaly_type,
            'diagnostic_status': output.diagnostic_status,
            'confidence': output.confidence,
            'estimated_reading': None if math.isnan(output.estimated_reading) else output.estimated_reading,
            'image_timestamp_sec': output.image_timestamp_sec,
            'image_path': output.image_path,
            'annotated_image_path': output.annotated_image_path,
            'inference_time_ms': output.inference_time_ms,
            'model_name': output.model_name,
            'model_version': output.model_version,
            'quality': {
                'status': output.quality.status,
                'acceptable': output.quality.acceptable,
                'sharpness': output.quality.sharpness,
                'mean_brightness': output.quality.mean_brightness,
                'underexposed_ratio': output.quality.underexposed_ratio,
                'overexposed_ratio': output.quality.overexposed_ratio,
                'occlusion_ratio': output.quality.occlusion_ratio,
                'reason': output.quality.reason,
            },
            'detections': [
                {
                    'device_type': d.device_type,
                    'confidence': d.confidence,
                    'bbox': list(d.bbox),
                    'evidence': d.evidence,
                }
                for d in output.detections
            ],
            'diagnostic_message': output.diagnostic_message,
        }
        json_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding='utf-8')
        return str(raw_path), str(ann_path)

    def to_ros_msg(
        self,
        output,
        frame_id: str,
        stamp_msg: Optional[TimeMsg] = None,
        mission_id: str = '',
    ) -> PerceptionResult:
        msg = PerceptionResult()
        msg.header.frame_id = frame_id
        msg.header.stamp = stamp_msg or _sec_to_time_msg(output.image_timestamp_sec)
        msg.inspection_id = output.inspection_id
        msg.mission_id = str(mission_id or '')
        msg.device_id = output.device_id
        msg.device_type = output.device_type
        msg.detection_status = output.detection_status
        msg.device_state = output.device_state
        msg.anomaly_type = output.anomaly_type
        msg.diagnostic_status = output.diagnostic_status
        msg.confidence = float(output.confidence)
        msg.estimated_reading = float(output.estimated_reading)
        msg.image_timestamp = _sec_to_time_msg(output.image_timestamp_sec)
        msg.image_path = output.image_path
        msg.annotated_image_path = output.annotated_image_path
        msg.diagnostic_message = output.diagnostic_message
        msg.inference_time_ms = float(output.inference_time_ms)
        msg.model_name = output.model_name
        msg.model_version = output.model_version

        q = ImageQuality()
        q.status = output.quality.status
        q.acceptable = bool(output.quality.acceptable)
        q.sharpness = float(output.quality.sharpness)
        q.mean_brightness = float(output.quality.mean_brightness)
        q.underexposed_ratio = float(output.quality.underexposed_ratio)
        q.overexposed_ratio = float(output.quality.overexposed_ratio)
        q.occlusion_ratio = float(output.quality.occlusion_ratio)
        q.width = int(output.quality.width)
        q.height = int(output.quality.height)
        q.reason = output.quality.reason
        msg.quality = q

        for det in output.detections:
            d_msg = DeviceDetection()
            d_msg.device_type = det.device_type
            d_msg.confidence = float(det.confidence)
            d_msg.bbox_x, d_msg.bbox_y, d_msg.bbox_w, d_msg.bbox_h = [int(v) for v in det.bbox]
            d_msg.evidence = det.evidence
            msg.detections.append(d_msg)
        return msg

    def to_rviz_markers(self, output, camera_pose_world: Optional[PoseStamped]) -> MarkerArray:
        arr = MarkerArray()
        if camera_pose_world is None:
            return arr
        self._marker_seq += 1
        m = Marker()
        m.header = camera_pose_world.header
        if not m.header.frame_id:
            m.header.frame_id = 'world'
        m.ns = 'sky_sentinel_perception'
        m.id = self._marker_seq
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose = camera_pose_world.pose
        m.pose.position.z += 0.45
        m.scale.z = 0.28
        if output.diagnostic_status == 'ANOMALY_SUSPECTED':
            m.color.r, m.color.g, m.color.b, m.color.a = 0.98, 0.15, 0.10, 1.0
        elif output.diagnostic_status == 'NORMAL':
            m.color.r, m.color.g, m.color.b, m.color.a = 0.10, 0.90, 0.35, 1.0
        else:
            m.color.r, m.color.g, m.color.b, m.color.a = 0.98, 0.65, 0.05, 1.0
        label = output.device_id or output.device_type
        m.text = f'{label}: {output.diagnostic_status} ({output.anomaly_type}, {output.confidence:.2f})'
        arr.markers.append(m)
        return arr
