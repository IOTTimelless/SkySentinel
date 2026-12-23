"""Shared camera encoding, locked MP4 recording, and inspection archival helpers."""
from __future__ import annotations

import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

if __package__:
    from .control_policy import ControlRejection
else:
    from control_policy import ControlRejection


def decode_camera_bgr(raw: bytes, meta: Mapping[str, Any], cv2_mod: Any, np_mod: Any) -> Any:
    """Decode a raw rgb8/bgr8 image buffer into an OpenCV BGR array."""
    height = int(meta['height'])
    width = int(meta['width'])
    step = int(meta['step'])
    arr = np_mod.frombuffer(raw, dtype=np_mod.uint8).reshape((height, step))[:, :width * 3]
    bgr = arr.reshape((height, width, 3))
    if str(meta.get('encoding', '')).lower() == 'rgb8':
        bgr = cv2_mod.cvtColor(bgr, cv2_mod.COLOR_RGB2BGR)
    return bgr


def encode_camera_jpeg(
    raw: Optional[bytes],
    meta: Mapping[str, Any],
    source: Optional[Mapping[str, Any]],
    cv2_mod: Any,
    np_mod: Any,
    *,
    max_age_s: float = 2.0,
    quality: int = 92,
) -> bytes:
    """Validate camera freshness and encode the latest frame as JPEG bytes."""
    if not raw or not source or time.monotonic() - float(source['received_monotonic']) >= max_age_s:
        raise ControlRejection('camera frame is missing or stale')
    if cv2_mod is None or np_mod is None:
        raise ControlRejection('opencv is unavailable in Gateway runtime')
    try:
        bgr = decode_camera_bgr(raw, meta, cv2_mod, np_mod)
        ok, encoded = cv2_mod.imencode('.jpg', bgr, [int(cv2_mod.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise ValueError('jpeg_encode_failed')
        return bytes(encoded)
    except (ValueError, TypeError) as exc:
        raise ControlRejection(f'camera frame cannot be encoded: {exc}') from exc


class MediaRecorder:
    """Thread-safe background MP4 recorder with explicit start/stop locking."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._recording: Optional[dict[str, Any]] = None

    @property
    def is_active(self) -> bool:
        with self._lock:
            return self._recording is not None

    def start(
        self,
        *,
        meta: Mapping[str, Any],
        source: Mapping[str, Any],
        output_path: Path,
        get_frame: Callable[[], tuple[Optional[bytes], dict[str, Any], dict[str, Any]]],
        cv2_mod: Any,
        np_mod: Any,
        fps: float = 10.0,
    ) -> dict[str, Any]:
        if cv2_mod is None or np_mod is None:
            raise ControlRejection('opencv is unavailable in Gateway runtime')
        if not meta.get('available') or not source:
            raise ControlRejection('camera frame is missing')
        with self._lock:
            if self._recording is not None:
                raise ControlRejection('recording is already active')
            output_path.parent.mkdir(parents=True, exist_ok=True)
            session_path = output_path.with_name(
                f"{output_path.stem}.{uuid.uuid4().hex[:8]}{output_path.suffix or '.mp4'}"
            )
            width, height = int(meta['width']), int(meta['height'])
            writer = cv2_mod.VideoWriter(
                str(session_path),
                cv2_mod.VideoWriter_fourcc(*'mp4v'),
                float(fps),
                (width, height),
            )
            if not writer.isOpened():
                raise ControlRejection('video_writer_unavailable')
            stop_event = threading.Event()

            def run() -> None:
                last_seq = -1
                try:
                    while not stop_event.is_set():
                        current, current_meta, current_source = get_frame()
                        seq = current_source.get('sequence', -1)
                        if (
                            current
                            and seq != last_seq
                            and current_meta.get('width') == width
                            and current_meta.get('height') == height
                        ):
                            try:
                                frame = decode_camera_bgr(current, current_meta, cv2_mod, np_mod)
                                writer.write(frame)
                                last_seq = seq
                            except (ValueError, TypeError):
                                pass
                        time.sleep(0.02)
                finally:
                    writer.release()

            thread = threading.Thread(target=run, daemon=True)
            self._recording = {
                'stop': stop_event,
                'thread': thread,
                'path': session_path,
                'started': time.monotonic(),
                'meta': dict(meta),
            }
            thread.start()
            return {
                'recording': True,
                'path': str(session_path),
                'started_monotonic_ns': time.monotonic_ns(),
            }

    def stop(
        self,
        *,
        archive: Any,
        mission_id: Optional[str] = None,
        on_write: Optional[Callable[[], None]] = None,
    ) -> dict[str, Any]:
        if archive is None:
            raise ControlRejection('archive store is unavailable')
        with self._lock:
            rec = self._recording
            if rec is None:
                raise ControlRejection('recording is not active')
            self._recording = None
        rec['stop'].set()
        rec['thread'].join(timeout=3.0)
        path: Path = rec['path']
        if not path.is_file() or path.stat().st_size == 0:
            raise ControlRejection('recording produced no media')
        data = path.read_bytes()
        path.unlink(missing_ok=True)
        asset = archive.add_media(
            data,
            kind='video',
            mission_id=mission_id,
            extension='.mp4',
            mime_type='video/mp4',
            duration_sec=max(0.0, time.monotonic() - rec['started']),
            width=rec['meta'].get('width'),
            height=rec['meta'].get('height'),
            metadata={'source_topic': '/drone/camera/image_raw'},
        )
        archive.add_event(
            'recording_stopped',
            {'asset_id': asset['asset_id']},
            mission_id=mission_id,
            monotonic_ns=time.monotonic_ns(),
        )
        if on_write is not None:
            on_write()
        return {'recording': False, 'asset': asset}

    def shutdown(self) -> None:
        with self._lock:
            rec = self._recording
            self._recording = None
        if rec is None:
            return
        rec['stop'].set()
        rec['thread'].join(timeout=3.0)


def inspection_status_from_result(
    detection_status: str,
    device_state: str,
    diagnostic_status: str,
) -> str:
    detected = detection_status == 'DETECTED' and diagnostic_status in ('NORMAL', 'ANOMALY_SUSPECTED')
    if device_state == 'ABNORMAL' and detected:
        return 'ANOMALY_DETECTED'
    return 'COMPLETED' if detected else 'FAILED'


def archive_inspection_bundle(
    archive: Any,
    *,
    inspection_id: str,
    mission_id: Optional[str],
    device_id: str,
    device_type: str,
    payload: Mapping[str, Any],
    frame_id: str,
    raw_asset_id: Optional[str] = None,
    raw_image_path: Optional[Path] = None,
    annotated_image_path: Optional[Path] = None,
    on_write: Optional[Callable[[], None]] = None,
) -> tuple[str, Optional[dict[str, Any]]]:
    """Persist inspection result, optional raw/annotated media, and detection row."""
    inspection_status = inspection_status_from_result(
        str(payload.get('detection_status', '')),
        str(payload.get('device_state', '')),
        str(payload.get('diagnostic_status', '')),
    )
    archive.upsert_inspection(
        inspection_id,
        mission_id=mission_id,
        device_id=device_id or 'UNASSIGNED',
        device_type=device_type or 'unknown',
        status=inspection_status,
        result=payload,
        diagnostic_status=str(payload.get('diagnostic_status', 'UNKNOWN')),
        confidence=float(payload.get('confidence', 0.0)),
    )
    asset_id = raw_asset_id
    if raw_image_path and raw_image_path.is_file():
        raw_asset = archive.add_media(
            raw_image_path.read_bytes(),
            kind='raw_image',
            mission_id=mission_id,
            inspection_id=inspection_id,
            extension=raw_image_path.suffix or '.jpg',
            mime_type='image/jpeg',
            ros_time=payload.get('image_timestamp_sec'),
            frame_id=frame_id,
        )
        asset_id = raw_asset['asset_id']
    annotated_asset: Optional[dict[str, Any]] = None
    if annotated_image_path and annotated_image_path.is_file():
        annotated_asset = archive.add_media(
            annotated_image_path.read_bytes(),
            kind='annotated_image',
            mission_id=mission_id,
            inspection_id=inspection_id,
            extension=annotated_image_path.suffix or '.jpg',
            mime_type='image/jpeg',
            ros_time=payload.get('image_timestamp_sec'),
            frame_id=frame_id,
            metadata={'source': 'sky_sentinel_perception'},
        )
    archive.add_detection(inspection_id, payload, asset_id)
    if on_write is not None:
        on_write()
    return inspection_status, annotated_asset
