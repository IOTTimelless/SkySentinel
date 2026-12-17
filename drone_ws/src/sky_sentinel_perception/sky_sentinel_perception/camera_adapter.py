"""ROS 2 camera adapter reusing Gazebo camera topics and optional Underlay /camera/capture."""
from dataclasses import dataclass
from threading import Lock
import time
from typing import Optional

from cv_bridge import CvBridge
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger


@dataclass
class CameraFrame:
    bgr: np.ndarray
    stamp_sec: float
    frame_id: str
    rx_monotonic: float
    camera_info: Optional[CameraInfo] = None


class CameraAdapter:
    """Subscribes to Gazebo camera image & camera_info with freshness & timeout checks."""

    def __init__(
        self,
        node: Node,
        image_topic: str = '/drone/camera/image_raw',
        camera_info_topic: str = '/drone/camera/camera_info',
        capture_service: str = '/camera/capture',
        use_underlay_capture_service: bool = False,
        max_frame_age_sec: float = 2.0,
    ) -> None:
        self._node = node
        self._bridge = CvBridge()
        self._lock = Lock()
        self._latest_frame: Optional[CameraFrame] = None
        self._latest_info: Optional[CameraInfo] = None
        self._max_frame_age_sec = float(max_frame_age_sec)
        self._use_capture_srv = bool(use_underlay_capture_service)

        self._img_sub = node.create_subscription(Image, image_topic, self._on_image, 10)
        self._info_sub = node.create_subscription(CameraInfo, camera_info_topic, self._on_info, 10)
        self._capture_client = node.create_client(Trigger, capture_service) if self._use_capture_srv else None

    def _on_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._latest_info = msg

    def _on_image(self, msg: Image) -> None:
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self._node.get_logger().warning(f'CameraAdapter image conversion failed: {exc}')
            return
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        with self._lock:
            self._latest_frame = CameraFrame(
                bgr=bgr.copy(),
                stamp_sec=stamp_sec,
                frame_id=msg.header.frame_id or 'camera_link',
                rx_monotonic=time.monotonic(),
                camera_info=self._latest_info,
            )

    def get_latest_frame(self) -> tuple[Optional[CameraFrame], str]:
        with self._lock:
            frame = self._latest_frame
        if frame is None:
            return None, 'no_camera_frame_received'
        age = time.monotonic() - frame.rx_monotonic
        if age > self._max_frame_age_sec:
            return None, f'stale_camera_frame(age={age:.2f}s>{self._max_frame_age_sec:.2f}s)'
        return frame, 'ok'

    def trigger_underlay_snapshot(self, timeout_sec: float = 1.5) -> str:
        if not self._capture_client or not self._capture_client.service_is_ready():
            return ''
        future = self._capture_client.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if future.done() and future.result() is not None and future.result().success:
            return str(future.result().message)
        return ''
