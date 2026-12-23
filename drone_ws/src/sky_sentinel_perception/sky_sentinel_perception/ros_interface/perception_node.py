"""Formal ROS 2 perception node for SkySentinel industrial equipment inspection."""
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from sky_sentinel_msgs.msg import PerceptionResult
from sky_sentinel_msgs.srv import InspectDevice
from visualization_msgs.msg import MarkerArray

from sky_sentinel_perception.ros_interface.camera_adapter import CameraAdapter
from sky_sentinel_perception.core.models import PerceptionConfig
from sky_sentinel_perception.application.pipeline import PerceptionPipeline
from sky_sentinel_perception.ros_interface.result_manager import PerceptionResultManager


class SkySentinelPerceptionNode(Node):
    """Provides /sky_sentinel/perception/inspect_device and publishes typed results & RViz visuals."""

    def __init__(self) -> None:
        super().__init__('sky_sentinel_perception_node')

        self.declare_parameter('image_topic', '/drone/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/drone/camera/camera_info')
        self.declare_parameter('capture_service', '/camera/capture')
        self.declare_parameter('use_underlay_capture_service', False)
        self.declare_parameter('max_frame_age_sec', 2.0)
        self.declare_parameter('default_output_dir', 'logs/perception_artifacts')
        self.declare_parameter('publish_annotated_image', True)
        self.declare_parameter('publish_markers', True)
        self.declare_parameter('model_name', 'skysentinel_cv_multi_expert')
        self.declare_parameter('model_version', '1.0.0')

        self.declare_parameter('min_image_width', 320)
        self.declare_parameter('min_image_height', 240)
        self.declare_parameter('min_sharpness_laplacian', 45.0)
        self.declare_parameter('min_mean_brightness', 22.0)
        self.declare_parameter('max_mean_brightness', 225.0)
        self.declare_parameter('max_underexposed_ratio', 0.65)
        self.declare_parameter('max_overexposed_ratio', 0.45)
        self.declare_parameter('max_occlusion_ratio', 0.65)
        self.declare_parameter('min_detection_confidence', 0.50)
        self.declare_parameter('gauge_overpressure_mpa', 8.0)
        self.declare_parameter('valve_min_orange_pixels', 900)
        self.declare_parameter('valve_leak_min_pixels', 25)
        self.declare_parameter('cabinet_indicator_min_pixels', 45)
        self.declare_parameter('cabinet_door_open_orange_min_pixels', 40)

        cfg = PerceptionConfig(
            model_name=str(self.get_parameter('model_name').value),
            model_version=str(self.get_parameter('model_version').value),
            min_image_width=int(self.get_parameter('min_image_width').value),
            min_image_height=int(self.get_parameter('min_image_height').value),
            min_sharpness_laplacian=float(self.get_parameter('min_sharpness_laplacian').value),
            min_mean_brightness=float(self.get_parameter('min_mean_brightness').value),
            max_mean_brightness=float(self.get_parameter('max_mean_brightness').value),
            max_underexposed_ratio=float(self.get_parameter('max_underexposed_ratio').value),
            max_overexposed_ratio=float(self.get_parameter('max_overexposed_ratio').value),
            max_occlusion_ratio=float(self.get_parameter('max_occlusion_ratio').value),
            min_detection_confidence=float(self.get_parameter('min_detection_confidence').value),
            gauge_overpressure_mpa=float(self.get_parameter('gauge_overpressure_mpa').value),
            valve_min_orange_pixels=int(self.get_parameter('valve_min_orange_pixels').value),
            valve_leak_min_pixels=int(self.get_parameter('valve_leak_min_pixels').value),
            cabinet_indicator_min_pixels=int(self.get_parameter('cabinet_indicator_min_pixels').value),
            cabinet_door_open_orange_min_pixels=int(self.get_parameter('cabinet_door_open_orange_min_pixels').value),
        )

        self.camera = CameraAdapter(
            node=self,
            image_topic=str(self.get_parameter('image_topic').value),
            camera_info_topic=str(self.get_parameter('camera_info_topic').value),
            capture_service=str(self.get_parameter('capture_service').value),
            use_underlay_capture_service=bool(self.get_parameter('use_underlay_capture_service').value),
            max_frame_age_sec=float(self.get_parameter('max_frame_age_sec').value),
        )
        self.pipeline = PerceptionPipeline(cfg)
        self.results = PerceptionResultManager(str(self.get_parameter('default_output_dir').value))
        self._bridge = CvBridge()
        self._pub_annotated = bool(self.get_parameter('publish_annotated_image').value)
        self._pub_markers = bool(self.get_parameter('publish_markers').value)

        self.result_pub = self.create_publisher(PerceptionResult, '/sky_sentinel/perception/result', 10)
        self.annotated_pub = self.create_publisher(Image, '/sky_sentinel/perception/annotated_image', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sky_sentinel/perception/markers', 10)
        self.inspect_srv = self.create_service(
            InspectDevice,
            '/sky_sentinel/perception/inspect_device',
            self._handle_inspect,
        )
        self.get_logger().info(
            f'SkySentinelPerceptionNode ready: srv=/sky_sentinel/perception/inspect_device, '
            f'image_topic={self.get_parameter("image_topic").value}'
        )

    def _handle_inspect(self, request: InspectDevice.Request, response: InspectDevice.Response):
        frame, status = self.camera.get_latest_frame()
        if frame is None:
            response.success = False
            response.message = f'camera_unavailable: {status}'
            response.result.inspection_id = request.inspection_id
            response.result.mission_id = str(getattr(request, 'mission_id', '') or '')
            response.result.device_id = request.device_id
            response.result.device_type = 'unknown'
            response.result.detection_status = 'ANALYSIS_FAILED'
            response.result.device_state = 'UNKNOWN'
            response.result.anomaly_type = 'UNKNOWN'
            response.result.diagnostic_status = 'NEEDS_REINSPECTION'
            response.result.diagnostic_message = response.message
            return response

        output = self.pipeline.process(
            bgr=frame.bgr,
            inspection_id=request.inspection_id,
            device_id=request.device_id,
            image_timestamp_sec=frame.stamp_sec,
        )
        if request.save_artifacts:
            self.results.save_artifacts(frame.bgr, output, output_dir=request.output_dir)

        ros_msg = self.results.to_ros_msg(
            output,
            frame_id=frame.frame_id,
            mission_id=str(getattr(request, 'mission_id', '') or ''),
        )
        self.result_pub.publish(ros_msg)

        if self._pub_annotated and output.annotated_bgr is not None:
            try:
                img_msg = self._bridge.cv2_to_imgmsg(output.annotated_bgr, encoding='bgr8')
                img_msg.header = ros_msg.header
                self.annotated_pub.publish(img_msg)
            except Exception as exc:
                self.get_logger().warning(f'Failed to publish annotated image: {exc}')

        if self._pub_markers and request.camera_pose_world.header.frame_id:
            markers = self.results.to_rviz_markers(output, request.camera_pose_world)
            self.marker_pub.publish(markers)

        response.success = True
        response.message = output.diagnostic_message
        response.result = ros_msg
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SkySentinelPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
