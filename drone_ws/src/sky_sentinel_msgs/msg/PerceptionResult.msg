# Complete perception & anomaly diagnostic output (strictly GT-free).
std_msgs/Header header
string inspection_id
string device_id          # Optional mission-supplied target correlation ID (never used as inference input)
string device_type        # valve | gauge | cabinet | unknown
string detection_status   # DETECTED | NOT_DETECTED | IMAGE_QUALITY_LOW | ANALYSIS_FAILED
string device_state       # NORMAL | ABNORMAL | UNKNOWN
string anomaly_type       # NONE | VALVE_LEAK | GAUGE_OVERPRESSURE | CABINET_DOOR_OPEN | CABINET_RED_ALARM | CABINET_DOOR_OPEN_AND_ALARM | UNKNOWN
string diagnostic_status  # NORMAL | ANOMALY_SUSPECTED | UNKNOWN | NEEDS_REINSPECTION | IMAGE_QUALITY_LOW
float32 confidence
float32 estimated_reading # Optional numeric reading (e.g., gauge MPa; NaN if N/A)
builtin_interfaces/Time image_timestamp
string image_path
string annotated_image_path
ImageQuality quality
DeviceDetection[] detections
string diagnostic_message
float32 inference_time_ms
string model_name
string model_version
string mission_id         # Optional correlation ID echoed from InspectDevice request (never used as inference input)
