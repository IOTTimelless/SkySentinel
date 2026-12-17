# Mission-level inspection summary.
std_msgs/Header header
string mission_id
string mission_state      # IDLE|EXPLORING|MAP_HANDOVER|NAVIGATING|INSPECTING|RETURNING|COMPLETED|ABORTED
float64 mission_start_time
float64 mission_end_time
uint32 total_devices
uint32 completed_devices
uint32 abnormal_devices
uint32 failed_devices
uint32 skipped_devices
float64 inspection_duration
string report_json_path
string report_markdown_path
DeviceInspectionRecord[] records
