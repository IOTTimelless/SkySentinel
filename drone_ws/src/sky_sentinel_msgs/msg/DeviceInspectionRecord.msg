# Per-device inspection execution record.
string device_id
string device_type
string lifecycle_state    # PENDING|NAVIGATING|ARRIVED|ALIGNING|CAPTURING|PERCEIVING|EVALUATING|COMPLETED|SKIPPED|ABORTED|...
geometry_msgs/Pose observation_pose
PerceptionResult perception
int32 retry_count
string failure_reason
float64 duration_sec
