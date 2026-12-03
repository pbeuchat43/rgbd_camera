# One SDK grab matched to the original UVC pair. ROS header projects SDK IMAGE.
uint16 schema_version 1
std_msgs/Header header
rgbd_camera_interfaces/CaptureReference capture
string calibration_id
string mode
int64 sdk_image_ns
int64 sdk_pose_ns
string pose_state
string odometry_state
string fusion_state
# WORLD pose, in SDK IMAGE axes, position in metres. Check detailed visual support separately.
bool pose_valid
geometry_msgs/Pose pose
