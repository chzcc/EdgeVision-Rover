string map_id
uint32 revision
string keyframe_id
# RGB capture time in the shared ROS clock domain.
builtin_interfaces/Time stamp
# Optical coordinates to map coordinates at stamp, translation in metres.
geometry_msgs/Pose camera_to_map
string calibration_id
