# Type-safe command for the non-real-time Cartesian planner.
std_msgs/Header header
string command_id

uint8 MODE_PROFILE=0
uint8 MODE_HOLD_CURRENT_TCP=1
uint8 MODE_SINGLE_CARTESIAN=2
uint8 MODE_MULTI_CARTESIAN=3
uint8 mode

# MODE_PROFILE resolves all trajectory parameters from planner.yaml/profiles.
string profile_name

uint8 TARGET_TYPE_ABSOLUTE=0
uint8 TARGET_TYPE_RELATIVE_TO_CURRENT_TCP=1
uint8 target_type

geometry_msgs/Pose target_pose
float64[6] relative_delta_body
space_assembly_msgs/CartesianWaypoint[] waypoints
bool hold_last_point
