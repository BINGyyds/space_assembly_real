std_msgs/Header header

uint8 STATE_WAITING_READY=0
uint8 STATE_CHECKING_HOME=1
uint8 STATE_CAPTURING_OBSERVATION=2
uint8 STATE_EXECUTING=3
uint8 STATE_STABILIZING=4
uint8 STATE_SUCCESS=5
uint8 STATE_FAILED=6
uint8 STATE_ABORTED=7

string trial_id
string bias_id
uint32 repeat_index
uint8 state
bool terminal
bool success
string failure_reason

float64 elapsed_time
float64 axial_error
float64 force_norm
float64 peak_force_norm
float64 stable_elapsed_time
float64 home_camera_target_distance

geometry_msgs/Vector3 bias_translation_camera
geometry_msgs/Vector3 bias_rpy_camera_deg
geometry_msgs/Pose true_target_pose
geometry_msgs/Pose estimated_target_pose
