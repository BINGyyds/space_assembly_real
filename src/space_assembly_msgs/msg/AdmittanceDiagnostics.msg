std_msgs/Header header

uint8 MODE_SIMPLIFIED=0
uint8 MODE_COMMUTATIVE=1

uint8 STATE_HOLD=0
uint8 STATE_TRACKING=1
uint8 STATE_WRENCH_DEGRADED=2
uint8 STATE_WRENCH_FROZEN=3
uint8 STATE_HARD_FAULT=4

uint8 mode
uint8 state
bool active_reference
bool wrench_fresh
float64 wrench_age
float64 trajectory_elapsed_time

geometry_msgs/Pose nominal_pose
geometry_msgs/Pose admitted_pose
geometry_msgs/Pose actual_pose

float64[6] wrench_desired_frame
float64[6] processed_wrench
float64[6] lambda
float64[6] lambda_dot
float64[6] lambda_ddot
float64[6] ik_pose_error

float64 minimum_singular_value
float64 ik_damping
float64 task_scale

float64[7] q_reference
float64[7] q_measured
float64[7] qdot_command

bool wrench_saturated
bool admittance_position_saturated
bool admittance_velocity_saturated
bool joint_reference_saturated
bool tracking_error_limited
bool period_frozen
uint64 period_overrun_count
uint64 algorithm_failure_count
