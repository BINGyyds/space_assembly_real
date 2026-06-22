std_msgs/Header header
string controller_name
string expected_mode
string received_mode
string active_trajectory_id
bool has_trajectory
bool mode_matches
bool has_active_point
bool hold_last_point
float64 reference_age
float64 sample_time_from_start
float64 last_point_time
float64 command_timeout
float64 max_joint_velocity
float64 max_delta_torque
float64 command_velocity_norm
float64 command_torque_norm
float64[7] desired_joint_velocity
float64[7] commanded_joint_torque
float64[7] measured_joint_velocity
float64[7] measured_joint_torque_external
bool has_reference_pose
geometry_msgs/Pose reference_pose
bool has_measured_pose
geometry_msgs/Pose measured_pose
bool has_pose_error
float64[3] position_error
float64[3] orientation_error_axis_angle
float64 position_error_norm
float64 orientation_error_norm
bool has_contact_wrench
float64[6] contact_wrench
bool has_raw_eef_force
float64[6] raw_eef_force
bool has_contact_alpha
float64 contact_alpha

# HQP debug summary. These fields are only meaningful when
# has_hqp_solver_state=true, which typically means the active controller
# is HqpController and an HQP solve path was attempted.
bool has_hqp_solver_state
bool hqp_solver_available
int32 hqp_solve_status
string hqp_solve_status_text
bool hqp_degraded
int32 hqp_level0_qp_status
int32 hqp_level1_qp_status
string detail
