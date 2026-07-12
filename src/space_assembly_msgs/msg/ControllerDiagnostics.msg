std_msgs/Header header

uint8 CONTROLLER_TYPE_CLASSICAL_IMPEDANCE=0
uint8 CONTROLLER_TYPE_SE3_IMPEDANCE=1

uint8 COMPLIANCE_FRAME_BASE=0
uint8 COMPLIANCE_FRAME_TOOL=1

uint8 ERROR_FRAME_BASE=0
uint8 ERROR_FRAME_CURRENT_TCP=1

uint8 CONTROL_FRAME_SOURCE_CODE_DEFAULT=0
uint8 CONTROL_FRAME_SOURCE_CANONICAL=1
uint8 CONTROL_FRAME_SOURCE_LEGACY=2
uint8 CONTROL_FRAME_SOURCE_EXPLICIT_SCALAR=3

uint8 controller_type
uint8 compliance_frame
uint8 error_frame
uint8 control_frame_source
string controller_profile_name

float64[6] desired_body_twist
float64[6] current_body_twist
float64[7] task_torque
float64[7] nullspace_torque
float64[7] coriolis_torque
float64[7] pre_limit_torque
float64[7] commanded_torque
float64[6] jacobian_dot_q_dot
float64 trajectory_elapsed_time
