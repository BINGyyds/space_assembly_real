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

uint8 STATE_HOLD=0
uint8 STATE_TRACKING=1
uint8 STATE_TRACKING_HOLD=2
uint8 STATE_FAULT_HOLD=3
uint8 STATE_HARD_FAULT=4

uint16 FAULT_NONE=0
uint16 FAULT_INVALID_HANDOFF=1
uint16 FAULT_INVALID_PERIOD=2
uint16 FAULT_INVALID_MODEL=3
uint16 FAULT_ROBOT_ERROR=4
uint16 FAULT_LOW_COMMAND_SUCCESS_RATE=5
uint16 FAULT_INVALID_REFERENCE=6
uint16 FAULT_ALGORITHM_FAILURE=7
uint16 FAULT_TORQUE_SAFETY_FAILURE=8
uint16 FAULT_PERSISTENT_SATURATION=9

uint8 controller_type
uint8 compliance_frame
uint8 error_frame
uint8 control_frame_source
string controller_profile_name

uint8 state
uint16 fault_code
uint64 command_generation
float64 command_age
bool absolute_torque_saturated
float64 absolute_saturation_duration
float64 rate_saturation_duration
float64 control_period
uint64 deadline_overrun_count
float64 command_success_rate
bool stop_requested
bool hard_fault

bool active_reference
string detail
float64[6] error
float64[6] error_dot
# Sampled desired-tool feedforward command; not a measured FT wrench.
float64[6] feedforward_wrench_desired_tool
float64[7] commanded_torque
float64[7] measured_external_torque
bool torque_rate_saturated
