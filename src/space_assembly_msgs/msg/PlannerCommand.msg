# Planner 启动一次轨迹规划的命令。
#
# target_type:
# - TARGET_TYPE_ABSOLUTE: target_pose 表达在 header.frame_id 下。
# - TARGET_TYPE_RELATIVE_TO_CURRENT_TCP: relative_delta_body 表达在当前 attachment body frame 下。
# - TARGET_TYPE_HOLD_CURRENT_TCP: 忽略目标字段，保持当前 attachment 位姿。
std_msgs/Header header
string command_id
string planner_id
string task_id

uint8 TARGET_TYPE_ABSOLUTE=0
uint8 TARGET_TYPE_RELATIVE_TO_CURRENT_TCP=1
uint8 TARGET_TYPE_HOLD_CURRENT_TCP=2
uint8 target_type

geometry_msgs/Pose target_pose
float64[6] relative_delta_body
bool hold_position
string preferred_controller
string options_yaml
string detail
