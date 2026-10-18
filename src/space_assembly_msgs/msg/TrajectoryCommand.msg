# 非实时笛卡尔规划器使用的类型安全命令。
std_msgs/Header header
string command_id

uint8 MODE_PROFILE=0
uint8 MODE_SINGLE_CARTESIAN=2
uint8 MODE_MULTI_CARTESIAN=3
uint8 mode

# MODE_PROFILE 从 experiment.yaml 的命名轨迹配置解析全部参数。
string profile_name
# benchmark/在线探索的偏差集合与集合内编号；空字符串使用配置默认值。
string bias_set
string bias_id
# Camera translation and XYZ RPY multiplier; zero means nominal for default messages.
float64 camera_bias_scale
# spiral_exploration profile 的 episode 覆盖值；0 表示使用 profile 配置。
uint32 spiral_episode_count
# 分段发送时的全局 episode 起始索引；仅在 spiral_episode_count > 0 时使用。
uint32 spiral_episode_start_index
# 显式探索参数（辅助接口，与仿真 collector 的三项随机量相同）：为 true 时本命令只含
# spiral_episode_start_index 这一段，螺旋相位、三轴转角相位和半径缩放取下列值，
# spiral_sequence_size 代替 profile 的 episodes 作为整段序列长度。
bool spiral_explicit
uint32 spiral_sequence_size
float64 spiral_phase
float64[3] spiral_rotation_phase
float64 spiral_radius_scale

uint8 TARGET_TYPE_ABSOLUTE=0
uint8 TARGET_TYPE_RELATIVE_TO_CURRENT_TCP=1
uint8 target_type

geometry_msgs/Pose target_pose
float64[6] relative_delta_body
space_assembly_msgs/CartesianWaypoint[] waypoints
bool hold_last_point
