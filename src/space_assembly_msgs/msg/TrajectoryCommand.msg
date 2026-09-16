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

uint8 TARGET_TYPE_ABSOLUTE=0
uint8 TARGET_TYPE_RELATIVE_TO_CURRENT_TCP=1
uint8 target_type

geometry_msgs/Pose target_pose
float64[6] relative_delta_body
space_assembly_msgs/CartesianWaypoint[] waypoints
bool hold_last_point
