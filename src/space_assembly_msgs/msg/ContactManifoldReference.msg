# 接触流形任务状态与配准诊断；proposed模式还连续发布attachment参考。
# header.frame_id 是机器人 base frame；active时reference_pose表示 ^B_A_r T。
std_msgs/Header header

# proposed、paper_6s、paper_8s、paper_10s或paper_20s。
string method
# 每次由探索切换到 wrench 引导时递增。控制器据此只清零一次导纳状态。
uint32 generation
bool active

geometry_msgs/Pose reference_pose
# reference_body_twist 表达在参考 attachment frame。
geometry_msgs/Twist reference_body_twist
# 仅用于记录：表达在参考 male frame 的限幅、死区后残余 wrench。
geometry_msgs/Wrench residual_wrench_reference_male
uint64 source_frame_number

# 单次配准诊断。
uint32 raw_observation_count
uint32 unique_observation_count
uint32 selected_observation_count
float64 mean_projection_distance
float64[6] raw_delta
float64[6] applied_delta
