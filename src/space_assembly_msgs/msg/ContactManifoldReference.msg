# 接触流形任务状态与配准诊断；NR-CMR+WGC还连续发布attachment参考。
# header.frame_id 是机器人 base frame；active时reference_pose表示 ^B_A_r T。
std_msgs/Header header

# 兼容旧记录器的字段名；其值为正式实验变体。
string method
# 每次由探索切换到WGC时递增。控制器据此只清零一次导纳状态。
uint32 generation
bool active

geometry_msgs/Pose reference_pose
# reference_body_twist 表达在参考 attachment frame。
geometry_msgs/Twist reference_body_twist
# 仅用于记录，表达在参考 male frame。WGRA 为限幅、死区后的残余力；
# registration_anchor 为该算法使用的完整带符号滤波力（旧死区/限幅之前）。
geometry_msgs/Wrench residual_wrench_reference_male
uint64 source_frame_number

# 单次配准诊断。
string registration_backend
uint32 raw_observation_count
uint32 unique_observation_count
uint32 selected_observation_count
float64 mean_projection_distance
uint32 quality_observation_count
uint32 inlier_observation_count
float64 robust_loss_initial
float64 robust_loss_final
float64 median_eigenvalue_ratio
float64 median_knn_distance
uint32 scaled_jacobian_rank
float64 scaled_jacobian_condition
float64 registration_compute_time
float64[6] raw_delta
float64[6] applied_delta

# 新日志使用的明确实验身份与状态；active只表示在线参考是否启用。
string experiment_variant
bool registration_completed
string task_phase
