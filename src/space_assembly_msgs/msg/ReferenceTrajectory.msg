# 力矩控制器消费的、时间对齐的 attachment TCP 轨迹。
std_msgs/Header header
string trajectory_id
bool hold_last_point

# benchmark 可选的前置关节空间点到点阶段。在 joint_ptp_duration 内，
# controller 直接采样七关节五次时间律，不经过导纳或 DLS。points 仍覆盖
# 完整时间轴，便于 recorder 记录整段期望 TCP 轨迹。
bool has_leading_joint_ptp
duration joint_ptp_duration
float64[7] joint_ptp_start
float64[7] joint_ptp_goal

space_assembly_msgs/ReferenceTrajectoryPoint[] points
