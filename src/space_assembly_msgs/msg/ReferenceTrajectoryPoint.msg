# 单个轨迹点。运动学量均为 TCP 原点处、按 TCP 坐标系表达的几何本体量，
# 六维顺序为 [linear, angular]。
duration time_from_start
geometry_msgs/Pose pose
geometry_msgs/Twist body_twist
geometry_msgs/Accel body_acceleration
# 可选前馈命令，顺序为 [force, torque]，作用点为当前实际 TCP 控制点。
# 数值按控制器启动时固定的 force_frame 解释：base 表示基座轴，tool 表示
# 期望 TCP 轴；执行器符号约定为 +J^T F。它是命令数据，不是 FT 测量值。
bool has_wrench
geometry_msgs/Wrench wrench
