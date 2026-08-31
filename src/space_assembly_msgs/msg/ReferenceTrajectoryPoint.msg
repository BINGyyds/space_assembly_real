# 单个轨迹点。运动学量均为 TCP 原点处、按 TCP 坐标系表达的几何本体量，
# 六维顺序为 [linear, angular]。
duration time_from_start
geometry_msgs/Pose pose
geometry_msgs/Twist body_twist
geometry_msgs/Accel body_acceleration
# 仅在螺旋的接触建立与探索区间为 true；退出/回中阶段必须为 false。
bool axial_contact_support
