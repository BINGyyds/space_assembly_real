std_msgs/Header header
# 从触发本次检测的 FtWrenchStamped 复制硬件帧身份。
uint64 source_frame_number
# false 表示检测器因拒绝样本或稳态时间断流而主动使上次状态失效；
# 消费者必须按 fail-closed 处理。
bool valid
bool in_contact
bool rising_edge
bool falling_edge
float64 force_norm
float64 on_threshold
float64 off_threshold
# 触发本状态的力帧所配对的精确 TCP 位姿。
geometry_msgs/PoseStamped paired_tcp_pose
