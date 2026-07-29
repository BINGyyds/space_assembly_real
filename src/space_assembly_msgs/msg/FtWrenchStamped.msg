# 带发布器无关硬件身份的六维力样本。
#
# ROS 1 roscpp 发布时会改写 std_msgs/Header.seq，因此消费者必须使用
# source_frame_number（而不是 header.seq）识别传感器硬件帧。SDK 不提供
# 硬件时间戳，所以 header.stamp 是 raw publisher 收到帧的时间；
# header.frame_id 表示 wrench 的表达坐标系。
std_msgs/Header header
uint64 source_frame_number
geometry_msgs/Wrench wrench

# Contact publisher 填写参与本次补偿的精确 TCP 位姿；raw publisher 保持零时间戳。
# header.stamp 是配对 Franka state 的源时间，frame_id 是机器人 base frame。
geometry_msgs/PoseStamped paired_tcp_pose
