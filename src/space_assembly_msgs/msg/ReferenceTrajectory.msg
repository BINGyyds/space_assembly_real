# 力矩控制器消费的、时间对齐的 attachment TCP 轨迹。
std_msgs/Header header
string trajectory_id
bool hold_last_point
# 分段轨迹序列元数据；sequence_size=0 表示普通的非分段轨迹。
uint32 sequence_index
uint32 sequence_size
space_assembly_msgs/ReferenceTrajectoryPoint[] points
