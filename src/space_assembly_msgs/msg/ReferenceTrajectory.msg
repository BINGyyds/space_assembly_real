# Unified planner output for both offline and online planners.
# Controllers only need a time-aligned trajectory and should not care
# whether the planner generated it offline or online.
std_msgs/Header header
string source
string control_mode
string trajectory_id
bool hold_last_point
space_assembly_msgs/ReferenceTrajectoryPoint[] points
string detail
