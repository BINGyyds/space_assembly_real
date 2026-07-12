# A trajectory point. Kinematics are geometric body quantities expressed at
# the TCP origin in the TCP frame, ordered [linear, angular].
duration time_from_start
geometry_msgs/Pose pose
geometry_msgs/Twist body_twist
geometry_msgs/Accel body_acceleration
# Optional feedforward command. `wrench` is [force, torque] expressed in
# desired TCP axes, taken about the current actual TCP control point, with
# actuator sign +J^T F. It is command data, not a measured FT wrench.
bool has_wrench
geometry_msgs/Wrench wrench
