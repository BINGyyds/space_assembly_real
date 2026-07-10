# A trajectory point. Kinematics are geometric body quantities expressed at
# the TCP origin in the TCP frame, ordered [linear, angular].
duration time_from_start
geometry_msgs/Pose pose
geometry_msgs/Twist body_twist
geometry_msgs/Accel body_acceleration
bool has_wrench
geometry_msgs/Wrench wrench
