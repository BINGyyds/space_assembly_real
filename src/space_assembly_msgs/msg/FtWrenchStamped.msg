# Force/torque sample with a publisher-independent hardware identity.
#
# ROS 1 roscpp rewrites std_msgs/Header.seq while publishing, so consumers
# must use source_frame_number (not header.seq) to identify the sensor frame.
# header.stamp is the raw publisher's frame-receipt time (the SDK exposes no
# hardware timestamp), and header.frame_id is the frame in which wrench is
# expressed.
std_msgs/Header header
uint64 source_frame_number
geometry_msgs/Wrench wrench
