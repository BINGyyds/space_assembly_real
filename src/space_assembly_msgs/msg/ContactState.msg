std_msgs/Header header
# Hardware frame identity copied from the triggering FtWrenchStamped.
uint64 source_frame_number
# False means the detector explicitly invalidated its last state after a
# rejected sample or a steady-time input gap; consumers must fail closed.
bool valid
bool in_contact
bool rising_edge
bool falling_edge
float64 force_norm
float64 on_threshold
float64 off_threshold
