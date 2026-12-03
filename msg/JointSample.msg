# Each entry gives the measured position and the input held over the preceding interval.
# The arrays follow the same order as name.
std_msgs/Header header
uint64 step
string[] name
float64[] position  # rad
float64[] applied_acceleration  # rad/s^2
