std_msgs/Header header
float32 resolution
# The BatchRequest this answers (0 / false when every map is segmented).
uint32 batch_id
bool prefetch
# Where the next leg starts (from the request; the robot's position without one).
geometry_msgs/Point origin
Frontier[] frontiers
