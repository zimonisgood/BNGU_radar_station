# 一个跨帧 track
std_msgs/Header header

uint32 id
string status          # TENTATIVE / STATIONARY / DYNAMIC / COASTING / LOST

geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist

float32 confidence
uint32 hits
uint32 misses
bool moved_before
uint32 point_count
geometry_msgs/Vector3 dimensions
