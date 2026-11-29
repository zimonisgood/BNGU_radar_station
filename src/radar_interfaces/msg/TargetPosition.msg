# 主目标位置输出
std_msgs/Header header

uint32 track_id
geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist

float32 confidence
bool valid
string status          # STATIONARY / DYNAMIC / COASTING
string source          # lidar / camera / fused / none
