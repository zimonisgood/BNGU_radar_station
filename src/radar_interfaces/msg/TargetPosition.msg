# header 是估计时刻及坐标系。相机单独输出时 track_id 为识别编号（未知为 0），不可跨源关联。
std_msgs/Header header

uint32 track_id
geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist

float32 confidence
bool valid
string status          # STATIONARY / DYNAMIC / COASTING / DETECTED / NONE
string source          # lidar / camera / fused / none
