# 单帧中的一个欧式聚类
std_msgs/Header header

# 当前帧内的聚类编号（不是跨帧 track ID）
uint32 id

# 点均值质心
geometry_msgs/Point centroid

# 轴对齐包围盒
geometry_msgs/Point min_pt
geometry_msgs/Point max_pt
geometry_msgs/Vector3 dimensions

uint32 point_count
float32 confidence

# 质心位置协方差（3x3，行主序；MVP 阶段只填对角线）
float32[9] covariance
