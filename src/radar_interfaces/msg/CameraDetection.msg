# 相机单帧检测结果
std_msgs/Header header

string class_name        # B1/B2/.../R7，或 car
string team              # R / B / ""
int32 robot_id           # 1..7，解析失败为 0
float32 confidence

# 图像像素坐标
float32 x_min
float32 y_min
float32 x_max
float32 y_max

# 是否成功映射到场地坐标
bool has_field_position
geometry_msgs/Point field_position   # 米，target_frame 坐标系，仅 has_field_position=true 时有效
# 定位状态：OK / NO_CAMERA_INFO / NO_CALIBRATION / CAMERA_INFO_INVALID /
# UNSUPPORTED_DISTORTION / NO_TF / TF_FRAME_MISMATCH / UNKNOWN_IDENTITY /
# OUT_OF_IMAGE / OUT_OF_ROI / BEHIND_CAMERA / RAY_PARALLEL / RAY_UPWARD /
# OUT_OF_RANGE / NUMERICAL_ERROR
string localization_status
