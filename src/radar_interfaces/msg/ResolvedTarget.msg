# 位置保留估计时刻和跟踪 ID。身份由 team 和 robot_id 联合确定。
TargetPosition target
string team
uint8 robot_id
bool identity_valid
float32 identity_confidence
builtin_interfaces/Time identity_stamp
# 相对数组时间戳的秒数。无身份时 identity_age 为 -1。
float32 measurement_age
float32 identity_age
