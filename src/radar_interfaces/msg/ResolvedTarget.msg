# Target position retains its original measurement/computation stamp and track ID.
TargetPosition target
string team
uint8 robot_id
bool identity_valid
float32 identity_confidence
builtin_interfaces/Time identity_stamp
# Ages in seconds at the array header stamp; -1 denotes unavailable identity age.
float32 measurement_age
float32 identity_age
