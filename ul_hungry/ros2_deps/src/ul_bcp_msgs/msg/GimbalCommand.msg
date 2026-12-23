uint8 MODE_IDLE=0
uint8 MODE_AIM=1
uint8 MODE_AIM_AND_REQUEST_FIRE=2

builtin_interfaces/Time stamp
uint8 vision_mode
float64 yaw
float64 yaw_velocity
float64 yaw_acceleration
float64 pitch
# 0x22 vision_mode bit7 (0x80): rotating-target flag, additive to vision_mode.
bool spin_target
