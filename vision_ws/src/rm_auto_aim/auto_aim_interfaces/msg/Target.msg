std_msgs/Header header
bool tracking
string id
int32 armors_num
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64 yaw
float64 v_yaw
float64 radius_1
float64 radius_2
float64 dz
# tracking also covers brief prediction-only coasting; this requires a current match.
# MCU fire advice uses its existing 0xA5 bit 7; this does not change the wire layout.
bool fire_advice
