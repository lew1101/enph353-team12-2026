uint8 LIDAR=0
uint8 BAROMETER=1
uint8 OPTICAL_FLOW=2

std_msgs/Header header
uint8 sensor
bool accepted
# Observed minus predicted. Metres for lidar and barometer, 1/s for optical flow.
float32[<=2] residual
# One column per residual component, in error-state order. Empty if unavailable.
float32[<=32] kalman_gain
float32[3] position_correction_world_m
