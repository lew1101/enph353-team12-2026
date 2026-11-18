# Timestamp at the midpoint of the two images. Frame ID is the camera optical frame.
std_msgs/Header header

# Normalized image flow [dx/dt, dy/dt], units: 1/s
float64[2] flow

# Row-major 2x2 covariance, units: (1/s)^2
float64[4] covariance

# Time between the two images, in seconds.
float64 dt

# Valid feature tracks before RANSAC outlier rejection.
uint32 num_features_tracked
