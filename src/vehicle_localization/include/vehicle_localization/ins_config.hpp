#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "vehicle_localization/eskf.hpp"
#include "vehicle_localization/output_predictor.hpp"

namespace rclcpp {
class Node;
}

namespace vehicle_localization {

struct InitialConditions {
    ESKF::State state = ESKF::State::Zero();
    ESKF::ErrorStateCovariance covariance = ESKF::ErrorStateCovariance::Zero();
};

struct ProcessNoiseConfig {
    ESKF::Scalar gyro, accel, gyro_bias, accel_bias, ground_height;

    ESKF::ProcessNoiseCovariance discretize(ESKF::Scalar dt_s) const;
};

struct NodeConfig {
    int64_t frame_warning_interval_ms;
    InitialConditions initial;
    std::string odom_frame, body_frame;
    ESKF::Vector3 gravity;

    struct ImuConfig {
        std::string frame;
        bool initialize_orientation_from_imu;
        ESKF::Scalar stationary_initialization_s;
    } imu;

    struct LidarConfig {
        std::string frame;
        ESKF::Vector3 offset;
        ESKF::Scalar variance, nis_threshold;
        bool initialize_height_from_lidar;
    } lidar;

    struct BarometerConfig {
        bool enabled = false;
        ESKF::Scalar variance_m2 = 0.0f;
        ESKF::Scalar nis_threshold = 0.0f;
    } barometer;

    struct OpticalFlowConfig {
        std::string frame;
        ESKF::Vector3 camera_offset;
        ESKF::Rotation3 camera_to_body;
        ESKF::Scalar nis_threshold;
        ESKF::Scalar model_variance;
    } flow;

    ProcessNoiseConfig noise;

    struct TimingConfig {
        ESKF::Scalar backward_reset_threshold_s;
        std::size_t pending_measurement_capacity;
        ESKF::Scalar max_imu_dt;
        int64_t fusion_delay_ns;
    } timing;

    OutputPredictor::Config output;
    int64_t odometry_queue_depth;
    bool publish_delayed_odometry;
};

NodeConfig loadInsConfig(rclcpp::Node& node);

} // namespace vehicle_localization
