#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#include "vehicle_localization/ins_config.hpp"
#include "vehicle_localization/state_indices.h"

namespace vehicle_localization {
namespace {
ESKF::Vector3 vectorParameter(rclcpp::Node& node, const std::string& name) {
    const auto value = node.declare_parameter<std::vector<double>>(name);
    if (value.size() != 3) {
        throw std::invalid_argument(name + " requires 3 entries");
    }

    ESKF::Vector3 result(value[0], value[1], value[2]);
    if (!result.allFinite()) {
        throw std::invalid_argument(name + " must be finite");
    }

    return result;
}

int64_t positiveIntegerParameter(rclcpp::Node& node, const std::string& name) {
    const auto value = node.declare_parameter<int64_t>(name);
    if (value <= 0) {
        throw std::invalid_argument(name + " must be positive");
    }
    return value;
}

float scalarParameter(rclcpp::Node& node, const std::string& name, bool positive = true) {
    const float result = node.declare_parameter<double>(name);
    if (!std::isfinite(result) || (positive && result <= 0.0f)) {
        throw std::invalid_argument(
            name + (positive ? " must be finite and positive" : " must be finite"));
    }

    return result;
}

float nonnegativeScalarParameter(rclcpp::Node& node, const std::string& name) {
    const float result = scalarParameter(node, name, false);
    if (result < 0.0f) {
        throw std::invalid_argument(name + " must be nonnegative");
    }
    return result;
}
} // namespace

ESKF::ProcessNoiseCovariance ProcessNoiseConfig::discretize(ESKF::Scalar dt_s) const {
    ESKF::ProcessNoiseCovariance noise = ESKF::ProcessNoiseCovariance::Zero();
    // G multiplies sampled IMU noise by dt_s, but adds random walks directly.
    noise.diagonal().segment<3>(PROCESS_NOISE_GYRO_OFFSET).setConstant(gyro * gyro / dt_s);
    noise.diagonal().segment<3>(PROCESS_NOISE_ACCEL_OFFSET).setConstant(accel * accel / dt_s);
    noise.diagonal()
        .segment<3>(PROCESS_NOISE_GYRO_BIAS_OFFSET)
        .setConstant(gyro_bias * gyro_bias * dt_s);
    noise.diagonal()
        .segment<3>(PROCESS_NOISE_ACCEL_BIAS_OFFSET)
        .setConstant(accel_bias * accel_bias * dt_s);
    noise(PROCESS_NOISE_GND_HEIGHT, PROCESS_NOISE_GND_HEIGHT) =
        ground_height * ground_height * dt_s;
    return noise;
}

NodeConfig loadInsConfig(rclcpp::Node& node) {
    NodeConfig config;
    // frames
    config.odom_frame = node.declare_parameter<std::string>("odom_frame");
    config.body_frame = node.declare_parameter<std::string>("body_frame");
    config.imu.frame = node.declare_parameter<std::string>("imu_frame");
    config.lidar.frame = node.declare_parameter<std::string>("lidar_frame");
    config.flow.frame = node.declare_parameter<std::string>("flow_frame");

    // parameters
    config.gravity = vectorParameter(node, "gravity");
    config.output.gravity = config.gravity;

    config.initial.state.segment<3>(STATE_POS_OFFSET) = vectorParameter(node, "initial_position");
    config.initial.state.segment<3>(STATE_VEL_OFFSET) = vectorParameter(node, "initial_velocity");
    config.initial.state.segment<3>(STATE_GYRO_BIAS_OFFSET) =
        vectorParameter(node, "initial_gyro_bias");
    config.initial.state.segment<3>(STATE_ACCEL_BIAS_OFFSET) =
        vectorParameter(node, "initial_accel_bias");

    // Mounts are configured in eskf.yaml to match drone.urdf.xacro.
    config.lidar.offset = vectorParameter(node, "lidar_offset");
    config.flow.camera_offset = vectorParameter(node, "camera_offset");

    const auto rotation = node.declare_parameter<std::vector<double>>("camera_to_body");
    if (rotation.size() != 9) {
        throw std::invalid_argument("camera_to_body requires 9 row-major entries");
    }

    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            config.flow.camera_to_body(row, col) =
                static_cast<ESKF::Scalar>(rotation[3 * row + col]);
        }
    }

    if (!config.flow.camera_to_body.allFinite() ||
        !(config.flow.camera_to_body.transpose() * config.flow.camera_to_body)
             .isApprox(ESKF::Rotation3::Identity(), 1e-5f) ||
        std::abs(config.flow.camera_to_body.determinant() - 1.0f) > 1e-5f) {
        throw std::invalid_argument("camera_to_body must be a proper rotation");
    }

    const auto q = node.declare_parameter<std::vector<double>>("initial_orientation_wxyz");
    if (q.size() != 4) {
        throw std::invalid_argument("initial_orientation_wxyz requires 4 entries");
    }

    Eigen::Quaternionf initial_orientation = Eigen::Quaternionf(q[0], q[1], q[2], q[3]);
    if (!initial_orientation.coeffs().allFinite() || initial_orientation.norm() < 1e-6f) {
        throw std::invalid_argument("initial_orientation_wxyz must be a finite quaternion");
    }
    initial_orientation.normalize();
    config.initial.state.segment<4>(STATE_QUAT_OFFSET) << initial_orientation.w(),
        initial_orientation.x(), initial_orientation.y(), initial_orientation.z();

    config.imu.initialize_orientation_from_imu =
        node.declare_parameter<bool>("initialize_orientation_from_imu");
    config.imu.stationary_initialization_s =
        node.declare_parameter<double>("stationary_initialization_s", 0.0);
    if (!std::isfinite(config.imu.stationary_initialization_s) ||
        config.imu.stationary_initialization_s < 0.0f) {
        throw std::invalid_argument("stationary_initialization_s must be finite and nonnegative");
    }
    config.lidar.initialize_height_from_lidar =
        node.declare_parameter<bool>("initialize_height_from_lidar");
    config.initial.state(STATE_GND_HEIGHT) = scalarParameter(node, "initial_ground_height", false);

    config.timing.backward_reset_threshold_s = scalarParameter(node, "backward_reset_threshold_s");
    config.timing.pending_measurement_capacity =
        positiveIntegerParameter(node, "pending_measurement_capacity");
    config.frame_warning_interval_ms = positiveIntegerParameter(node, "frame_warning_interval_ms");
    config.timing.max_imu_dt = scalarParameter(node, "max_imu_dt");
    const double fusion_delay_s = node.declare_parameter<double>("fusion_delay_s");
    if (!std::isfinite(fusion_delay_s) || fusion_delay_s <= 0.0 ||
        fusion_delay_s > static_cast<double>(std::numeric_limits<int64_t>::max()) * 1e-9) {
        throw std::invalid_argument("fusion_delay_s must be finite and positive");
    }
    config.timing.fusion_delay_ns = static_cast<int64_t>(std::llround(fusion_delay_s * 1e9));
    if (config.timing.fusion_delay_ns <= 0) {
        throw std::invalid_argument("fusion_delay_s must be positive");
    }
    config.output.velocity_tau_s = scalarParameter(node, "output_velocity_tau_s");
    config.output.position_tau_s = scalarParameter(node, "output_position_tau_s");
    config.output.attitude_tau_s =
        node.declare_parameter<double>("output_attitude_tau_s", config.output.attitude_tau_s);

    config.noise.gyro = scalarParameter(node, "gyro_noise_density");
    config.noise.accel = scalarParameter(node, "accel_noise_density");
    config.noise.gyro_bias = scalarParameter(node, "gyro_bias_random_walk");
    config.noise.accel_bias = scalarParameter(node, "accel_bias_random_walk");
    config.noise.ground_height = nonnegativeScalarParameter(node, "ground_height_random_walk");
    config.lidar.variance = scalarParameter(node, "lidar_variance");
    config.lidar.nis_threshold = scalarParameter(node, "lidar_nis_threshold");
    config.barometer.enabled = node.declare_parameter<bool>("fuse_barometer", false);
    if (config.barometer.enabled) {
        const float stddev_m = scalarParameter(node, "barometer_height_stddev_m");
        config.barometer.variance_m2 = stddev_m * stddev_m;
        if (!std::isfinite(config.barometer.variance_m2) || config.barometer.variance_m2 <= 0.0f) {
            throw std::invalid_argument("Invalid barometer height variance");
        }
        config.barometer.nis_threshold = scalarParameter(node, "barometer_nis_threshold");
    }
    config.flow.nis_threshold = scalarParameter(node, "flow_nis_threshold");
    const float flow_model_stddev_per_s =
        node.declare_parameter<double>("flow_model_stddev_per_s", 0.0);
    config.flow.model_variance = flow_model_stddev_per_s * flow_model_stddev_per_s;
    if (flow_model_stddev_per_s < 0.0f || !std::isfinite(config.flow.model_variance)) {
        throw std::invalid_argument("flow_model_stddev_per_s must be finite and nonnegative");
    }

    config.initial.covariance.setZero();
    config.initial.covariance.diagonal()
        .segment<3>(ERROR_STATE_POS_OFFSET)
        .setConstant(scalarParameter(node, "initial_position_variance"));
    config.initial.covariance.diagonal()
        .segment<3>(ERROR_STATE_VEL_OFFSET)
        .setConstant(scalarParameter(node, "initial_velocity_variance"));
    config.initial.covariance.diagonal()
        .segment<3>(ERROR_STATE_ATT_OFFSET)
        .setConstant(scalarParameter(node, "initial_attitude_variance"));
    config.initial.covariance.diagonal()
        .segment<3>(ERROR_STATE_GYRO_BIAS_OFFSET)
        .setConstant(scalarParameter(node, "initial_gyro_bias_variance"));
    config.initial.covariance.diagonal()
        .segment<3>(ERROR_STATE_ACCEL_BIAS_OFFSET)
        .setConstant(scalarParameter(node, "initial_accel_bias_variance"));
    config.initial.covariance(ERROR_STATE_GND_HEIGHT, ERROR_STATE_GND_HEIGHT) =
        nonnegativeScalarParameter(node, "initial_ground_height_variance");

    config.odometry_queue_depth = positiveIntegerParameter(node, "odometry_queue_depth");
    config.publish_delayed_odometry =
        node.declare_parameter<bool>("publish_delayed_odometry", false);
    return config;
}

} // namespace vehicle_localization
