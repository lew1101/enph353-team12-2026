#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include "builtin_interfaces/msg/time.hpp"
#include "vehicle_interfaces/msg/optical_flow.hpp"
#include "vehicle_localization/eskf.hpp"
#include "vehicle_localization/state_indices.h"

namespace vehicle_localization {
namespace {
struct InitialConditions {
    ESKF::State state = ESKF::State::Zero();
    ESKF::ErrorStateCovariance covariance = ESKF::ErrorStateCovariance::Zero();
};

struct ProcessNoiseConfig {
    ESKF::Scalar gyro, accel, gyro_bias, accel_bias, ground_height;

    ESKF::ProcessNoiseCovariance discretize(ESKF::Scalar dt) const {
        ESKF::ProcessNoiseCovariance noise = ESKF::ProcessNoiseCovariance::Zero();
        // G multiplies sampled IMU noise by dt, but adds random walks directly.
        noise.diagonal().segment<3>(PROCESS_NOISE_GYRO_OFFSET).setConstant(gyro * gyro / dt);
        noise.diagonal().segment<3>(PROCESS_NOISE_ACCEL_OFFSET).setConstant(accel * accel / dt);
        noise.diagonal()
            .segment<3>(PROCESS_NOISE_GYRO_BIAS_OFFSET)
            .setConstant(gyro_bias * gyro_bias * dt);
        noise.diagonal()
            .segment<3>(PROCESS_NOISE_ACCEL_BIAS_OFFSET)
            .setConstant(accel_bias * accel_bias * dt);
        noise(PROCESS_NOISE_GND_HEIGHT, PROCESS_NOISE_GND_HEIGHT) =
            ground_height * ground_height * dt;
        return noise;
    }
};

struct NodeConfig {
    int64_t frame_warning_interval_ms;
    InitialConditions initial;
    std::string odom_frame, body_frame;
    ESKF::Vector3 gravity;

    struct ImuConfig {
        std::string frame;
        bool initialize_orientation_from_imu;
    } imu;

    struct LidarConfig {
        std::string frame;
        ESKF::Vector3 offset;
        ESKF::Scalar variance, nis_threshold;
        bool initialize_height_from_lidar;
    } lidar;

    struct OpticalFlowConfig {
        std::string frame;
        ESKF::Vector3 camera_offset;
        ESKF::Rotation3 camera_to_body;
        ESKF::Scalar nis_threshold;
    } flow;

    ProcessNoiseConfig noise;

    struct TimingConfig {
        ESKF::Scalar backward_reset_threshold_s;
        std::size_t pending_measurement_capacity;
        ESKF::Scalar max_imu_dt;
        ESKF::Scalar max_measurement_delay;
    } timing;
};

struct LidarMeasurement {
    ESKF::Scalar range;
};

struct OpticalFlowMeasurement {
    ESKF::Measurement<2> normalized_flow;
    ESKF::MeasurementCovariance<2> covariance;
};

struct PendingMeasurement {
    int64_t stamp_ns;
    std::variant<LidarMeasurement, OpticalFlowMeasurement> measurement;
};

struct RuntimeState {
    std::unique_ptr<ESKF> filter;
    ESKF::Imu previous_imu = ESKF::Imu::Zero();
    std::vector<PendingMeasurement> pending_measurements;
    int64_t stamp_ns = 0;
    // Last accepted submission, including queued or subsequently gated measurements.
    int64_t last_lidar_stamp_ns = -1, last_flow_stamp_ns = -1;
    bool height_initialized = false;
};
} // namespace

class ESKFNode : public rclcpp::Node {
  public:
    ESKFNode() : Node("eskf_node"), config_(loadParameters()) {
        odometry_ = create_publisher<nav_msgs::msg::Odometry>(
            "odometry/filtered", positiveIntegerParameter("odometry_queue_depth"));

        imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
            "imu/data", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) { onImu(*msg); });

        lidar_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "lidar/altitude", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr& msg) { onLidar(*msg); });

        flow_subscription_ = create_subscription<vehicle_interfaces::msg::OpticalFlow>(
            "optical_flow/normalized", rclcpp::SensorDataQoS(),
            [this](const vehicle_interfaces::msg::OpticalFlow::ConstSharedPtr& msg) {
                onOpticalFlow(msg);
            });

        RCLCPP_INFO(get_logger(), "ESKF ready; waiting for IMU data");
    }

  private:
    NodeConfig loadParameters() {
        NodeConfig config;
        // frames
        config.odom_frame = declare_parameter<std::string>("odom_frame");
        config.body_frame = declare_parameter<std::string>("body_frame");
        config.imu.frame = declare_parameter<std::string>("imu_frame");
        config.lidar.frame = declare_parameter<std::string>("lidar_frame");
        config.flow.frame = declare_parameter<std::string>("flow_frame");

        // parameters
        config.gravity = vectorParameter("gravity");
        config.initial.state.segment<3>(STATE_POS_OFFSET) = vectorParameter("initial_position");
        config.initial.state.segment<3>(STATE_VEL_OFFSET) = vectorParameter("initial_velocity");
        config.initial.state.segment<3>(STATE_GYRO_BIAS_OFFSET) =
            vectorParameter("initial_gyro_bias");
        config.initial.state.segment<3>(STATE_ACCEL_BIAS_OFFSET) =
            vectorParameter("initial_accel_bias");

        // Mounts are configured in eskf.yaml to match drone.urdf.xacro.
        config.lidar.offset = vectorParameter("lidar_offset");
        config.flow.camera_offset = vectorParameter("camera_offset");

        const auto rotation = declare_parameter<std::vector<double>>("camera_to_body");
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

        const auto q = declare_parameter<std::vector<double>>("initial_orientation_wxyz");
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
            declare_parameter<bool>("initialize_orientation_from_imu");
        config.lidar.initialize_height_from_lidar =
            declare_parameter<bool>("initialize_height_from_lidar");
        config.initial.state(STATE_GND_HEIGHT) = scalarParameter("initial_ground_height", false);

        config.timing.backward_reset_threshold_s = scalarParameter("backward_reset_threshold_s");
        config.timing.pending_measurement_capacity =
            positiveIntegerParameter("pending_measurement_capacity");
        config.frame_warning_interval_ms = positiveIntegerParameter("frame_warning_interval_ms");
        config.timing.max_imu_dt = scalarParameter("max_imu_dt");
        config.timing.max_measurement_delay = scalarParameter("max_measurement_delay");
        config.noise.gyro = scalarParameter("gyro_noise_density");
        config.noise.accel = scalarParameter("accel_noise_density");
        config.noise.gyro_bias = scalarParameter("gyro_bias_random_walk");
        config.noise.accel_bias = scalarParameter("accel_bias_random_walk");
        config.noise.ground_height = scalarParameter("ground_height_random_walk");
        config.lidar.variance = scalarParameter("lidar_variance");
        config.lidar.nis_threshold = scalarParameter("lidar_nis_threshold");
        config.flow.nis_threshold = scalarParameter("flow_nis_threshold");

        config.initial.covariance.setZero();
        config.initial.covariance.diagonal()
            .segment<3>(ERROR_STATE_POS_OFFSET)
            .setConstant(scalarParameter("initial_position_variance"));
        config.initial.covariance.diagonal()
            .segment<3>(ERROR_STATE_VEL_OFFSET)
            .setConstant(scalarParameter("initial_velocity_variance"));
        config.initial.covariance.diagonal()
            .segment<3>(ERROR_STATE_ATT_OFFSET)
            .setConstant(scalarParameter("initial_attitude_variance"));
        config.initial.covariance.diagonal()
            .segment<3>(ERROR_STATE_GYRO_BIAS_OFFSET)
            .setConstant(scalarParameter("initial_gyro_bias_variance"));
        config.initial.covariance.diagonal()
            .segment<3>(ERROR_STATE_ACCEL_BIAS_OFFSET)
            .setConstant(scalarParameter("initial_accel_bias_variance"));
        config.initial.covariance(ERROR_STATE_GND_HEIGHT, ERROR_STATE_GND_HEIGHT) =
            scalarParameter("initial_ground_height_variance");

        return config;
    }

    ESKF::Vector3 vectorParameter(const std::string& name) {
        const auto value = declare_parameter<std::vector<double>>(name);
        if (value.size() != 3) {
            throw std::invalid_argument(name + " requires 3 entries");
        }

        ESKF::Vector3 result(value[0], value[1], value[2]);
        if (!result.allFinite()) {
            throw std::invalid_argument(name + " must be finite");
        }

        return result;
    }

    int64_t positiveIntegerParameter(const std::string& name) {
        const auto value = declare_parameter<int64_t>(name);
        if (value <= 0) {
            throw std::invalid_argument(name + " must be positive");
        }
        return value;
    }

    float scalarParameter(const std::string& name, bool positive = true) {
        const float result = declare_parameter<double>(name);
        if (!std::isfinite(result) || (positive && result <= 0.0f)) {
            throw std::invalid_argument(
                name + (positive ? " must be finite and positive" : " must be finite"));
        }

        return result;
    }

    bool frameMatches(const std::string& actual, const std::string& expected) {
        if (actual == expected) {
            return true;
        }
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), config_.frame_warning_interval_ms,
                             "Ignoring sensor frame '%s'; expected '%s'", actual.c_str(),
                             expected.c_str());
        return false;
    }

    void resetRuntime() { runtime_ = RuntimeState{}; }

    void initialize(const sensor_msgs::msg::Imu& msg, int64_t stamp_ns) {
        resetRuntime();

        ESKF::State state = config_.initial.state;
        Eigen::Quaternionf q(state(STATE_QUAT_OFFSET), state(STATE_QUAT_OFFSET + 1),
                             state(STATE_QUAT_OFFSET + 2), state(STATE_QUAT_OFFSET + 3));
        if (config_.imu.initialize_orientation_from_imu && msg.orientation_covariance[0] >= 0.0) {
            Eigen::Quaternionf measured(msg.orientation.w, msg.orientation.x, msg.orientation.y,
                                        msg.orientation.z);
            if (measured.coeffs().allFinite() && measured.norm() > 1e-6f) {
                q = measured.normalized();
            }
        }
        state.segment<4>(STATE_QUAT_OFFSET) << q.w(), q.x(), q.y(), q.z();
        runtime_.filter = std::make_unique<ESKF>(state, config_.initial.covariance,
                                                 ESKF::ProcessNoiseCovariance::Zero());
        runtime_.stamp_ns = stamp_ns;
        runtime_.height_initialized = !config_.lidar.initialize_height_from_lidar;
    }

    bool predictTo(int64_t stamp_ns) {
        if (stamp_ns == runtime_.stamp_ns) {
            return true;
        }
        const float dt = (stamp_ns - runtime_.stamp_ns) * 1e-9;
        const auto noise = config_.noise.discretize(dt);
        runtime_.filter->setProcessNoise(noise);
        if (!runtime_.filter->predict(runtime_.previous_imu, config_.gravity, dt)) {
            RCLCPP_ERROR(get_logger(), "ESKF prediction failed; reinitializing on next IMU");
            resetRuntime();
            return false;
        }

        runtime_.stamp_ns = stamp_ns;
        return true;
    }

    void onImu(const sensor_msgs::msg::Imu& msg) {
        if (!frameMatches(msg.header.frame_id, config_.imu.frame) ||
            msg.angular_velocity_covariance[0] < 0.0 ||
            msg.linear_acceleration_covariance[0] < 0.0) {
            return;
        }

        ESKF::Imu sample;
        sample << msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z;

        if (!sample.allFinite()) {
            return;
        }

        processImuSample(msg, sample, rclcpp::Time(msg.header.stamp).nanoseconds());
    }

    void processImuSample(const sensor_msgs::msg::Imu& msg, const ESKF::Imu& sample,
                          int64_t stamp_ns) {
        if (runtime_.filter && stamp_ns <= runtime_.stamp_ns) {
            // Small reversals are reordered packets; a large reversal is a simulation reset.
            if ((runtime_.stamp_ns - stamp_ns) * 1e-9 > config_.timing.backward_reset_threshold_s) {
                RCLCPP_WARN(get_logger(), "IMU time moved backwards; resetting ESKF");
                resetRuntime();
            } else {
                return;
            }
        }

        if (runtime_.filter && (stamp_ns - runtime_.stamp_ns) * 1e-9 > config_.timing.max_imu_dt) {
            RCLCPP_WARN(get_logger(), "IMU gap exceeds max_imu_dt; resetting ESKF");
            resetRuntime();
        }

        if (!runtime_.filter) {
            initialize(msg, stamp_ns);
        } else {
            while (!runtime_.pending_measurements.empty() &&
                   runtime_.pending_measurements.front().stamp_ns <= stamp_ns) {
                const auto pending = runtime_.pending_measurements.front();
                runtime_.pending_measurements.erase(runtime_.pending_measurements.begin());
                if (pending.stamp_ns >= runtime_.stamp_ns) {
                    if (!predictTo(pending.stamp_ns)) {
                        return;
                    }
                    applyMeasurement(pending);
                }
            }
            if (!predictTo(stamp_ns)) {
                return;
            }
        }

        runtime_.previous_imu = sample;
        publish(msg.header.stamp);
    }

    void submit(const PendingMeasurement& pending) {
        if (!runtime_.filter) {
            return;
        }
        auto& last_stamp_ns = std::visit(
            [this](const auto& measurement) -> int64_t& { return lastAcceptedStamp(measurement); },
            pending.measurement);
        if (pending.stamp_ns <= last_stamp_ns) {
            return;
        }

        if (pending.stamp_ns <= runtime_.stamp_ns) {
            // No history replay: tolerate only a small, configurable transport delay.
            if ((runtime_.stamp_ns - pending.stamp_ns) * 1e-9 <=
                config_.timing.max_measurement_delay) {
                last_stamp_ns = pending.stamp_ns;
                applyMeasurement(pending);
            }
            return;
        }

        if ((pending.stamp_ns - runtime_.stamp_ns) * 1e-9 > config_.timing.max_imu_dt ||
            runtime_.pending_measurements.size() >= config_.timing.pending_measurement_capacity) {
            return;
        }

        const auto where = std::upper_bound(runtime_.pending_measurements.begin(),
                                            runtime_.pending_measurements.end(), pending.stamp_ns,
                                            [](int64_t stamp_ns, const PendingMeasurement& entry) {
                                                return stamp_ns < entry.stamp_ns;
                                            });

        runtime_.pending_measurements.insert(where, pending);
        last_stamp_ns = pending.stamp_ns;
    }

    void onLidar(const sensor_msgs::msg::LaserScan& msg) {
        if (!frameMatches(msg.header.frame_id, config_.lidar.frame) || msg.ranges.size() != 1 ||
            !std::isfinite(msg.range_min) || !std::isfinite(msg.range_max) ||
            !std::isfinite(msg.ranges[0]) || msg.ranges[0] <= 0.0f ||
            msg.ranges[0] < msg.range_min || msg.ranges[0] > msg.range_max ||
            !std::isfinite(msg.angle_min) || std::abs(msg.angle_min) > 1e-5f) {
            return;
        }

        submit({rclcpp::Time(msg.header.stamp).nanoseconds(), LidarMeasurement{msg.ranges[0]}});
    }

    void onOpticalFlow(const vehicle_interfaces::msg::OpticalFlow::ConstSharedPtr& msg) {
        const auto fits_scalar = [](double value) {
            return std::isfinite(value) &&
                   std::abs(value) <= std::numeric_limits<ESKF::Scalar>::max();
        };
        if (!frameMatches(msg->header.frame_id, config_.flow.frame) ||
            !std::all_of(msg->flow.begin(), msg->flow.end(), fits_scalar) ||
            !std::all_of(msg->covariance.begin(), msg->covariance.end(), fits_scalar) ||
            msg->covariance[1] != msg->covariance[2]) {
            return;
        }

        const ESKF::Measurement<2> flow(static_cast<ESKF::Scalar>(msg->flow[0]),
                                        static_cast<ESKF::Scalar>(msg->flow[1]));
        ESKF::MeasurementCovariance<2> R;
        R << static_cast<ESKF::Scalar>(msg->covariance[0]),
            static_cast<ESKF::Scalar>(msg->covariance[1]),
            static_cast<ESKF::Scalar>(msg->covariance[2]),
            static_cast<ESKF::Scalar>(msg->covariance[3]);
        if (R.llt().info() != Eigen::Success) {
            return;
        }

        submit({rclcpp::Time(msg->header.stamp).nanoseconds(), OpticalFlowMeasurement{flow, R}});
    }

    Eigen::Quaternionf orientation() const {
        const auto& x = runtime_.filter->state();
        return {x(STATE_QUAT_OFFSET), x(STATE_QUAT_OFFSET + 1), x(STATE_QUAT_OFFSET + 2),
                x(STATE_QUAT_OFFSET + 3)};
    }

    int64_t& lastAcceptedStamp(const LidarMeasurement&) { return runtime_.last_lidar_stamp_ns; }
    int64_t& lastAcceptedStamp(const OpticalFlowMeasurement&) {
        return runtime_.last_flow_stamp_ns;
    }

    void applyMeasurement(const PendingMeasurement& pending) {
        std::visit([this](const auto& measurement) { applyMeasurement(measurement); },
                   pending.measurement);
    }

    void applyMeasurement(const LidarMeasurement& measurement) {
        const auto rotation = orientation().toRotationMatrix();
        // Beam is body -Z; reject near-horizontal and upward ground intersections.
        if (rotation(2, 2) <= 0.1f) {
            return;
        }
        if (!runtime_.height_initialized) {
            runtime_.height_initialized = runtime_.filter->initializeHeight(
                measurement.range, config_.lidar.variance, config_.lidar.offset);
        } else {
            runtime_.filter->updateLidar(measurement.range, config_.lidar.variance,
                                         config_.lidar.offset, config_.lidar.nis_threshold);
        }
    }

    void applyMeasurement(const OpticalFlowMeasurement& measurement) {
        if (runtime_.height_initialized) {
            runtime_.filter->updateOpticalFlow(
                measurement.normalized_flow, runtime_.previous_imu, config_.flow.camera_to_body,
                config_.flow.camera_offset, measurement.covariance,
                config_.flow.nis_threshold);
        }
    }

    void publish(const builtin_interfaces::msg::Time& stamp) {
        const auto& state = runtime_.filter->state();
        const auto q = orientation();
        const auto rotation = q.toRotationMatrix();

        nav_msgs::msg::Odometry msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = config_.odom_frame;
        msg.child_frame_id = config_.body_frame;
        msg.pose.pose.position.x = state(STATE_POS_OFFSET);
        msg.pose.pose.position.y = state(STATE_POS_OFFSET + 1);
        msg.pose.pose.position.z = state(STATE_POS_OFFSET + 2);
        msg.pose.pose.orientation.w = q.w();
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();

        // Odometry twist is in child_frame_id; ESKF velocity is in odom.
        const ESKF::Vector3 velocity = rotation.transpose() * state.segment<3>(STATE_VEL_OFFSET);
        const ESKF::Vector3 omega =
            runtime_.previous_imu.head<3>() - state.segment<3>(STATE_GYRO_BIAS_OFFSET);
        msg.twist.twist.linear.x = velocity.x();
        msg.twist.twist.linear.y = velocity.y();
        msg.twist.twist.linear.z = velocity.z();
        msg.twist.twist.angular.x = omega.x();
        msg.twist.twist.angular.y = omega.y();
        msg.twist.twist.angular.z = omega.z();

        odometry_->publish(msg);
    }

    const NodeConfig config_;

    RuntimeState runtime_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_subscription_;
    rclcpp::Subscription<vehicle_interfaces::msg::OpticalFlow>::SharedPtr flow_subscription_;
};
} // namespace vehicle_localization

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    try {
        rclcpp::spin(std::make_shared<vehicle_localization::ESKFNode>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("eskf_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
