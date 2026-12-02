#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include "vehicle_interfaces/msg/filter_update.hpp"
#include "vehicle_interfaces/msg/optical_flow.hpp"
#include "vehicle_localization/eskf.hpp"
#include "vehicle_localization/ins_config.hpp"
#include "vehicle_localization/output_predictor.hpp"
#include "vehicle_localization/state_indices.h"

namespace vehicle_localization {
namespace {
using FilterUpdate = vehicle_interfaces::msg::FilterUpdate;

constexpr std::size_t kMaxBufferedImuSamples = 512;
constexpr std::size_t kFilterUpdateQueueDepth = 128;
constexpr std::size_t kBarometerReferenceSamples = 8;

constexpr float kStationaryGyroLimitRadS = 0.1f;
constexpr float kStationaryAccelToleranceM_S2 = 0.35f;

constexpr float kSeaLevelPressurePa = 101325.0;
constexpr float kAtmosphericHeightScaleM = 44330.77;
constexpr float kPressureHeightExponent = 0.190263;

constexpr double kSecondsPerNanosecond = 1e-9;
constexpr double kMillisecondsPerNanosecond = 1e-6;

constexpr double nanosecondsToSeconds(int64_t duration_ns) {
    return duration_ns * kSecondsPerNanosecond;
}

constexpr double nanosecondsToMilliseconds(int64_t duration_ns) {
    return duration_ns * kMillisecondsPerNanosecond;
}

enum class InitializationMode : uint8_t {
    WaitForStationary,
    Immediate
};

struct LidarMeasurement {
    ESKF::Scalar range;
};

struct BarometerMeasurement {
    ESKF::Scalar pressure_height_m;
    ESKF::Scalar variance_m2;
};

struct OpticalFlowMeasurement {
    ESKF::Measurement<2> normalized_flow;
    ESKF::MeasurementCovariance<2> covariance;
};

struct PendingMeasurement {
    int64_t stamp_ns;
    std::variant<LidarMeasurement, BarometerMeasurement, OpticalFlowMeasurement> measurement;
};

struct MeasurementKey {
    int64_t stamp_ns;
    std::size_t sensor_index;
};

struct TimedImu {
    int64_t stamp_ns;
    ESKF::Imu sample;
};

struct RuntimeState {
    std::unique_ptr<ESKF> filter;
    std::vector<PendingMeasurement> pending_measurements;
    std::vector<MeasurementKey> measurement_keys;
    std::deque<TimedImu> imu_buffer;

    std::optional<int64_t> stationary_since_ns;
    int64_t stamp_ns = 0;
    int64_t latest_imu_stamp_ns = 0;
    ESKF::Imu latest_imu = ESKF::Imu::Zero();

    bool height_initialized = false;
    ESKF::Scalar barometer_height_offset_m = 0.0f;
    std::size_t barometer_reference_samples = 0;
    bool barometer_fused = false;

    std::size_t flow_attempts = 0;
    std::size_t flow_accepted = 0;
};
} // namespace

class INSNode : public rclcpp::Node {
  public:
    INSNode() : Node("ins_node"), config_(loadInsConfig(*this)), output_predictor_(config_.output) {
        const auto odometry_depth = config_.odometry_queue_depth;
        odometry_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", odometry_depth);
        if (config_.publish_delayed_odometry) {
            delayed_odometry_ =
                create_publisher<nav_msgs::msg::Odometry>("odometry/delayed", odometry_depth);
        }
        filter_updates_ =
            create_publisher<FilterUpdate>("eskf/filter_update", kFilterUpdateQueueDepth);

        imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
            "imu/data", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) { onImu(*msg); });

        lidar_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "lidar/altitude", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr& msg) { onLidar(*msg); });

        if (config_.barometer.enabled) {
            barometer_subscription_ = create_subscription<sensor_msgs::msg::FluidPressure>(
                "barometer/pressure", rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::FluidPressure::ConstSharedPtr& msg) {
                    onBarometer(*msg);
                });
        }

        flow_subscription_ = create_subscription<vehicle_interfaces::msg::OpticalFlow>(
            "optical_flow/normalized", rclcpp::SensorDataQoS(),
            [this](const vehicle_interfaces::msg::OpticalFlow::ConstSharedPtr& msg) {
                onOpticalFlow(msg);
            });

        RCLCPP_INFO(get_logger(), "ESKF ready; waiting for IMU data");
    }

  private:
    bool frameMatches(const std::string& actual, const std::string& expected) {
        if (actual == expected) {
            return true;
        }

        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), config_.frame_warning_interval_ms,
                             "Ignoring sensor frame '%s'; expected '%s'", actual.c_str(),
                             expected.c_str());
        return false;
    }

    void resetRuntime() {
        runtime_ = RuntimeState{};
        output_predictor_.clear();
    }

    bool readyToInitialize(const ESKF::Imu& sample, int64_t stamp_ns) {
        if (initialization_mode_ == InitializationMode::Immediate ||
            config_.imu.stationary_initialization_s == 0.0f) {
            return true;
        }

        const ESKF::Vector3 gyro_body_rad_s =
            sample.head<3>() - config_.initial.state.segment<3>(STATE_GYRO_BIAS_OFFSET);
        const ESKF::Vector3 accel_body_m_s2 =
            sample.tail<3>() - config_.initial.state.segment<3>(STATE_ACCEL_BIAS_OFFSET);
        const float gravity_error_m_s2 = std::abs(accel_body_m_s2.norm() - config_.gravity.norm());

        if (gyro_body_rad_s.norm() > kStationaryGyroLimitRadS ||
            gravity_error_m_s2 > kStationaryAccelToleranceM_S2) {
            runtime_.stationary_since_ns.reset();
            return false;
        }

        const double sample_gap_s = nanosecondsToSeconds(stamp_ns - runtime_.latest_imu_stamp_ns);
        if (!runtime_.stationary_since_ns || sample_gap_s <= 0.0 ||
            sample_gap_s > config_.timing.max_imu_dt) {
            runtime_.stationary_since_ns = stamp_ns;
        }

        runtime_.latest_imu_stamp_ns = stamp_ns;
        const double stationary_duration_s =
            nanosecondsToSeconds(stamp_ns - *runtime_.stationary_since_ns);
        return stationary_duration_s >= config_.imu.stationary_initialization_s;
    }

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

        output_predictor_.reset(
            {stamp_ns, state.segment<3>(STATE_POS_OFFSET), state.segment<3>(STATE_VEL_OFFSET), q});
        output_predictor_.setImuBiases(state.segment<3>(STATE_GYRO_BIAS_OFFSET),
                                       state.segment<3>(STATE_ACCEL_BIAS_OFFSET));

        initialization_mode_ = InitializationMode::Immediate;
    }

    bool predictTo(int64_t stamp_ns) {
        if (stamp_ns == runtime_.stamp_ns) {
            return true;
        }

        const float dt_s = nanosecondsToSeconds(stamp_ns - runtime_.stamp_ns);
        const auto noise = config_.noise.discretize(dt_s);
        runtime_.filter->setProcessNoise(noise);

        if (!runtime_.filter->predict(runtime_.imu_buffer.front().sample, config_.gravity, dt_s)) {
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
        if (runtime_.filter && stamp_ns <= runtime_.latest_imu_stamp_ns) {
            // Small reversals are reordered packets; a large reversal is a simulation reset.
            const double reversal_s = nanosecondsToSeconds(runtime_.latest_imu_stamp_ns - stamp_ns);
            if (reversal_s > config_.timing.backward_reset_threshold_s) {
                RCLCPP_WARN(get_logger(), "IMU time moved backwards; resetting ESKF");
                resetRuntime();
                initialization_mode_ = InitializationMode::WaitForStationary;
            } else {
                return;
            }
        }

        const double imu_gap_s = nanosecondsToSeconds(stamp_ns - runtime_.latest_imu_stamp_ns);
        if (runtime_.filter && imu_gap_s > config_.timing.max_imu_dt) {
            RCLCPP_WARN(get_logger(), "IMU gap exceeds max_imu_dt; resetting ESKF");
            resetRuntime();
        }

        if (!runtime_.filter) {
            if (!readyToInitialize(sample, stamp_ns)) {
                return;
            }

            initialize(msg, stamp_ns);
            bufferImuSample(stamp_ns, sample);
            publish();
            return;
        }

        output_predictor_.propagate(stamp_ns, runtime_.latest_imu);
        bufferImuSample(stamp_ns, sample);

        if (runtime_.imu_buffer.size() > kMaxBufferedImuSamples) {
            RCLCPP_WARN(get_logger(),
                        "Delayed fusion buffer capacity exceeded; resetting ESKF");
            initialize(msg, stamp_ns);
            bufferImuSample(stamp_ns, sample);
            publish();
            return;
        }

        const int64_t fusion_cutoff_ns = stamp_ns - config_.timing.fusion_delay_ns;
        if (advanceDelayedFusion(fusion_cutoff_ns)) {
            publish();
        }
    }

    void bufferImuSample(int64_t stamp_ns, const ESKF::Imu& sample) {
        runtime_.latest_imu = sample;
        runtime_.latest_imu_stamp_ns = stamp_ns;
        runtime_.imu_buffer.push_back({stamp_ns, sample});
    }

    bool advanceDelayedFusion(int64_t fusion_cutoff_ns) {
        auto& imu_buffer = runtime_.imu_buffer;
        auto& pending_measurements = runtime_.pending_measurements;

        while (imu_buffer.size() > 1 && imu_buffer[1].stamp_ns <= fusion_cutoff_ns) {
            const auto& interval_start = imu_buffer.front();
            const auto& interval_end = imu_buffer[1];
            const int64_t next_stamp_ns = interval_end.stamp_ns;

            while (!pending_measurements.empty() &&
                   pending_measurements.front().stamp_ns <= next_stamp_ns) {
                const auto pending = pending_measurements.front();
                pending_measurements.erase(pending_measurements.begin());

                if (pending.stamp_ns < runtime_.stamp_ns) {
                    continue;
                }

                if (!predictTo(pending.stamp_ns)) {
                    return false;
                }

                applyMeasurement(pending, interval_start, interval_end);
            }

            if (!predictTo(next_stamp_ns)) {
                return false;
            }

            imu_buffer.pop_front();
            updateOutputFromDelayedState();

            auto& measurement_keys = runtime_.measurement_keys;
            const auto expired = std::remove_if(
                measurement_keys.begin(), measurement_keys.end(), [this](const MeasurementKey& key) {
                    return key.stamp_ns < runtime_.stamp_ns;
                });
            measurement_keys.erase(expired, measurement_keys.end());
        }

        return true;
    }

    void updateOutputFromDelayedState() {
        const auto& state = runtime_.filter->state();
        const ESKF::Vector3 gyro_bias_rad_s = state.segment<3>(STATE_GYRO_BIAS_OFFSET);
        output_predictor_.setImuBiases(gyro_bias_rad_s, state.segment<3>(STATE_ACCEL_BIAS_OFFSET));

        if (!runtime_.height_initialized) {
            return;
        }

        const OutputPredictor::State delayed{
            runtime_.stamp_ns, state.segment<3>(STATE_POS_OFFSET),
            state.segment<3>(STATE_VEL_OFFSET), orientation()};
        output_predictor_.correct(delayed);

        if (delayed_odometry_) {
            const ESKF::Vector3 omega_body_rad_s =
                runtime_.imu_buffer.front().sample.head<3>() - gyro_bias_rad_s;
            delayed_odometry_->publish(makeOdometry(delayed, omega_body_rad_s));
        }
    }

    void submit(const PendingMeasurement& pending) {
        if (!runtime_.filter) {
            return;
        }

        if (pending.stamp_ns < runtime_.stamp_ns) {
            const char* sensor = "Optical flow";
            if (std::holds_alternative<LidarMeasurement>(pending.measurement)) {
                sensor = "LiDAR";
            } else if (std::holds_alternative<BarometerMeasurement>(pending.measurement)) {
                sensor = "Barometer";
            }

            const double past_horizon_ms =
                nanosecondsToMilliseconds(runtime_.stamp_ns - pending.stamp_ns);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), config_.frame_warning_interval_ms,
                                 "%s arrived %.1f ms past the fusion horizon", sensor,
                                 past_horizon_ms);
            return;
        }

        const MeasurementKey key{pending.stamp_ns, pending.measurement.index()};
        if (std::any_of(runtime_.measurement_keys.begin(), runtime_.measurement_keys.end(),
                        [&key](const MeasurementKey& entry) {
                            return entry.stamp_ns == key.stamp_ns &&
                                   entry.sensor_index == key.sensor_index;
                        })) {
            return;
        }

        const double measurement_lead_s =
            nanosecondsToSeconds(pending.stamp_ns - runtime_.latest_imu_stamp_ns);
        if (measurement_lead_s > config_.timing.max_imu_dt ||
            runtime_.pending_measurements.size() >= config_.timing.pending_measurement_capacity) {
            return;
        }

        const auto where = std::lower_bound(
            runtime_.pending_measurements.begin(), runtime_.pending_measurements.end(), pending,
            [](const PendingMeasurement& left, const PendingMeasurement& right) {
                if (left.stamp_ns != right.stamp_ns) {
                    return left.stamp_ns < right.stamp_ns;
                }
                return left.measurement.index() < right.measurement.index();
            });

        runtime_.pending_measurements.insert(where, pending);
        runtime_.measurement_keys.push_back(key);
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

    void onBarometer(const sensor_msgs::msg::FluidPressure& msg) {
        const double pressure_pa = msg.fluid_pressure;
        if (!frameMatches(msg.header.frame_id, config_.body_frame) || !std::isfinite(pressure_pa) ||
            pressure_pa <= 0.0 || !std::isfinite(msg.variance) || msg.variance < 0.0) {
            return;
        }

        const double pressure_ratio =
            std::pow(pressure_pa / kSeaLevelPressurePa, kPressureHeightExponent);
        const float pressure_height_m = kAtmosphericHeightScaleM * (1.0 - pressure_ratio);

        const double meters_per_pa =
            kAtmosphericHeightScaleM * kPressureHeightExponent * pressure_ratio / pressure_pa;
        const double variance_m2 = msg.variance * meters_per_pa * meters_per_pa;
        const float effective_variance_m2 =
            std::max(config_.barometer.variance_m2, static_cast<float>(variance_m2));

        if (!std::isfinite(pressure_height_m) || !std::isfinite(variance_m2) ||
            !std::isfinite(effective_variance_m2)) {
            return;
        }

        submit({rclcpp::Time(msg.header.stamp).nanoseconds(),
                BarometerMeasurement{pressure_height_m, effective_variance_m2}});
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

    void applyMeasurement(const PendingMeasurement& pending, const TimedImu& interval_start,
                          const TimedImu& interval_end) {
        if (const auto* flow = std::get_if<OpticalFlowMeasurement>(&pending.measurement)) {
            const auto interval_ns = interval_end.stamp_ns - interval_start.stamp_ns;
            const auto offset_ns = pending.stamp_ns - interval_start.stamp_ns;
            const auto fraction =
                static_cast<ESKF::Scalar>(offset_ns) / static_cast<ESKF::Scalar>(interval_ns);

            const ESKF::Imu imu_at_stamp =
                interval_start.sample + fraction * (interval_end.sample - interval_start.sample);
            applyMeasurement(*flow, imu_at_stamp);
        } else if (const auto* barometer =
                       std::get_if<BarometerMeasurement>(&pending.measurement)) {
            applyMeasurement(*barometer);
        } else {
            applyMeasurement(std::get<LidarMeasurement>(pending.measurement));
        }
    }

    template <int N>
    void publishFilterUpdate(uint8_t sensor, bool accepted,
                             const ESKF::UpdateDiagnostics<N>& diagnostics,
                             const ESKF::Vector3& previous_position_world_m) {
        if (!diagnostics.residual || filter_updates_->get_subscription_count() == 0) {
            return;
        }

        FilterUpdate msg;
        msg.header.stamp = rclcpp::Time(runtime_.stamp_ns);
        msg.header.frame_id = config_.odom_frame;
        msg.sensor = sensor;
        msg.accepted = accepted;

        const auto& residual = *diagnostics.residual;
        msg.residual.assign(residual.data(), residual.data() + residual.size());
        if (diagnostics.kalman_gain) {
            const auto& K = *diagnostics.kalman_gain;
            msg.kalman_gain.assign(K.data(), K.data() + K.size());
        }

        const ESKF::Vector3 correction_world_m =
            runtime_.filter->state().segment<3>(STATE_POS_OFFSET) - previous_position_world_m;
        std::copy_n(correction_world_m.data(), 3, msg.position_correction_world_m.begin());

        filter_updates_->publish(msg);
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
            const ESKF::Vector3 previous_position_world_m =
                runtime_.filter->state().segment<3>(STATE_POS_OFFSET);
            ESKF::UpdateDiagnostics<1> diagnostics;
            const bool accepted = runtime_.filter->updateLidar(
                measurement.range, config_.lidar.variance, config_.lidar.offset,
                config_.lidar.nis_threshold, &diagnostics);

            publishFilterUpdate(FilterUpdate::LIDAR, accepted, diagnostics, previous_position_world_m);
        }
    }

    void applyMeasurement(const BarometerMeasurement& measurement) {
        if (!runtime_.height_initialized) {
            return;
        }

        if (runtime_.barometer_reference_samples < kBarometerReferenceSamples) {
            const float offset_m =
                runtime_.filter->state()(STATE_POS_OFFSET + 2) - measurement.pressure_height_m;
            ++runtime_.barometer_reference_samples;
            runtime_.barometer_height_offset_m +=
                (offset_m - runtime_.barometer_height_offset_m) /
                static_cast<float>(runtime_.barometer_reference_samples);
            return;
        }

        const float height_odom_m =
            measurement.pressure_height_m + runtime_.barometer_height_offset_m;
        const ESKF::Vector3 previous_position_world_m =
            runtime_.filter->state().segment<3>(STATE_POS_OFFSET);
        ESKF::UpdateDiagnostics<1> diagnostics;
        const bool accepted = runtime_.filter->updateBarometer(
            height_odom_m, measurement.variance_m2, config_.barometer.nis_threshold, &diagnostics);

        publishFilterUpdate(FilterUpdate::BAROMETER, accepted, diagnostics, previous_position_world_m);

        if (accepted && !runtime_.barometer_fused) {
            runtime_.barometer_fused = true;
            RCLCPP_INFO(get_logger(), "ESKF is fusing barometer height");
        }
    }

    void applyMeasurement(const OpticalFlowMeasurement& measurement,
                          const ESKF::Imu& imu_at_stamp) {
        if (runtime_.height_initialized) {
            ++runtime_.flow_attempts;

            ESKF::MeasurementCovariance<2> covariance = measurement.covariance;
            covariance.diagonal().array() += config_.flow.model_variance;

            const ESKF::Vector3 previous_position_world_m =
                runtime_.filter->state().segment<3>(STATE_POS_OFFSET);
            ESKF::UpdateDiagnostics<2> diagnostics;
            const bool accepted = runtime_.filter->updateOpticalFlow(
                measurement.normalized_flow, imu_at_stamp, config_.flow.camera_to_body,
                config_.flow.camera_offset, covariance, config_.flow.nis_threshold, &diagnostics);

            runtime_.flow_accepted += accepted;
            publishFilterUpdate(FilterUpdate::OPTICAL_FLOW, accepted, diagnostics,
                                previous_position_world_m);

            if (runtime_.flow_attempts % 50 == 0) {
                RCLCPP_INFO(get_logger(), "Flow accepted %zu/%zu at %.3f sim s",
                            runtime_.flow_accepted, runtime_.flow_attempts,
                            nanosecondsToSeconds(runtime_.stamp_ns));
            }
        }
    }

    void publish() {
        if (!runtime_.height_initialized) {
            return;
        }

        const auto& state = runtime_.filter->state();
        odometry_->publish(
            makeOdometry(output_predictor_.latest(),
                         runtime_.latest_imu.head<3>() - state.segment<3>(STATE_GYRO_BIAS_OFFSET)));
    }

    nav_msgs::msg::Odometry makeOdometry(const OutputPredictor::State& output,
                                         const ESKF::Vector3& omega_body_rad_s) const {
        const auto& q = output.orientation_world_body;

        nav_msgs::msg::Odometry msg;
        msg.header.stamp = rclcpp::Time(output.stamp_ns);
        msg.header.frame_id = config_.odom_frame;
        msg.child_frame_id = config_.body_frame;

        msg.pose.pose.position.x = output.position_world.x();
        msg.pose.pose.position.y = output.position_world.y();
        msg.pose.pose.position.z = output.position_world.z();

        msg.pose.pose.orientation.w = q.w();
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();

        // Odometry twist is in child_frame_id; ESKF velocity is in odom.
        const ESKF::Vector3 velocity = q.conjugate() * output.velocity_world;
        msg.twist.twist.linear.x = velocity.x();
        msg.twist.twist.linear.y = velocity.y();
        msg.twist.twist.linear.z = velocity.z();

        msg.twist.twist.angular.x = omega_body_rad_s.x();
        msg.twist.twist.angular.y = omega_body_rad_s.y();
        msg.twist.twist.angular.z = omega_body_rad_s.z();

        return msg;
    }

    const NodeConfig config_;
    OutputPredictor output_predictor_;

    RuntimeState runtime_;
    InitializationMode initialization_mode_ = InitializationMode::WaitForStationary;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr delayed_odometry_;
    rclcpp::Publisher<FilterUpdate>::SharedPtr filter_updates_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr barometer_subscription_;
    rclcpp::Subscription<vehicle_interfaces::msg::OpticalFlow>::SharedPtr flow_subscription_;
};
} // namespace vehicle_localization

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    try {
        rclcpp::spin(std::make_shared<vehicle_localization::INSNode>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("ins_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
