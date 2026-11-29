#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

#include "vehicle_localization/output_predictor.hpp"

namespace vehicle_localization {
namespace {
constexpr std::size_t kMaxHistorySamples = 512;
constexpr double kSecondsPerNanosecond = 1e-9;

float secondsBetween(int64_t newer_ns, int64_t older_ns) {
    const auto elapsed_ns = static_cast<uint64_t>(newer_ns) - static_cast<uint64_t>(older_ns);
    return static_cast<float>(elapsed_ns * kSecondsPerNanosecond);
}

float trackingGain(float dt_s, float tau_s) {
    return -std::expm1(-dt_s / tau_s);
}

bool validState(const OutputPredictor::State& state) {
    const float orientation_norm = state.orientation_world_body.norm();
    return state.position_world.allFinite() && state.velocity_world.allFinite() &&
           std::isfinite(orientation_norm) && orientation_norm > 0.0f;
}
} // namespace

OutputPredictor::OutputPredictor(const Config& config) : config_(config) {
    if (!std::isfinite(config.velocity_tau_s) || config.velocity_tau_s <= 0.0f ||
        !std::isfinite(config.position_tau_s) || config.position_tau_s <= 0.0f ||
        !std::isfinite(config.attitude_tau_s) || config.attitude_tau_s <= 0.0f ||
        !config.gravity.allFinite()) {
        throw std::invalid_argument("Invalid output predictor time constants or gravity");
    }
}

void OutputPredictor::clear() {
    output_.reset();
    imu_history_.clear();
    history_start_stamp_ns_ = 0;
    gyro_bias_body_.setZero();
    accel_bias_body_.setZero();
    last_correction_stamp_ns_.reset();
}

void OutputPredictor::reset(const State& initial) {
    if (!validState(initial)) {
        throw std::invalid_argument("Invalid initial output state");
    }

    clear();
    output_ = initial;
    output_->orientation_world_body.normalize();
    history_start_stamp_ns_ = initial.stamp_ns;
}

void OutputPredictor::setImuBiases(const ESKF::Vector3& gyro_bias_body,
                                   const ESKF::Vector3& accel_bias_body) {
    if (!gyro_bias_body.allFinite() || !accel_bias_body.allFinite()) {
        throw std::invalid_argument("Invalid output predictor IMU biases");
    }

    gyro_bias_body_ = gyro_bias_body;
    accel_bias_body_ = accel_bias_body;
}

const OutputPredictor::State& OutputPredictor::latest() const {
    if (!output_) {
        throw std::logic_error("Output predictor has no state");
    }

    return *output_;
}

void OutputPredictor::integrate(State& state, int64_t stamp_ns,
                                const ESKF::Imu& measured_imu) const {
    const Scalar dt_s = secondsBetween(stamp_ns, state.stamp_ns);
    const ESKF::Vector3 angular_velocity_body = measured_imu.head<3>() - gyro_bias_body_;
    const ESKF::Vector3 specific_force_body = measured_imu.tail<3>() - accel_bias_body_;

    const Scalar angular_speed = angular_velocity_body.norm();
    const ESKF::Vector3 axis =
        angular_speed > Scalar{0} ? angular_velocity_body.normalized() : ESKF::Vector3::UnitZ();
    const Scalar rotation_angle = angular_speed * dt_s;
    const Quaternion half_rotation{AngleAxis{Scalar{0.5} * rotation_angle, axis}};
    const Quaternion full_rotation{AngleAxis{rotation_angle, axis}};

    const Quaternion midpoint_orientation = state.orientation_world_body * half_rotation;
    const ESKF::Vector3 acceleration_world =
        midpoint_orientation * specific_force_body + config_.gravity;

    state.position_world +=
        state.velocity_world * dt_s + Scalar{0.5} * acceleration_world * dt_s * dt_s;
    state.velocity_world += acceleration_world * dt_s;
    state.orientation_world_body = (state.orientation_world_body * full_rotation).normalized();
    state.stamp_ns = stamp_ns;
}

void OutputPredictor::propagate(int64_t stamp_ns, const ESKF::Imu& measured_imu) {
    State output = latest();
    if (stamp_ns <= output.stamp_ns || !measured_imu.allFinite()) {
        throw std::invalid_argument("Invalid output predictor IMU sample or timestamp");
    }

    integrate(output, stamp_ns, measured_imu);
    if (!validState(output)) {
        throw std::runtime_error("Output predictor propagation produced an invalid state");
    }

    imu_history_.push_back({stamp_ns, measured_imu});
    if (imu_history_.size() > kMaxHistorySamples) {
        history_start_stamp_ns_ = imu_history_.front().end_stamp_ns;
        imu_history_.pop_front();
    }
    output_ = output;
}

void OutputPredictor::correct(const State& delayed) {
    if (!validState(delayed)) {
        throw std::invalid_argument("Invalid delayed output tracking state");
    }
    if (last_correction_stamp_ns_ && delayed.stamp_ns <= *last_correction_stamp_ns_) {
        throw std::invalid_argument("Output predictor correction timestamps must increase");
    }
    if (!output_ || delayed.stamp_ns < history_start_stamp_ns_ ||
        delayed.stamp_ns > output_->stamp_ns) {
        ++unavailable_history_count_;
        return;
    }

    State reference = delayed;
    reference.orientation_world_body.normalize();
    for (const auto& interval : imu_history_) {
        if (interval.end_stamp_ns > reference.stamp_ns) {
            integrate(reference, interval.end_stamp_ns, interval.sample);
        }
    }

    State output = reference;
    if (last_correction_stamp_ns_) {
        const Scalar dt_s = secondsBetween(delayed.stamp_ns, *last_correction_stamp_ns_);
        const Scalar attitude_gain = trackingGain(dt_s, config_.attitude_tau_s);
        const Scalar velocity_gain = trackingGain(dt_s, config_.velocity_tau_s);
        const Scalar position_gain = trackingGain(dt_s, config_.position_tau_s);

        output = *output_;
        output.orientation_world_body =
            output.orientation_world_body.slerp(attitude_gain, reference.orientation_world_body)
                .normalized();
        output.velocity_world += velocity_gain * (reference.velocity_world - output.velocity_world);
        output.position_world += position_gain * (reference.position_world - output.position_world);
    }
    if (!validState(reference) || !validState(output)) {
        throw std::runtime_error("Output predictor feedback produced an invalid state");
    }

    output_ = output;
    last_correction_stamp_ns_ = delayed.stamp_ns;
    history_start_stamp_ns_ = delayed.stamp_ns;
    while (!imu_history_.empty() && imu_history_.front().end_stamp_ns <= delayed.stamp_ns) {
        imu_history_.pop_front();
    }
}

} // namespace vehicle_localization
