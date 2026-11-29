#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

#include "vehicle_localization/eskf.hpp"

namespace vehicle_localization {

class OutputPredictor {
    using Scalar = ESKF::Scalar;
    using Quaternion = Eigen::Quaternion<Scalar>;
    using AngleAxis = Eigen::AngleAxis<Scalar>;

  public:
    struct Config {
        ESKF::Scalar velocity_tau_s;
        ESKF::Scalar position_tau_s;
        ESKF::Vector3 gravity;
        ESKF::Scalar attitude_tau_s = 0.08f;
    };

    struct State {
        int64_t stamp_ns;
        ESKF::Vector3 position_world;
        ESKF::Vector3 velocity_world;
        Quaternion orientation_world_body;
    };

    OutputPredictor(const Config& config);

    void reset(const State& initial);
    void clear();
    void setImuBiases(const ESKF::Vector3& gyro_bias_body, const ESKF::Vector3& accel_bias_body);
    void propagate(int64_t stamp_ns, const ESKF::Imu& measured_imu);
    void correct(const State& delayed);

    const State& latest() const;
    std::size_t unavailableHistoryCount() const { return unavailable_history_count_; }

  private:
    struct ImuInterval {
        int64_t end_stamp_ns;
        ESKF::Imu sample;
    };

    void integrate(State& state, int64_t stamp_ns, const ESKF::Imu& measured_imu) const;

    Config config_;

    std::optional<State> output_;
    std::deque<ImuInterval> imu_history_;
    int64_t history_start_stamp_ns_ = 0;

    ESKF::Vector3 gyro_bias_body_ = ESKF::Vector3::Zero();
    ESKF::Vector3 accel_bias_body_ = ESKF::Vector3::Zero();

    std::optional<int64_t> last_correction_stamp_ns_;

    std::size_t unavailable_history_count_ = 0;
};

} // namespace vehicle_localization
