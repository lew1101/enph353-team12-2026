#pragma once

#include <Eigen/Core>
#include <limits>
#include <optional>

#include "vehicle_localization/state_indices.h"

namespace vehicle_localization {

class ESKF {
  public:
    // Must match codegen/state.py and the generated CasADi scalar type.
    using Scalar = float;

    // Nominal state: [p(3), v(3), q_wxyz(4), gyro_bias(3), accel_bias(3), ground_height(1)]
    // Error state:   [dp(3), dv(3), dtheta(3), db_g(3), db_a(3), dh(1)]
    // IMU:           [gyro(3), accel(3)]
    using State = Eigen::Matrix<Scalar, STATE_DIM, 1>;
    using ErrorState = Eigen::Matrix<Scalar, ERROR_STATE_DIM, 1>;
    using Imu = Eigen::Matrix<Scalar, IMU_DIM, 1>;

    using ErrorStateCovariance = Eigen::Matrix<Scalar, ERROR_STATE_DIM, ERROR_STATE_DIM>;
    using ProcessNoiseCovariance = Eigen::Matrix<Scalar, PROCESS_NOISE_DIM, PROCESS_NOISE_DIM>;

    template <int N> using Measurement = Eigen::Matrix<Scalar, N, 1>;
    template <int N> using Innovation = Eigen::Matrix<Scalar, N, 1>;
    template <int N> using MeasurementJacobian = Eigen::Matrix<Scalar, N, ERROR_STATE_DIM>;
    template <int N> using MeasurementCovariance = Eigen::Matrix<Scalar, N, N>;

    template <int N> struct UpdateDiagnostics {
        std::optional<Innovation<N>> residual;
        std::optional<Eigen::Matrix<Scalar, ERROR_STATE_DIM, N>> kalman_gain;
    };

    using Rotation3 = Eigen::Matrix<Scalar, 3, 3>;
    using Vector3 = Eigen::Matrix<Scalar, 3, 1>;

    // initial_state must contain a unit quaternion; initial_covariance must be
    // symmetric positive semidefinite. Q describes the noise vector in codegen:
    // sampled gyro/accel noise, followed by per-step bias/ground-height increments.
    // Convert continuous-time noise densities to these variances for the timestep.
    ESKF(const State& initial_state, const ErrorStateCovariance& initial_covariance,
         const ProcessNoiseCovariance& process_noise)
        : x_{initial_state}, P_{initial_covariance}, Q_{process_noise} {}

    ~ESKF() = default;

    ESKF(const ESKF&) = delete;
    ESKF& operator=(const ESKF&) = delete;
    ESKF(ESKF&&) = delete;
    ESKF& operator=(ESKF&&) = delete;

    // Initialize altitude and propagate uncertainty atomically; Q is preserved.
    bool initializeHeight(Scalar range, Scalar variance, const Vector3& lidar_offset);

    bool predict(const Imu& imu, const Vector3& gravity, Scalar dt);

    // Positive-definite measurement covariance and valid mounting rotations are
    // caller contracts. An infinite NIS threshold disables innovation gating.
    bool updateLidar(Scalar measured_range, Scalar variance,
                     const Vector3& r_body_lidar = Vector3::Zero(),
                     Scalar nis_threshold = std::numeric_limits<Scalar>::infinity(),
                     UpdateDiagnostics<1>* diagnostics = nullptr);

    bool updateBarometer(Scalar height_odom_m, Scalar variance_m2,
                         Scalar nis_threshold = std::numeric_limits<Scalar>::infinity(),
                         UpdateDiagnostics<1>* diagnostics = nullptr);
                         
    // measured is normalized image-center flow (1/s); R_BC maps camera to body.
    bool updateOpticalFlow(const Measurement<2>& measured, const Imu& imu, const Rotation3& R_BC,
                           const Vector3& r_BC, const MeasurementCovariance<2>& R,
                           Scalar nis_threshold = std::numeric_limits<Scalar>::infinity(),
                           UpdateDiagnostics<2>* diagnostics = nullptr);

    inline void setProcessNoise(const ProcessNoiseCovariance& process_noise) { Q_ = process_noise; }
    inline const State& state() const { return x_; }
    inline const ErrorStateCovariance& covariance() const { return P_; }

  private:
    template <int N>
    bool correct(const Innovation<N>& innovation, const MeasurementJacobian<N>& H,
                 const MeasurementCovariance<N>& R, Scalar nis_threshold,
                 UpdateDiagnostics<N>* diagnostics, bool allow_noise_inflation = false);

    State x_;
    ErrorStateCovariance P_;
    ProcessNoiseCovariance Q_;
};

} // namespace vehicle_localization
