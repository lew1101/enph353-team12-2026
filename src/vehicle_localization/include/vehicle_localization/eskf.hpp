#pragma once

#include <Eigen/Core>

namespace vehicle_localization {

class ESKF {
  public:
    // Must match codegen/state.py and the generated CasADi scalar type.
    using Scalar = float;

    static constexpr int STATE_DIM = 17;
    static constexpr int ERROR_DIM = 16;
    static constexpr int NOISE_DIM = 13;
    static constexpr int IMU_DIM = 6;

    // Nominal state: [p(3), v(3), q_wxyz(4), gyro_bias(3), accel_bias(3), ground_height(1)]
    // Error state:   [dp(3), dv(3), dtheta(3), db_g(3), db_a(3), dh(1)]
    // IMU:           [gyro(3), accel(3)]
    using State = Eigen::Matrix<Scalar, STATE_DIM, 1>;
    using ErrorState = Eigen::Matrix<Scalar, ERROR_DIM, 1>;
    using Covariance = Eigen::Matrix<Scalar, ERROR_DIM, ERROR_DIM>;
    using NoiseCovariance = Eigen::Matrix<Scalar, NOISE_DIM, NOISE_DIM>;
    using Imu = Eigen::Matrix<Scalar, IMU_DIM, 1>;
    using Rotation3 = Eigen::Matrix<Scalar, 3, 3>;
    using Vector3 = Eigen::Matrix<Scalar, 3, 1>;

    using LidarJacobian = Eigen::Matrix<Scalar, 1, ERROR_DIM>;
    using Flow = Eigen::Matrix<Scalar, 2, 1>;
    using FlowJacobian = Eigen::Matrix<Scalar, 2, ERROR_DIM>;
    using FlowCovariance = Eigen::Matrix<Scalar, 2, 2>;

    ESKF(const State& initial_state, const Covariance& initial_covariance,
         const NoiseCovariance& process_noise)
        : x_{initial_state}, P_{initial_covariance}, Q_{process_noise} {}

    ~ESKF() = default;

    ESKF(const ESKF&) = delete;
    ESKF& operator=(const ESKF&) = delete;
    ESKF(ESKF&&) = delete;
    ESKF& operator=(ESKF&&) = delete;

    bool predict(const Imu& imu, const Vector3& gravity, Scalar dt);
    bool updateLidar(Scalar measured_range, Scalar variance);
    bool updateOpticalFlow(const Flow& measured, const Imu& imu, const Rotation3& R_BC,
                           const Vector3& r_BC, const FlowCovariance& R);

    inline void setProcessNoise(const NoiseCovariance& process_noise) { Q_ = process_noise; }
    inline const State& state() const { return x_; }
    inline const Covariance& covariance() const { return P_; }

  private:
    template <int MEAS_DIM>
    bool correct(const Eigen::Matrix<Scalar, MEAS_DIM, 1>& innovation,
                 const Eigen::Matrix<Scalar, MEAS_DIM, ERROR_DIM>& H,
                 const Eigen::Matrix<Scalar, MEAS_DIM, MEAS_DIM>& R);

    void injectError(const ErrorState& dx);
    void normalizeQuaternion();

    State x_;
    Covariance P_;
    NoiseCovariance Q_;
};

} // namespace vehicle_localization
