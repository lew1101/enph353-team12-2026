#include <cmath>
#include <type_traits>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "vehicle_localization/eskf.hpp"
#include "vehicle_localization/state_indices.h"

#include "eskf_codegen.h"
#include "measurements_codegen.h"

namespace vehicle_localization {
static_assert(std::is_same_v<ESKF::Scalar, casadi_real>,
              "Eigen and CasADi scalar types must match");

static constexpr ESKF::Scalar ESKF_EPS{1e-4};

bool ESKF::initializeHeight(Scalar range, Scalar variance, const Vector3& lidar_offset) {
    static_assert(height_initialize_SZ_IW == 0);
    static_assert(height_initialize_SZ_W == 0);

    if (!std::isfinite(range) || range <= Scalar(0) || !std::isfinite(variance) ||
        variance <= Scalar(0) || !lidar_offset.allFinite() || !x_.allFinite() || !P_.allFinite() ||
        std::abs(x_.segment<4>(STATE_QUAT_OFFSET).squaredNorm() - Scalar(1)) > ESKF_EPS) {
        return false;
    }

    State initialized;
    ErrorStateCovariance J;
    ErrorState L;

    const casadi_real* args[]{x_.data(), &range, lidar_offset.data()};
    casadi_real* results[]{initialized.data(), J.data(), L.data()};

    if (height_initialize(args, results, nullptr, nullptr, 0) != 0 || !initialized.allFinite() ||
        !J.allFinite() || !L.allFinite()) {
        return false;
    }

    // P+ = J*P-*J^T + L*sigma*L^T
    ErrorStateCovariance next_P = J * P_ * J.transpose() + L * variance * L.transpose();
    next_P = (Scalar(0.5) * next_P + Scalar(0.5) * next_P.transpose()).eval();

    if (!next_P.allFinite()) {
        return false;
    }

    x_ = initialized;
    P_ = next_P;

    return true;
}

bool ESKF::predict(const Imu& imu, const Vector3& gravity, Scalar dt) {
    static_assert(nominal_propagate_SZ_IW == 0);
    static_assert(nominal_propagate_SZ_W == 0);
    static_assert(error_state_jacobians_SZ_IW == 0);
    static_assert(error_state_jacobians_SZ_W == 0);

    using ErrorStateJacobian = Eigen::Matrix<Scalar, ERROR_STATE_DIM, ERROR_STATE_DIM>;
    using ProcessNoiseJacobian = Eigen::Matrix<Scalar, ERROR_STATE_DIM, PROCESS_NOISE_DIM>;

    if (!std::isfinite(dt) || dt <= Scalar(0) || !imu.allFinite() || !gravity.allFinite()) {
        return false;
    }

    State next_x;
    ErrorStateJacobian F;
    ProcessNoiseJacobian G;

    const casadi_real* model_args[]{x_.data(), imu.data(), gravity.data(), &dt};
    casadi_real* model_res[]{next_x.data()};

    if (nominal_propagate(model_args, model_res, nullptr, nullptr, 0) != 0) {
        return false;
    }

    const casadi_real* jac_args[]{x_.data(), imu.data(), &dt};
    casadi_real* jac_results[]{F.data(), G.data()};

    if (error_state_jacobians(jac_args, jac_results, nullptr, nullptr, 0) != 0) {
        return false;
    }

    if (!next_x.allFinite() || !F.allFinite() || !G.allFinite()) {
        return false;
    }

    // P+ = F*P-*F^T + G*Q*G^T
    const ErrorStateCovariance next_P = F * P_ * F.transpose() + G * Q_ * G.transpose();
    if (!next_P.allFinite()) {
        return false;
    }

    x_ = next_x;
    P_ = (Scalar(0.5) * (next_P + next_P.transpose())).eval(); // enforce numerical symmetry.

    return true;
}

template <int N>
bool ESKF::correct(const Innovation<N>& innovation, const MeasurementJacobian<N>& H,
                   const MeasurementCovariance<N>& R, Scalar nis_threshold,
                   UpdateDiagnostics<N>* diagnostics, bool allow_noise_inflation) {
    static_assert(error_state_inject_SZ_IW == 0);
    static_assert(error_state_inject_SZ_W == 0);

    using InnovationCovariance = Eigen::Matrix<Scalar, N, N>;
    using ErrorStateJacobian = Eigen::Matrix<Scalar, ERROR_STATE_DIM, ERROR_STATE_DIM>;

    if (diagnostics && innovation.allFinite()) {
        diagnostics->residual = innovation;
    }

    // Assume R is symmetric positive definite by caller contract.
    if (!innovation.allFinite() || !H.allFinite() || !R.allFinite() || !x_.allFinite() ||
        !P_.allFinite() || std::isnan(nis_threshold) || nis_threshold < Scalar(0)) {
        return false;
    }

    constexpr Scalar kMaximumNoiseInflation = 1024.0f;
    const auto PHt = (P_ * H.transpose()).eval();
    Scalar noise_scale = 1.0f;
    MeasurementCovariance<N> effective_R;
    Eigen::LLT<InnovationCovariance> factor;

    while (true) {
        effective_R = noise_scale * R;
        InnovationCovariance S = H * PHt + effective_R;
        S = (Scalar(0.5) * (S + S.transpose())).eval();

        if (!S.allFinite()) {
            return false;
        }

        factor.compute(S);
        if (factor.info() != Eigen::Success) {
            return false;
        }
        if (!std::isfinite(nis_threshold)) {
            break;
        }

        const Innovation<N> whitened = factor.matrixL().solve(innovation);
        const Scalar nis = whitened.squaredNorm();
        if (!std::isfinite(nis)) {
            return false;
        }
        if (nis <= nis_threshold) {
            break;
        }

        if (!allow_noise_inflation || noise_scale >= kMaximumNoiseInflation) {
            return false;
        }

        noise_scale *= 4.0f;
    }

    // solve S * K^T = (P * H^T)^T using cholesky decomp
    const auto K = (factor.solve(PHt.transpose()).transpose()).eval();

    if (diagnostics && K.allFinite()) {
        diagnostics->kalman_gain = K;
    }

    const ErrorState dx = K * innovation;

    // Joseph form covariance update
    // P+ = (I - K*H)*P-*(I - K*H)^T + K*R*K^T
    const ErrorStateCovariance A = ErrorStateJacobian::Identity() - K * H;
    const ErrorStateCovariance corrected_P =
        A * P_ * A.transpose() + K * effective_R * K.transpose();

    if (!K.allFinite() || !dx.allFinite() || !corrected_P.allFinite()) {
        return false;
    }

    State next_x;
    ErrorStateJacobian G_reset;

    const casadi_real* args[]{x_.data(), dx.data()};
    casadi_real* results[]{next_x.data(), G_reset.data()};

    if (error_state_inject(args, results, nullptr, nullptr, 0) != 0 || !next_x.allFinite() ||
        !G_reset.allFinite()) {
        return false;
    }

    // Reset the corrected covariance around the injected nominal state.
    const auto next_P = (G_reset * corrected_P * G_reset.transpose()).eval();

    if (!next_P.allFinite()) {
        return false;
    }

    // Commit together so failed corrections leave the filter unchanged.
    x_ = next_x;
    P_ = (Scalar(0.5) * (next_P + next_P.transpose())).eval(); // enforce numerical symmetry

    return true;
}

bool ESKF::updateLidar(Scalar measured_range, Scalar variance, const Vector3& r_body_lidar,
                       Scalar nis_threshold, UpdateDiagnostics<1>* diagnostics) {
    static_assert(lidar_measurement_SZ_IW == 0);
    static_assert(lidar_measurement_SZ_W == 0);

    if (diagnostics) {
        *diagnostics = {};
    }
    if (!std::isfinite(measured_range) || measured_range <= Scalar(0) ||
        !r_body_lidar.allFinite()) {
        return false;
    }

    Measurement<1> predicted;
    MeasurementJacobian<1> H;

    const casadi_real* args[]{x_.data(), r_body_lidar.data()};
    casadi_real* results[]{predicted.data(), H.data()};

    if (lidar_measurement(args, results, nullptr, nullptr, 0) != 0 || !predicted.allFinite() ||
        predicted(0) <= Scalar(0)) {
        return false;
    }

    Innovation<1> innovation;
    MeasurementCovariance<1> R;

    innovation << measured_range - predicted(0);
    R << variance;

    return correct<1>(innovation, H, R, nis_threshold, diagnostics);
}

bool ESKF::updateBarometer(Scalar height_odom_m, Scalar variance_m2, Scalar nis_threshold,
                           UpdateDiagnostics<1>* diagnostics) {
    static_assert(barometer_measurement_SZ_IW == 0);
    static_assert(barometer_measurement_SZ_W == 0);

    if (diagnostics) {
        *diagnostics = {};
    }
    if (!std::isfinite(variance_m2) || variance_m2 <= Scalar{0}) {
        return false;
    }

    Measurement<1> predicted;
    MeasurementJacobian<1> H;
    const casadi_real* args[]{x_.data()};
    casadi_real* results[]{predicted.data(), H.data()};
    if (barometer_measurement(args, results, nullptr, nullptr, 0) != 0) {
        return false;
    }

    Innovation<1> innovation;
    innovation << height_odom_m - predicted(0);
    MeasurementCovariance<1> R;
    R << variance_m2;
    return correct<1>(innovation, H, R, nis_threshold, diagnostics);
}

bool ESKF::updateOpticalFlow(const Measurement<2>& measured, const Imu& imu, const Rotation3& R_BC,
                             const Vector3& r_BC, const MeasurementCovariance<2>& R,
                             Scalar nis_threshold, UpdateDiagnostics<2>* diagnostics) {
    static_assert(optical_flow_measurement_SZ_IW == 0);
    static_assert(optical_flow_measurement_SZ_W == 0);

    if (diagnostics) {
        *diagnostics = {};
    }
    if (!measured.allFinite() || !imu.allFinite() || !R_BC.allFinite() || !r_BC.allFinite()) {
        return false;
    }

    Measurement<2> predicted;
    MeasurementJacobian<2> H;
    Scalar depth;

    const casadi_real* args[]{x_.data(), imu.data(), R_BC.data(), r_BC.data()};
    casadi_real* results[]{predicted.data(), H.data(), &depth};

    if (optical_flow_measurement(args, results, nullptr, nullptr, 0) != 0 ||
        !predicted.allFinite() || !std::isfinite(depth) || depth <= Scalar(0)) {
        return false;
    }

    const Innovation<2> innovation = measured - predicted;
    return correct<2>(innovation, H, R, nis_threshold, diagnostics, true);
}

} // namespace vehicle_localization
