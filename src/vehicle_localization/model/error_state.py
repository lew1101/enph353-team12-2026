import casadi as ca

from .geometry.quaternion import quatconj, quatexp, quatlog, quatmul
from .nominal import nominal_model
from .state import ErrorState, ProcessNoise, State, dt, dx, g, u, x


def boxplus(x: ca.SX, dx: ca.SX) -> ca.SX:
    """Apply a 16D error-state perturbation to a 17D nominal state."""
    assert x.shape == (State.DIM, 1)
    assert dx.shape == (ErrorState.DIM, 1)

    return ca.vertcat(
        x[State.POS] + dx[ErrorState.POS],
        x[State.VEL] + dx[ErrorState.VEL],
        quatmul(x[State.QUAT], quatexp(dx[ErrorState.ATT])),
        x[State.GYRO_BIAS] + dx[ErrorState.GYRO_BIAS],
        x[State.ACCEL_BIAS] + dx[ErrorState.ACCEL_BIAS],
        x[State.GND_HEIGHT] + dx[ErrorState.GND_HEIGHT],
    )


def boxminus(x1: ca.SX, x2: ca.SX) -> ca.SX:
    """Compute the 16D error between two 17D nominal states."""
    assert x1.shape == (State.DIM, 1)
    assert x2.shape == (State.DIM, 1)

    return ca.vertcat(
        x1[State.POS] - x2[State.POS],
        x1[State.VEL] - x2[State.VEL],
        quatlog(quatmul(quatconj(x2[State.QUAT]), x1[State.QUAT])),
        x1[State.GYRO_BIAS] - x2[State.GYRO_BIAS],
        x1[State.ACCEL_BIAS] - x2[State.ACCEL_BIAS],
        x1[State.GND_HEIGHT] - x2[State.GND_HEIGHT],
    )


def error_nominal_model() -> ca.Function:
    # Nominal propagation
    propogate = nominal_model()
    x_next = propogate(x, u, g, dt)

    # State-transition Jacobian
    x_perturbed_next = propogate(boxplus(x, dx), u, g, dt)
    dx_next = boxminus(x_perturbed_next, x_next)

    F = ca.substitute(
        ca.jacobian(dx_next, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )

    # Process noise
    n = ca.SX.sym("n", ProcessNoise.DIM)

    n_imu = n[ProcessNoise.IMU]
    n_bw = n[ProcessNoise.GYRO_BIAS]
    n_ba = n[ProcessNoise.ACCEL_BIAS]
    n_hg = n[ProcessNoise.GND_HEIGHT]

    # Noise-input Jacobian
    x_noisy_next = propogate(x, u - n_imu, g, dt)

    # Bias random-walk increments
    x_noisy_next = ca.vertcat(
        x_noisy_next[State.POS],
        x_noisy_next[State.VEL],
        x_noisy_next[State.QUAT],
        x_noisy_next[State.GYRO_BIAS] + n_bw,
        x_noisy_next[State.ACCEL_BIAS] + n_ba,
        x_noisy_next[State.GND_HEIGHT] + n_hg,
    )

    dx_noisy_next = boxminus(x_noisy_next, x_next)

    G = ca.substitute(
        ca.jacobian(dx_noisy_next, n),
        n,
        ca.SX.zeros(ProcessNoise.DIM, 1),
    )

    return ca.Function(
        "error_state_jacobians",
        [x, u, g, dt],
        [F, G],
        ["x", "u", "g", "dt"],
        ["F", "G"],
    )
