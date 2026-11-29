import casadi as ca

from ..geometry.quaternion import quat2rotmat, quatconj, quatexp, quatlog, quatmul
from ..geometry.so3 import right_jacobian, skewsym
from ..state import IMU, ErrorState, ProcessNoise, State, dt, dx, n, u, x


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


def error_state_model() -> ca.Function:
    # Nominal state
    q = x[State.QUAT]
    bw = x[State.GYRO_BIAS]
    ba = x[State.ACCEL_BIAS]

    dp = dx[ErrorState.POS]
    dv = dx[ErrorState.VEL]
    dtheta = dx[ErrorState.ATT]
    dbw = dx[ErrorState.GYRO_BIAS]
    dba = dx[ErrorState.ACCEL_BIAS]
    dhg = dx[ErrorState.GND_HEIGHT]

    nw = n[ProcessNoise.GYRO]
    na = n[ProcessNoise.ACCEL]
    nbw = n[ProcessNoise.GYRO_BIAS]
    nba = n[ProcessNoise.ACCEL_BIAS]
    nhg = n[ProcessNoise.GND_HEIGHT]

    # Bias-corrected IMU measurements
    w_nom = u[IMU.GYRO] - bw
    a_nom = u[IMU.ACCEL] - ba

    phi = w_nom * dt

    # Midpoint rotation
    q_mid = quatmul(q, quatexp(phi / 2))
    R_mid = quat2rotmat(q_mid)

    # SO(3) Jacobians
    R_half_inv = quat2rotmat(quatexp(-phi / 2))
    R_full_inv = quat2rotmat(quatexp(-phi))

    Jr_half = right_jacobian(phi / 2)
    Jr_full = right_jacobian(phi)

    # Midpoint attitude error
    dtheta_mid = R_half_inv @ dtheta - Jr_half @ (dbw + nw) * dt / 2

    # World-frame acceleration error
    da_world = -R_mid @ (skewsym(a_nom) @ dtheta_mid + dba + na)

    # Error-state propagation
    dx_next = ca.vertcat(
        dp + dv * dt + 0.5 * da_world * dt**2,
        dv + da_world * dt,
        R_full_inv @ dtheta - Jr_full @ (dbw + nw) * dt,
        dbw + nbw,
        dba + nba,
        dhg + nhg,
    )

    # Jacobians
    F = ca.jacobian(dx_next, dx)
    G = ca.jacobian(dx_next, n)

    return ca.Function(
        "error_state_jacobians",
        [x, u, dt],
        [ca.densify(F), ca.densify(G)],
        ["x", "u", "dt"],
        ["F", "G"],
    )
