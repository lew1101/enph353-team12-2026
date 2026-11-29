import casadi as ca

from ..geometry.quaternion import quat2rotmat, quatexp, quatmul, quatnormalize
from ..state import IMU, State, dt, g, u, x


def nominal_model() -> ca.Function:
    p = x[State.POS]
    v = x[State.VEL]
    q = x[State.QUAT]
    bw = x[State.GYRO_BIAS]
    ba = x[State.ACCEL_BIAS]
    hg = x[State.GND_HEIGHT]

    w_meas = u[IMU.GYRO]
    a_meas = u[IMU.ACCEL]

    w_nom = w_meas - bw
    a_nom = a_meas - ba

    q_mid = quatmul(q, quatexp(w_nom * dt / 2))
    q_next = quatnormalize(quatmul(q, quatexp(w_nom * dt)))

    a_world_mid = quat2rotmat(q_mid) @ a_nom + g

    x_next = ca.vertcat(
        p + v * dt + 0.5 * a_world_mid * dt**2,
        v + a_world_mid * dt,
        q_next,
        bw,
        ba,
        hg,
    )

    return ca.Function(
        "nominal_propagate",
        [x, u, g, dt],
        [x_next],
        ["x", "u", "g", "dt"],
        ["x_next"],
    )
