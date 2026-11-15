import casadi as ca

from .geometry.quaternion import quat2rot, quatexp, quatmul
from .state import a_meas, ba, bw, dt, g, p, q, u, v, w_meas, x


def nominal_model() -> ca.Function:
    w_nom = w_meas - bw
    a_nom = a_meas - ba

    q_mid = quatmul(q, quatexp(w_nom * dt / 2))
    q_next = quatmul(q, quatexp(w_nom * dt))

    a_world_mid = quat2rot(q_mid) @ a_nom + g

    x_next = ca.vertcat(
        p + v * dt + 0.5 * a_world_mid * dt**2,
        v + a_world_mid * dt,
        q_next,
        bw,
        ba,
    )

    return ca.Function(
        "nominal_propagate",
        [x, u, g, dt],
        [x_next],
        ["x", "u", "g", "dt"],
        ["x_next"],
    )
