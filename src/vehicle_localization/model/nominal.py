import casadi as ca

from .quaternion import quat2rot, quatexp, quatmul


def nominal_model() -> ca.Function:
    # Parameters
    g = ca.SX.sym("g", 3)
    dt = ca.SX.sym("dt")

    # Nominal States
    p = ca.SX.sym("p", 3)  # position
    v = ca.SX.sym("v", 3)  # velocity
    q = ca.SX.sym("q", 4)  # quaternion
    bw = ca.SX.sym("bw", 3)  # gyro bias
    ba = ca.SX.sym("ba", 3)  # accel bias

    x = ca.vertcat(p, v, q, bw, ba)

    # Nominal Update
    w_meas = ca.SX.sym("w_meas", 3)  # gyro meas
    a_meas = ca.SX.sym("a_meas", 3)  # accel bias

    u = ca.vertcat(w_meas, a_meas)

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
