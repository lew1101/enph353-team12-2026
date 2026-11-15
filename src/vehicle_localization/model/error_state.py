import casadi as ca

from .geometry.quaternion import quatconj, quatexp, quatlog, quatmul
from .nominal import nominal_model
from .state import dt, g, u, x


def boxplus(x: ca.SX, dx: ca.SX) -> ca.SX:
    """Apply a 15D error-state perturbation to a 16D nominal state."""
    assert x.shape == (16, 1)
    assert dx.shape == (15, 1)

    return ca.vertcat(
        x[0:6] + dx[0:6],
        quatmul(x[6:10], quatexp(dx[6:9])),
        x[10:16] + dx[9:15],
    )


def boxminus(x1: ca.SX, x2: ca.SX) -> ca.SX:
    """Compute the 15D error between two nominal states."""
    assert x1.shape == (16, 1)
    assert x2.shape == (16, 1)

    return ca.vertcat(
        x1[0:6] - x2[0:6],
        quatlog(quatmul(quatconj(x2[6:10]), x1[6:10])),
        x1[10:16] - x2[10:16],
    )


def error_nominal_model() -> ca.Function:
    # Error state
    dx = ca.SX.sym("dx", 15)

    # Nominal propagation
    propogate = nominal_model()
    x_next = propogate(x, u, g, dt)

    # State-transition Jacobian
    x_perturbed_next = propogate(boxplus(x, dx), u, g, dt)
    dx_next = boxminus(x_perturbed_next, x_next)

    F = ca.substitute(
        ca.jacobian(dx_next, dx),
        dx,
        ca.SX.zeros(15, 1),
    )

    # Process noise
    n = ca.SX.sym("n", 12)

    n_imu = n[0:6]
    n_bw = n[6:9]
    n_ba = n[9:12]

    # Noise-input Jacobian
    x_noisy_next = propogate(x, u - n_imu, g, dt)

    # Bias random-walk increments
    x_noisy_next = ca.vertcat(
        x_noisy_next[0:10],
        x_noisy_next[10:13] + n_bw,
        x_noisy_next[13:16] + n_ba,
    )

    dx_noisy_next = boxminus(x_noisy_next, x_next)

    G = ca.substitute(
        ca.jacobian(dx_noisy_next, n),
        n,
        ca.SX.zeros(12, 1),
    )

    return ca.Function(
        "error_state_jacobians",
        [x, u, g, dt],
        [F, G],
        ["x", "u", "g", "dt"],
        ["F", "G"],
    )
