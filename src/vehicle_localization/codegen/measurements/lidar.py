import casadi as ca

from ..geometry.quaternion import quat2rot
from ..model.error_state import boxplus
from ..state import ErrorState, State, dx, x


def predict_lidar(
    x: ca.SX,
    r_body_lidar_m: ca.SX,
) -> ca.SX:
    """Predict ground range using the offset from the state origin to the lidar.

    r_body_lidar is expressed in body coordinates, in metres.
    """
    assert x.shape == (State.DIM, 1)
    assert r_body_lidar_m.shape == (3, 1)

    p = x[State.POS]
    q = x[State.QUAT]
    hg = x[State.GND_HEIGHT]

    R = quat2rot(q)
    p_lidar = p + R @ r_body_lidar_m
    down_body = ca.DM([0, 0, -1])
    down_world = R @ down_body

    return (hg - p_lidar[2]) / down_world[2]


def lidar_model() -> ca.Function:
    """Build a range/Jacobian function taking x and a body-frame lidar offset."""
    r_body_lidar = ca.SX.sym("t_body_lidar", 3)

    # Predicted measurement
    z_hat = predict_lidar(x, r_body_lidar)

    # Error-state measurement Jacobian
    z_perturbed = predict_lidar(boxplus(x, dx), r_body_lidar)

    H = ca.substitute(
        ca.jacobian(z_perturbed, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )

    return ca.Function(
        "lidar_measurement",
        [x, r_body_lidar],
        [z_hat, ca.densify(H)],
        ["x", "t_body_lidar"],
        ["z_hat", "H"],
    )
