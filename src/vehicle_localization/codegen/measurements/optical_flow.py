import casadi as ca

from ..geometry.quaternion import quat2rotmat
from ..model.error_state import boxplus
from ..state import IMU, ErrorState, State, u, x


def predict_optical_flow(
    x: ca.SX,
    u: ca.SX,
    R_BC: ca.SX,  # camera to body
    r_BC_m: ca.SX,  # camera offset
) -> tuple[ca.SX, ca.SX]:
    """Return normalized image-center optical flow (1/s) and optical-axis depth."""
    p = x[State.POS]
    v = x[State.VEL]
    q = x[State.QUAT]
    bw = x[State.GYRO_BIAS]
    hg = x[State.GND_HEIGHT]

    gyro = u[IMU.GYRO]

    # Body angular velocity
    w_nom = gyro - bw

    # Camera pose
    R_WB = quat2rotmat(q)  # body to world
    R_WC = R_WB @ R_BC  # camera to world

    p_WC = p + R_WB @ r_BC_m

    # Camera velocity, including lever-arm effect
    v_WC = v + R_WB @ ca.cross(w_nom, r_BC_m)

    # Express velocities in camera coordinates
    v_C = R_WC.T @ v_WC
    w_C = R_BC.T @ w_nom

    # Optical-axis intersection with local ground plane
    d_W = R_WC @ ca.DM([0, 0, 1])

    depth = (hg - p_WC[2]) / d_W[2]

    # Normalized image-center optical flow
    flow = ca.vertcat(
        -v_C[0] / depth - w_C[1],
        -v_C[1] / depth + w_C[0],
    )
    return flow, depth


def optical_flow_model() -> ca.Function:
    # Camera mounting parameters
    R_BC = ca.SX.sym("R_BC", 3, 3)
    r_BC = ca.SX.sym("r_BC", 3)

    # Error state
    dx = ca.SX.sym("dx", ErrorState.DIM)

    # Predicted measurement
    z_hat, depth = predict_optical_flow(x, u, R_BC, r_BC)

    # Measurement Jacobian
    z_perturbed, _ = predict_optical_flow(boxplus(x, dx), u, R_BC, r_BC)

    H = ca.substitute(
        ca.jacobian(z_perturbed, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )

    return ca.Function(
        "optical_flow_measurement",
        [x, u, R_BC, r_BC],
        [z_hat, ca.densify(H), depth],
        ["x", "u", "R_BC", "r_BC"],
        ["z_hat", "H", "depth"],
    )
