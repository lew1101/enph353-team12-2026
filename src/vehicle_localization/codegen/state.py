import casadi as ca


class State:
    POS = slice(0, 3)
    VEL = slice(3, 6)
    QUAT = slice(6, 10)
    GYRO_BIAS = slice(10, 13)
    ACCEL_BIAS = slice(13, 16)
    GND_HEIGHT = 16

    DIM = 17


class ErrorState:
    """World-frame position and velocity errors, right attitude error, and additive biases and height."""

    POS = slice(0, 3)
    VEL = slice(3, 6)
    ATT = slice(6, 9)
    GYRO_BIAS = slice(9, 12)
    ACCEL_BIAS = slice(12, 15)
    GND_HEIGHT = 15

    DIM = 16


class IMU:
    GYRO = slice(0, 3)
    ACCEL = slice(3, 6)

    DIM = 6


class ProcessNoise:
    GYRO = slice(0, 3)
    ACCEL = slice(3, 6)
    GYRO_BIAS = slice(6, 9)
    ACCEL_BIAS = slice(9, 12)
    GND_HEIGHT = 12

    DIM = 13


# Nominal state
x = ca.SX.sym("x", State.DIM)
dx = ca.SX.sym("dx", ErrorState.DIM)
u = ca.SX.sym("u", IMU.DIM)
n = ca.SX.sym("n", ProcessNoise.DIM)

# Parameters
g = ca.SX.sym("g", 3)
dt = ca.SX.sym("dt")
