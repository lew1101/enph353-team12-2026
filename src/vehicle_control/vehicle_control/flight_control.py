import numpy as np


def level_rotation(yaw):
    """Return the body-to-odom rotation for a level attitude at yaw (radians)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class VectorPID:
    """Three independent PID axes with symmetric output limits."""

    def __init__(self, kp, ki, kd, limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.reset()

    def reset(self):
        self.integral = np.zeros(3)
        self.previous_error = None

    def update(self, error, error_rate, dt):
        pd = self.kp * error + self.kd * error_rate
        if dt > 0.0 and self.ki != 0.0:
            previous = error if self.previous_error is None else self.previous_error
            increment = 0.5 * dt * (previous + error)
            output = pd + self.ki * self.integral
            # Integrate up to each limit. A saturated axis can still unwind.
            lower = np.minimum(0.0, (-self.limit - output) / self.ki)
            upper = np.maximum(0.0, (self.limit - output) / self.ki)
            self.integral += np.clip(increment, lower, upper)
        self.previous_error = error.copy()
        return np.clip(pd + self.ki * self.integral, -self.limit, self.limit)


class FlightController:
    def __init__(self, mass, gravity, position_pid, attitude_pid):
        self.mass = mass
        self.gravity_compensation = np.array([0.0, 0.0, gravity])
        self.position_pid = position_pid
        self.attitude_pid = attitude_pid

    def reset(self):
        self.position_pid.reset()
        self.attitude_pid.reset()

    def command(self, position, rotation, velocity, omega, target_position, target_yaw, dt):
        # Position and velocity are in odom axes. Return force in body axes.
        acceleration = self.position_pid.update(target_position - position, -velocity, dt)
        force = rotation.T @ (self.mass * (acceleration + self.gravity_compensation))

        # Use the rotation error and measured body angular rate for torque feedback.
        desired = level_rotation(target_yaw)
        skew = rotation.T @ desired - desired.T @ rotation
        error = 0.5 * np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
        torque = self.attitude_pid.update(error, -omega, dt)

        return force, torque
