from dataclasses import dataclass

import numpy as np

from .types import Vector3


@dataclass(frozen=True, slots=True)
class Vector3PIDConfig:
    kp: Vector3
    ki: Vector3
    kd: Vector3
    integral_limit: float | Vector3 = np.inf
    output_limit: float = np.inf


class Vector3PID:
    def __init__(self, config: Vector3PIDConfig) -> None:
        self._kp = config.kp
        self._ki = config.ki
        self._kd = config.kd
        self._integral_limit = config.integral_limit
        self._output_limit = config.output_limit
        self.reset()

    def reset(self):
        self._integral_output = np.zeros(3)
        self._previous_error = None

    def __call__(
        self,
        err: Vector3,
        err_rate: Vector3,
        dt_s: float,
        *,
        feedforward: Vector3 | float = 0.0,
    ) -> Vector3:
        base_output = feedforward + self._kp * err + self._kd * err_rate

        if dt_s > 0.0 and np.any(self._ki):
            previous = err if self._previous_error is None else self._previous_error
            increment = 0.5 * dt_s * self._ki * (previous + err)

            candidate = np.clip(
                self._integral_output + increment, -self._integral_limit, self._integral_limit
            )
            increment = candidate - self._integral_output
            current = base_output + self._integral_output
            radius = max(self._output_limit, np.linalg.norm(current))
            if np.linalg.norm(current + increment) > radius:
                along = float(current @ increment)
                step_squared = float(increment @ increment)
                headroom = max(0.0, radius**2 - float(current @ current))
                fraction = (np.sqrt(along**2 + step_squared * headroom) - along) / step_squared
                increment *= np.clip(fraction, 0.0, 1.0)
            self._integral_output += increment

        self._previous_error = err.copy()
        output = base_output + self._integral_output
        magnitude = np.linalg.norm(output)
        if magnitude > self._output_limit:
            output *= self._output_limit / magnitude
        return output
