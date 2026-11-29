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

            output = base_output + self._integral_output
            lower = np.minimum(0.0, -self._output_limit - output)
            upper = np.maximum(0.0, self._output_limit - output)
            self._integral_output = np.clip(
                self._integral_output + np.clip(increment, lower, upper),
                -self._integral_limit,
                self._integral_limit,
            )

        self._previous_error = err.copy()
        return np.clip(base_output + self._integral_output, -self._output_limit, self._output_limit)
