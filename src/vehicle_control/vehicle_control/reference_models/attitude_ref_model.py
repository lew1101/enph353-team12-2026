from dataclasses import dataclass

import numpy as np
import quaternion as npq

from ..types import Vector3

Q_NORM_MIN = 1e-8


@dataclass(frozen=True, slots=True)
class AttitudeReference:
    q: npq.quaternion
    omega: Vector3
    alpha: Vector3


class AttitudeReferenceModel:
    def __init__(self, natural_freq: float, q_init: npq.quaternion):
        self._omega_n: float = natural_freq
        self._q_cmd: npq.quaternion = self._normalize(q_init)

        self._ref = AttitudeReference(
            q=self._normalize(q_init),
            omega=np.zeros(3),
            alpha=np.zeros(3),
        )

    @staticmethod
    def _normalize(q: npq.quaternion) -> npq.quaternion:
        norm = abs(q)
        assert np.isfinite(norm) and norm > Q_NORM_MIN

        return q.normalized()

    @staticmethod
    def _attitude_error(
        q_ref: npq.quaternion,
        q_cmd: npq.quaternion,
    ) -> Vector3:
        dq = q_ref.conjugate() * q_cmd
        if dq.w < 0:
            dq = -dq

        return npq.as_rotation_vector(dq)

    @property
    def ref(self) -> AttitudeReference:
        return self._ref

    @property
    def q_cmd(self) -> npq.quaternion:
        return self._q_cmd

    @q_cmd.setter
    def q_cmd(self, q: npq.quaternion) -> None:
        self._q_cmd = self._normalize(q)

    def __call__(self, dt: float) -> AttitudeReference:
        q_ref = self._ref.q
        w_ref = self._ref.omega
        w_n = self._omega_n

        # q_r * dq_b = q_cmd
        e_ref = self._attitude_error(q_ref, self._q_cmd)

        h = w_n * dt
        m = np.exp(-h)

        dphi = (1 - (1 + h) * m) * e_ref + dt * m * w_ref

        q_ref_next = (q_ref * npq.from_rotation_vector(dphi)).normalized()
        w_ref_next = m * (w_n * h * e_ref + (1 - h) * w_ref)
        e_ref_next = self._attitude_error(q_ref_next, self._q_cmd)
        a_ref_next = w_n**2 * e_ref_next - 2 * w_n * w_ref_next

        self._ref = AttitudeReference(
            q=q_ref_next,
            omega=w_ref_next,
            alpha=a_ref_next,
        )

        return self._ref
