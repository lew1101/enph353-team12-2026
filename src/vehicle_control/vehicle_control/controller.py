import itertools
from dataclasses import dataclass
from math import atan2, hypot, radians

import numpy as np
import quaternion as npq

from .pid import Vector3PID, Vector3PIDConfig
from .reference_models.attitude_ref_model import AttitudeReferenceModel
from .reference_models.trajectory_planner import (
    TrajectoryPlanner,
    TrajectoryPlannerConfig,
)
from .types import Vector3
from .waypoints import Waypoint, WaypointMode

DEFAULT_YAW_RATE_LIMIT_RAD_S = radians(60.0)


@dataclass(frozen=True, slots=True)
class FlightControllerWrench:
    force_N: Vector3
    torque_Nm: Vector3


@dataclass(frozen=True, slots=True)
class FlightControllerConfig:
    mass_kg: float
    gravity_m_s2: float

    pos_ref_model_config: TrajectoryPlannerConfig
    pos_pid_config: Vector3PIDConfig

    att_pid_config: Vector3PIDConfig
    att_ref_natural_freq_rad_s: float
    yaw_min_speed_m_s: float
    yaw_rate_limit_rad_s: float = DEFAULT_YAW_RATE_LIMIT_RAD_S
    inertia_body_kg_m2: Vector3 | None = None


class FlightController:
    def __init__(
        self,
        config: FlightControllerConfig,
        waypoints: list[Waypoint],
        p_init: Vector3,
        q_init: npq.quaternion,
    ):
        self._mass_kg = config.mass_kg
        self._inertia_body_kg_m2 = (
            np.zeros(3) if config.inertia_body_kg_m2 is None else config.inertia_body_kg_m2
        )
        self._gravity_world_m_s2 = np.array([0.0, 0.0, -config.gravity_m_s2])
        self._yaw_min_speed_m_s = config.yaw_min_speed_m_s

        self._att_pid = Vector3PID(config.att_pid_config)
        self._pos_pid = Vector3PID(config.pos_pid_config)

        rotation_world_body = npq.as_rotation_matrix(q_init)

        self._desired_yaw_rad = atan2(rotation_world_body[1, 0], rotation_world_body[0, 0])
        self._att_ref_model = AttitudeReferenceModel(
            config.att_ref_natural_freq_rad_s,
            self._yaw_target(),
            rate_limit_rad_s=config.yaw_rate_limit_rad_s,
        )

        self._pos_ref_model = TrajectoryPlanner(config.pos_ref_model_config)
        self._pos_ref_model.plan(p_init, waypoints)

        self.position_reference = self._pos_ref_model(0.0)

        before_end = itertools.takewhile(
            lambda waypoint: waypoint.mode != WaypointMode.END, waypoints[:-1]
        )

        self._remaining_stops = sum(
            waypoint.mode == WaypointMode.STOP_AND_HOLD for waypoint in before_end
        )

        self._segment_start_s: float | None = None
        self._last_command_s: float | None = None
        self._segment_elapsed_s = 0.0

    def _yaw_target(self) -> npq.quaternion:
        return npq.from_rotation_vector(np.array([0.0, 0.0, self._desired_yaw_rad]))

    @property
    def target_waypoint(self) -> Waypoint:
        return self._pos_ref_model.target_waypoint

    @property
    def holding(self) -> bool:
        return (
            self._segment_start_s is not None  #
            and self._pos_ref_model.segment_finished(self._segment_elapsed_s)  #
        )

    @property
    def finished(self) -> bool:
        return self._remaining_stops == 0 and self.holding

    def resume(self) -> bool:
        if self._segment_start_s is None or not self._pos_ref_model.resume(self._segment_elapsed_s):
            return False

        self._remaining_stops -= 1
        self._segment_start_s = None  # signal needs to be updated on next tick
        self._segment_elapsed_s = 0.0
        return True

    def command(
        self,
        now_s: float,
        position_world_m: Vector3,
        velocity_world_m_s: Vector3,
        q_world_body: npq.quaternion,
        omega_body_rad_s: Vector3,
    ) -> FlightControllerWrench:

        dt_s = 0.0 if self._last_command_s is None else now_s - self._last_command_s
        assert dt_s >= 0.0, "control clock moved backwards"

        self._last_command_s = now_s

        if self._segment_start_s is None:
            self._segment_start_s = now_s

        self._segment_elapsed_s = min(now_s - self._segment_start_s, self._pos_ref_model.duration)

        ref = self._pos_ref_model(self._segment_elapsed_s)
        self.position_reference = ref

        pos_err_m = ref.pos_m - position_world_m
        vel_err_m = ref.vel_m_s - velocity_world_m_s

        accel_cmd_world_m_s2 = self._pos_pid(
            pos_err_m,
            vel_err_m,
            dt_s,
            feedforward=ref.accel_m_s2,
        )

        force_world_N = self._mass_kg * (accel_cmd_world_m_s2 - self._gravity_world_m_s2)
        q_body_world = q_world_body.conjugate()
        force_body_N = npq.as_rotation_matrix(q_body_world) @ force_world_N

        vx_m_s, vy_m_s = ref.vel_m_s[:2]
        hold_yaw_rad = self.target_waypoint.hold_yaw_rad
        moving_horizontally = hypot(vx_m_s, vy_m_s) > self._yaw_min_speed_m_s
        if hold_yaw_rad is not None and (moving_horizontally or self.holding):
            self._desired_yaw_rad = hold_yaw_rad
        elif moving_horizontally:
            self._desired_yaw_rad = atan2(vy_m_s, vx_m_s)

        self._att_ref_model.q_cmd = self._yaw_target()
        att_ref = self._att_ref_model(dt_s)

        q_body_ref = q_body_world * att_ref.q
        if q_body_ref.w < 0:
            q_body_ref = -q_body_ref

        att_err_body_rad = npq.as_rotation_vector(q_body_ref)
        rotation_body_ref = npq.as_rotation_matrix(q_body_ref)

        desired_rate_body_rad_s = rotation_body_ref @ att_ref.omega
        rate_error_body_rad_s = desired_rate_body_rad_s - omega_body_rad_s
        desired_accel_body_rad_s2 = rotation_body_ref @ att_ref.alpha - np.cross(
            omega_body_rad_s, desired_rate_body_rad_s
        )
        angular_momentum_body = self._inertia_body_kg_m2 * omega_body_rad_s
        torque_ff_body_Nm = self._inertia_body_kg_m2 * desired_accel_body_rad_s2 + np.cross(
            omega_body_rad_s, angular_momentum_body
        )
        torque_body_Nm = self._att_pid(
            att_err_body_rad, rate_error_body_rad_s, dt_s, feedforward=torque_ff_body_Nm
        )

        return FlightControllerWrench(force_body_N, torque_body_Nm)
