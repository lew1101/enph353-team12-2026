from bisect import bisect_right
from dataclasses import dataclass
from math import atan2, cos, sin, sqrt, tan

import numpy as np

from ..types import Vector3
from ..waypoints import Waypoint, WaypointMode


@dataclass(frozen=True, slots=True)
class PositionReference:
    pos_m: Vector3
    vel_m_s: Vector3
    accel_m_s2: Vector3


@dataclass(frozen=True, slots=True)
class StraightLeg:
    origin_m: Vector3
    tangent_m: Vector3
    length_m: float
    end_speed_cap_m_s: float

    def sample(self, s: float, speed: float, tangential_accel: float):
        return PositionReference(
            pos_m=self.origin_m + s * self.tangent_m,
            vel_m_s=speed * self.tangent_m,
            accel_m_s2=tangential_accel * self.tangent_m,
        )


@dataclass(frozen=True, slots=True)
class ArcLeg:
    origin_m: Vector3
    entry_tangent_m: Vector3
    entry_normal_m: Vector3  # Unit vector from the entry point toward the centre
    length_m: float
    end_speed_cap_m_s: float
    radius_m: float

    def sample(self, s: float, speed_m_s: float, tangential_accel_m_s2: float):
        phi = s / self.radius_m
        sin_phi = sin(phi)
        cos_phi = cos(phi)

        t_hat = cos_phi * self.entry_tangent_m + sin_phi * self.entry_normal_m
        n_hat = -sin_phi * self.entry_tangent_m + cos_phi * self.entry_normal_m

        displacement = self.radius_m * (
            sin_phi * self.entry_tangent_m + 2 * sin(phi / 2) ** 2 * self.entry_normal_m
        )

        return PositionReference(
            pos_m=self.origin_m + displacement,
            vel_m_s=speed_m_s * t_hat,
            accel_m_s2=tangential_accel_m_s2 * t_hat + speed_m_s**2 / self.radius_m * n_hat,
        )


type Leg = StraightLeg | ArcLeg


@dataclass(frozen=True, slots=True)
class Phase:
    leg: Leg
    s0_m: float
    v0_m_s: float
    a_m_s2: float
    duration_s: float

    def sample(self, t):
        t = min(max(t, 0.0), self.duration_s)

        s = self.s0_m + self.v0_m_s * t + self.a_m_s2 / 2 * t**2
        v = self.v0_m_s + self.a_m_s2 * t

        return self.leg.sample(s, v, self.a_m_s2)

    def mean_position(self, midpoint_s: float, width_s: float) -> Vector3:
        midpoint = self.sample(midpoint_s)
        if isinstance(self.leg, ArcLeg):
            angular_speed_rad_s = self.v0_m_s / self.leg.radius_m
            half_angle = 0.5 * angular_speed_rad_s * width_s
            offset_s2 = (1.0 - np.sinc(half_angle / np.pi)) / angular_speed_rad_s**2
        else:
            offset_s2 = width_s**2 / 24.0
        return midpoint.pos_m + offset_s2 * midpoint.accel_m_s2


@dataclass(frozen=True, slots=True)
class TrajectoryPlannerConfig:
    speed_max_m_s: float
    accel_max_m_s2: float
    force_plan_N: float
    mass_kg: float
    gravity_mag: float
    trim_fraction: float = 0.45
    margin_fraction: float = 0.20
    acceleration_blend_s: float = 0.0
    arena_bounds_xy_m: tuple[float, ...] = ()
    wall_margin_m: float = 0.0


class TrajectoryPlanner:
    EPSILON = 1e-12

    def __init__(self, config: TrajectoryPlannerConfig):
        if not np.isfinite(config.mass_kg) or config.mass_kg <= 0.0:
            raise ValueError("mass must be finite and positive")
        if not np.isfinite(config.speed_max_m_s) or config.speed_max_m_s <= 0.0:
            raise ValueError("speed_max must be finite and positive")

        force_accel = config.force_plan_N / config.mass_kg - config.gravity_mag

        self._speed_max: float = config.speed_max_m_s
        self._accel_max = min(config.accel_max_m_s2, force_accel)
        self._trim_fraction: float = config.trim_fraction
        self._margin_fraction: float = config.margin_fraction

        if not (force_accel > 0.0 and np.isfinite(self._accel_max) and self._accel_max > 0.0):
            raise ValueError("effective acceleration limit must be finite and positive")

        self._blend_s = config.acceleration_blend_s
        self._bounds = config.arena_bounds_xy_m
        self._wall_margin_m = config.wall_margin_m

        if not np.isfinite(self._blend_s) or self._blend_s < 0:
            raise ValueError("acceleration_blend_s must be finite and nonnegative")
        if self._bounds and (len(self._bounds) != 4 or not np.all(np.isfinite(self._bounds))):
            raise ValueError("arena_bounds_xy_m requires xmin, xmax, ymin, ymax")
        if not np.isfinite(self._wall_margin_m) or self._wall_margin_m < 0:
            raise ValueError("wall_margin_m must be finite and nonnegative")

        self._phases: list[Phase] = []

        self._remaining_waypoints: list[Waypoint] = []
        self._ends: list[float] = []
        self._goal: Waypoint | None = None

    @property
    def target_waypoint(self) -> Waypoint:
        assert self._goal is not None
        return self._goal

    @property
    def duration(self) -> float:
        return self._ends[-1] + self._blend_s if self._ends else 0.0

    def __call__(self, elapsed_s: float):
        assert np.isfinite(elapsed_s) and elapsed_s >= 0
        assert self._goal is not None
        assert len(self._phases) == len(self._ends)

        if not self._blend_s or not self._ends or elapsed_s >= self.duration:
            return self._raw_reference(elapsed_s)

        start_s = elapsed_s - self._blend_s
        start = self._raw_reference(start_s)
        end = self._raw_reference(elapsed_s)
        integral = np.zeros(3)
        cursor_s = start_s
        if cursor_s < 0:
            integral += -cursor_s * start.pos_m
            cursor_s = 0.0

        index = bisect_right(self._ends, cursor_s)
        while index < len(self._ends) and cursor_s < elapsed_s:
            stop_s = min(elapsed_s, self._ends[index])
            width_s = stop_s - cursor_s
            phase = self._phases[index]
            phase_start_s = self._ends[index - 1] if index else 0.0
            midpoint_s = 0.5 * (cursor_s + stop_s) - phase_start_s
            integral += width_s * phase.mean_position(midpoint_s, width_s)
            cursor_s = stop_s
            index += 1

        integral += (elapsed_s - cursor_s) * self._goal.position_m

        return PositionReference(
            integral / self._blend_s,
            (end.pos_m - start.pos_m) / self._blend_s,
            (end.vel_m_s - start.vel_m_s) / self._blend_s,
        )

    def _raw_reference(self, elapsed_s: float) -> PositionReference:
        assert self._goal is not None
        if elapsed_s < 0.0:
            return PositionReference(self._phases[0].leg.origin_m, np.zeros(3), np.zeros(3))
        index = bisect_right(self._ends, elapsed_s)

        if index == len(self._ends):
            return PositionReference(self._goal.position_m, np.zeros(3), np.zeros(3))

        phase_start = self._ends[index - 1] if index != 0 else 0.0

        return self._phases[index].sample(elapsed_s - phase_start)

    def segment_finished(self, elapsed_s: float) -> bool:
        return self._goal is not None and np.isfinite(elapsed_s) and elapsed_s >= self.duration

    def plan(self, start_pos_m: Vector3, waypoints: list[Waypoint]) -> None:
        if not waypoints:
            raise ValueError("route requires at least one target waypoint")

        segment_end = len(waypoints)
        remaining: list[Waypoint] = []

        for i, waypoint in enumerate(waypoints):
            match waypoint.mode:
                case WaypointMode.STOP_AND_HOLD:
                    segment_end = i + 1
                    remaining = waypoints[segment_end:]
                    break

                case WaypointMode.END:
                    segment_end = i + 1
                    break

        segment = waypoints[:segment_end]
        goal = segment[-1]

        # a target at the starting position is already reached.
        first = 0
        while first < len(segment) and np.array_equal(segment[first].position_m, start_pos_m):
            first += 1

        if self._bounds:
            xmin, xmax, ymin, ymax = self._bounds

            for waypoint in [Waypoint("start", WaypointMode.FLY_THROUGH, start_pos_m), *waypoints]:
                x, y = waypoint.position_m[:2]

                if min(x - xmin, xmax - x, y - ymin, ymax - y) < self._wall_margin_m:
                    raise ValueError(f"{waypoint.name} violates the configured wall clearance")
                if waypoint.mode == WaypointMode.END:
                    break

        phases: list[Phase] = []
        if first < len(segment):
            legs = self._build_path(
                start_pos_m,
                segment[first:],
                self._speed_max,
                self._accel_max,
                self._trim_fraction,
                self._margin_fraction,
            )
            speeds = self._plan_speed_profile(
                legs, start_speed_m_s=0.0, accel_max_m_s2=self._accel_max
            )
            phases = self._build_phases(legs, speeds, self._speed_max, self._accel_max)

        ends = np.cumsum([phase.duration_s for phase in phases]).tolist()

        self._phases = phases
        self._ends = ends
        self._goal = goal
        self._remaining_waypoints = remaining

    def resume(self, elapsed_s: float) -> bool:
        if (
            self._goal is None
            or not self._remaining_waypoints
            or not self.segment_finished(elapsed_s)
        ):
            return False

        self.plan(self._goal.position_m, self._remaining_waypoints)
        return True

    @staticmethod
    def _build_path(
        start_pos_m: Vector3,
        waypoints: list[Waypoint],
        speed_max_m_s: float,
        accel_max_m_s2: float,
        trim_fraction: float,
        margin_fraction: float,
    ) -> list[Leg]:
        assert len(waypoints) != 0, "waypoints cannot be empty"

        EPSILON = TrajectoryPlanner.EPSILON
        MAX_TRIM_FRACTION = 0.5

        trim_fraction = min(trim_fraction, MAX_TRIM_FRACTION)
        points_m = [start_pos_m, *(w.position_m for w in waypoints)]
        legs: list[Leg] = []
        leg_origin_m = start_pos_m

        def append_line(end_m: Vector3, end_speed_cap_m_s: float) -> None:
            nonlocal leg_origin_m

            delta_m = end_m - leg_origin_m
            delta_mag = float(np.linalg.norm(delta_m))

            if delta_mag <= EPSILON:
                return

            legs.append(
                StraightLeg(
                    origin_m=leg_origin_m,
                    tangent_m=delta_m / delta_mag,
                    length_m=delta_mag,
                    end_speed_cap_m_s=end_speed_cap_m_s,
                )
            )

            leg_origin_m = end_m
            # def append_line

        for i, waypoint in enumerate(waypoints, start=1):
            point_m = points_m[i]

            if i == len(waypoints):
                append_line(point_m, 0.0)
                break

            match waypoint.mode:
                case WaypointMode.STOP_AND_HOLD | WaypointMode.END:
                    append_line(point_m, 0.0)
                    continue

                case WaypointMode.FLY_THROUGH:
                    incoming_m = point_m - points_m[i - 1]
                    outgoing_m = points_m[i + 1] - point_m

                    incoming_mag_m = float(np.linalg.norm(incoming_m))
                    outgoing_mag_m = float(np.linalg.norm(outgoing_m))

                    if incoming_mag_m <= EPSILON or outgoing_mag_m <= EPSILON:
                        append_line(point_m, 0.0)
                        continue

                    tangent_in = incoming_m / incoming_mag_m
                    tangent_out = outgoing_m / outgoing_mag_m

                    turn_axis_m = np.cross(tangent_in, tangent_out)
                    sin_turn = float(np.linalg.norm(turn_axis_m))
                    cos_turn = float(np.dot(tangent_in, tangent_out))

                    if sin_turn <= EPSILON:
                        append_line(point_m, speed_max_m_s if cos_turn > 0.0 else 0.0)
                        continue

                    if waypoint.acceptance_radius_m <= 0.0:
                        append_line(point_m, 0.0)
                        continue

                    turn_angle_rad = atan2(sin_turn, cos_turn)

                    trim = min(
                        trim_fraction * incoming_mag_m,
                        trim_fraction * outgoing_mag_m,
                        waypoint.acceptance_radius_m
                        * (1 - margin_fraction)
                        / tan(turn_angle_rad / 4.0),
                    )

                    if trim <= EPSILON:
                        append_line(point_m, 0.0)
                        continue

                    arc_radius_m = trim / tan(turn_angle_rad / 2.0)
                    arc_speed_cap_m_s = min(speed_max_m_s, sqrt(accel_max_m_s2 * arc_radius_m))
                    arc_start_m = point_m - trim * tangent_in

                    append_line(arc_start_m, arc_speed_cap_m_s)

                    legs.append(
                        ArcLeg(
                            origin_m=arc_start_m,
                            entry_tangent_m=tangent_in,
                            entry_normal_m=np.cross(turn_axis_m / sin_turn, tangent_in),
                            radius_m=arc_radius_m,
                            length_m=arc_radius_m * turn_angle_rad,
                            end_speed_cap_m_s=arc_speed_cap_m_s,
                        )
                    )

                    leg_origin_m = point_m + trim * tangent_out

        return legs

    @staticmethod
    def _plan_speed_profile(
        legs: list[Leg],
        start_speed_m_s: float,
        accel_max_m_s2: float,
    ) -> np.ndarray:
        EPSILON = TrajectoryPlanner.EPSILON

        speed_squared = np.square(
            [start_speed_m_s, *(leg.end_speed_cap_m_s for leg in legs)],
            dtype=float,
        )

        max_change_m = [
            0.0 if isinstance(leg, ArcLeg) else 2.0 * accel_max_m_s2 * leg.length_m for leg in legs
        ]

        # propagate braking limits backward from the final stop.
        for i in reversed(range(len(legs))):
            speed_squared[i] = min(
                speed_squared[i],
                speed_squared[i + 1] + max_change_m[i],
            )

        start_squared = start_speed_m_s**2

        assert start_squared - speed_squared[0] < EPSILON * max(1.0, start_squared), (
            "insufficient braking distance"
        )

        # propagate acceleration limits forward from the actual starting speed.
        for i, change in enumerate(max_change_m):
            speed_squared[i + 1] = min(
                speed_squared[i + 1],
                speed_squared[i] + change,
            )

        return np.sqrt(speed_squared)

    @staticmethod
    def _build_phases(
        legs: list[Leg],
        speeds_m_s: np.ndarray,
        speed_max_m_s: float,
        accel_max_m_s2: float,
    ):
        phases: list[Phase] = []

        entry_speeds_m_s = speeds_m_s[:-1]
        exit_speeds_m_s = speeds_m_s[1:]

        for leg, entry_speed_m_s, exit_speed_m_s in zip(
            legs, entry_speeds_m_s, exit_speeds_m_s, strict=True
        ):
            if isinstance(leg, ArcLeg):
                assert entry_speed_m_s > 0.0

                duration = leg.length_m / entry_speed_m_s

                phases.append(
                    Phase(
                        leg=leg,
                        s0_m=0.0,
                        v0_m_s=entry_speed_m_s,
                        a_m_s2=0.0,
                        duration_s=duration,
                    ),
                )

                continue

            assert isinstance(leg, StraightLeg)

            peak_speed_m_s = min(
                speed_max_m_s,
                sqrt(
                    accel_max_m_s2 * leg.length_m + 0.5 * (entry_speed_m_s**2 + exit_speed_m_s**2)
                ),
            )

            accel_time_s = max(0.0, (peak_speed_m_s - entry_speed_m_s) / accel_max_m_s2)
            brake_time_s = max(0.0, (peak_speed_m_s - exit_speed_m_s) / accel_max_m_s2)

            accel_distance_m = 0.5 * (entry_speed_m_s + peak_speed_m_s) * accel_time_s
            brake_distance_m = 0.5 * (peak_speed_m_s + exit_speed_m_s) * brake_time_s

            brake_start_m = leg.length_m - brake_distance_m
            cruise_time_s = max(0.0, brake_start_m - accel_distance_m) / peak_speed_m_s

            if accel_time_s > 0.0:
                phases.append(
                    Phase(
                        leg=leg,
                        s0_m=0.0,
                        v0_m_s=entry_speed_m_s,
                        a_m_s2=accel_max_m_s2,
                        duration_s=accel_time_s,
                    ),
                )
            if cruise_time_s > 0.0:
                phases.append(
                    Phase(
                        leg=leg,
                        s0_m=accel_distance_m,
                        v0_m_s=peak_speed_m_s,
                        a_m_s2=0.0,
                        duration_s=cruise_time_s,
                    ),
                )
            if brake_time_s > 0.0:
                phases.append(
                    Phase(
                        leg=leg,
                        s0_m=brake_start_m,
                        v0_m_s=peak_speed_m_s,
                        a_m_s2=-accel_max_m_s2,
                        duration_s=brake_time_s,
                    ),
                )

        return phases
