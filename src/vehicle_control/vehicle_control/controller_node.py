import sys
from bisect import bisect_right
from dataclasses import dataclass
from enum import StrEnum, auto
from math import atan2, pi, radians, remainder, tau
from operator import attrgetter

import numpy as np
import quaternion as npq
import rclpy
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .controller import DEFAULT_YAW_RATE_LIMIT_RAD_S, FlightController, FlightControllerConfig
from .pid import Vector3PIDConfig
from .reference_models.attitude_ref_model import Q_NORM_MIN
from .reference_models.trajectory_planner import TrajectoryPlannerConfig
from .types import Vector3, Vector4
from .waypoints import Waypoint, WaypointMode


@dataclass(frozen=True, slots=True)
class OdometrySample:
    stamp_s: float
    position_world_m: Vector3
    q_world_body: npq.quaternion
    velocity_world_m_s: Vector3
    omega_body_rad_s: Vector3


@dataclass(frozen=True, slots=True)
class FlightControllerNodeConfig:
    controller_config: FlightControllerConfig
    control_freq_hz: float
    max_odom_age_s: float
    startup_odom_stable_s: float
    startup_odom_max_gap_s: float
    settle_pos_tol_m: float
    settle_speed_tol_m_s: float
    default_acceptance_radius_m: float


class FlightState(StrEnum):
    WAITING_TO_START = auto()
    READY = auto()
    TRACKING = auto()
    SETTLING = auto()
    SETTLED = auto()
    FINAL_HOLD = auto()
    ABORTED = auto()


class FlightControllerNode(Node):
    MAX_ODOM_LEAD_S = 0.02
    MAX_PENDING_ODOMETRY = 128
    SETTLE_DWELL_S = 0.4
    SETTLE_YAW_TOL_RAD = radians(6.0)
    SHUTDOWN_ACK_TIMEOUT_S = 0.2

    WRENCH_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    STATE_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    def __init__(self):
        super().__init__("flight_controller")

        # LOAD CONFIG
        self._config = self._load_config()
        self._waypoints = self._load_waypoints(self._config.default_acceptance_radius_m)

        self._odom_sample: OdometrySample | None = None
        self._pending_odometry: list[OdometrySample] = []
        self._controller: FlightController | None = None

        self._state = FlightState.WAITING_TO_START
        self._last_control_s: float | None = None
        self._startup_odom_since_s: float | None = None
        self._startup_odom_stamp_s: float | None = None
        self._settled_since_s: float | None = None

        # PUBLISHERS
        self._wrench_pub = self.create_publisher(Wrench, "vehicle/wrench_cmd", self.WRENCH_QOS)
        self._state_pub = self.create_publisher(String, "~/state", self.STATE_QOS)
        self._waypoint_pub = self.create_publisher(String, "~/waypoint", self.STATE_QOS)

        self._state_pub.publish(String(data=self._state.value))
        self._waypoint_pub.publish(String(data=""))

        # SUBSCRIPTIONS
        self.create_subscription(
            Odometry, "odometry/filtered", self.on_odometry, qos_profile_sensor_data
        )

        # ADVANCE ROUTE SERVICE
        self.create_service(Trigger, "~/advance_route", self.on_advance_route)

        # START CONTROL LOOP
        self.create_timer(1.0 / self._config.control_freq_hz, self.update)

    def _load_config(self):
        mass_kg = self._declare_param_double("mass_kg")
        gravity_m_s2 = self._declare_param_double("gravity_m_s2")
        torque_limit_nm = self._declare_param_double("torque_limit_nm")
        default_acceptance_radius_m = self._declare_param_double(
            "default_acceptance_radius_m", default=0.0
        )

        inertia = self.declare_parameter("inertia_body_kg_m2", Parameter.Type.DOUBLE_ARRAY).value
        inertia_body_kg_m2 = None if inertia is None else np.asarray(inertia, dtype=float)
        if inertia_body_kg_m2 is not None and (
            inertia_body_kg_m2.shape != (3,)
            or not np.isfinite(inertia_body_kg_m2).all()
            or not np.all(inertia_body_kg_m2 > 0.0)
        ):
            raise ValueError("inertia_body_kg_m2 requires three finite, positive moments")

        return FlightControllerNodeConfig(
            controller_config=FlightControllerConfig(
                mass_kg=mass_kg,
                gravity_m_s2=gravity_m_s2,
                pos_ref_model_config=TrajectoryPlannerConfig(
                    mass_kg=mass_kg,
                    speed_max_m_s=self._declare_param_double("speed_max_m_s"),
                    accel_max_m_s2=self._declare_param_double("accel_max_m_s2"),
                    force_plan_N=self._declare_param_double("force_plan_N"),
                    gravity_mag=gravity_m_s2,
                    trim_fraction=self._declare_param_double("trim_fraction", default=0.45),
                    margin_fraction=self._declare_param_double("margin_fraction", default=0.20),
                    acceleration_blend_s=self._declare_param_double(
                        "acceleration_blend_s", default=0.0
                    ),
                    arena_bounds_xy_m=tuple(
                        self.declare_parameter(
                            "arena_bounds_xy_m", Parameter.Type.DOUBLE_ARRAY
                        ).value
                        or ()
                    ),
                    wall_margin_m=self._declare_param_double("wall_margin_m", default=0.0),
                ),
                pos_pid_config=Vector3PIDConfig(
                    kp=self._declare_param_vector3("position_kp"),
                    ki=self._declare_param_vector3("position_ki"),
                    kd=self._declare_param_vector3("position_kd"),
                    output_limit=self._declare_param_double("acceleration_limit_m_s2"),
                ),
                inertia_body_kg_m2=inertia_body_kg_m2,
                att_pid_config=Vector3PIDConfig(
                    kp=self._declare_param_vector3("attitude_kp"),
                    ki=self._declare_param_vector3("attitude_ki"),
                    kd=self._declare_param_vector3("attitude_kd"),
                    integral_limit=torque_limit_nm,
                    output_limit=torque_limit_nm,
                ),
                att_ref_natural_freq_rad_s=self._declare_param_double("att_ref_natural_freq_rad_s"),
                yaw_min_speed_m_s=self._declare_param_double("yaw_min_speed_m_s", default=0.0),
                yaw_rate_limit_rad_s=self._declare_param_double(
                    "yaw_rate_limit_rad_s", default=DEFAULT_YAW_RATE_LIMIT_RAD_S
                ),
            ),
            control_freq_hz=self._declare_param_double("control_freq_hz"),
            max_odom_age_s=self._declare_param_double("max_odom_age_s"),
            startup_odom_stable_s=self._declare_param_double("startup_odom_stable_s", default=2.0),
            startup_odom_max_gap_s=self._declare_param_double(
                "startup_odom_max_gap_s", default=0.1, minimum=0.001
            ),
            settle_pos_tol_m=self._declare_param_double("settle_pos_tol_m"),
            settle_speed_tol_m_s=self._declare_param_double("settle_speed_tol_m_s"),
            default_acceptance_radius_m=default_acceptance_radius_m,
        )

    def _declare_param_str(self, name: str) -> str:
        value: str | None = self.declare_parameter(name, Parameter.Type.STRING).value
        assert value is not None, f"{name} cannot be None."
        return value

    def _declare_param_double(
        self,
        name: str,
        *,
        default: float | None = None,
        minimum=0.0,
        maximum=np.inf,
    ) -> float:
        value: float | None = self.declare_parameter(name, Parameter.Type.DOUBLE).value

        if value is None:
            value = default

        assert value is not None and np.isfinite(value) and minimum <= value <= maximum, (
            f"{name} must be finite and in [{minimum}, {maximum}]."
        )

        return value

    def _declare_param_vector3(self, name: str, *, enforce_positive=False) -> Vector3:
        value = self.declare_parameter(name, Parameter.Type.DOUBLE_ARRAY).value
        axes = np.asarray(value, dtype=float)

        assert (
            axes.shape == (3,)
            and np.isfinite(axes).all()
            and (not enforce_positive or np.any(axes > 0.0))
        )

        return axes

    def _load_waypoints(self, default_acceptance_radius_m: float) -> list[Waypoint]:
        names = self.declare_parameter("waypoint_order", Parameter.Type.STRING_ARRAY).value
        assert names is not None, "waypoint_order must be supplied."

        waypoints: list[Waypoint] = []
        for name in names:
            prefix = f"waypoints.{name}"
            hold_yaw_rad: float | None = self.declare_parameter(
                f"{prefix}.hold_yaw_rad", Parameter.Type.DOUBLE
            ).value
            assert hold_yaw_rad is None or -pi <= hold_yaw_rad <= pi, (
                f"{prefix}.hold_yaw_rad must be in [-pi, pi]."
            )
            waypoints.append(
                Waypoint(
                    name,
                    mode=WaypointMode(self._declare_param_str(f"{prefix}.mode")),
                    position_m=self._declare_param_vector3(f"{prefix}.position_m"),
                    acceptance_radius_m=self._declare_param_double(
                        f"{prefix}.acceptance_radius_m", default=default_acceptance_radius_m
                    ),
                    hold_yaw_rad=hold_yaw_rad,
                )
            )

        return waypoints

    def _set_state(self, state: FlightState) -> None:
        if state != self._state:
            self._state = state
            self._state_pub.publish(String(data=state.value))

    def on_odometry(self, msg: Odometry):
        pose = msg.pose.pose
        twist = msg.twist.twist

        p_msg = pose.position
        q_msg = pose.orientation
        v_msg = twist.linear
        omega_msg = twist.angular

        pos_world_m: Vector3 = np.array([p_msg.x, p_msg.y, p_msg.z], dtype=float)
        q_wxyz: Vector4 = np.array([q_msg.w, q_msg.x, q_msg.y, q_msg.z], dtype=float)
        vel_body_m_s: Vector3 = np.array([v_msg.x, v_msg.y, v_msg.z], dtype=float)
        omega_body_rad_s: Vector3 = np.array([omega_msg.x, omega_msg.y, omega_msg.z], dtype=float)

        q_norm = np.linalg.norm(q_wxyz)

        if not np.isfinite(q_norm) or q_norm <= Q_NORM_MIN:
            self.get_logger().warning(
                "ignoring odometry with an invalid orientation quaternion",
                throttle_duration_sec=0.25,
            )
            return

        elif not all(
            np.isfinite(vector).all()  #
            for vector in (pos_world_m, vel_body_m_s, omega_body_rad_s)  #
        ):
            self.get_logger().warning(
                "ignoring odometry with an invalid position, velocity, and/or angular velocity reading.",
                throttle_duration_sec=0.25,
            )
            return

        q_world_body = npq.from_float_array(q_wxyz / q_norm)
        vel_world_m_s = npq.as_rotation_matrix(q_world_body) @ vel_body_m_s

        stamp = msg.header.stamp
        stamp_s = stamp.sec + stamp.nanosec * 1e-9

        sample = OdometrySample(
            stamp_s,
            pos_world_m,
            q_world_body,
            vel_world_m_s,
            omega_body_rad_s,
        )
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._promote_pending_odometry(now_s)
        if self._odom_sample is not None and stamp_s <= self._odom_sample.stamp_s:
            return
        if stamp_s <= now_s + self.MAX_ODOM_LEAD_S:
            self._odom_sample = sample
            return

        index = bisect_right(self._pending_odometry, stamp_s, key=attrgetter("stamp_s"))
        if index and self._pending_odometry[index - 1].stamp_s == stamp_s:
            return
        self._pending_odometry.insert(index, sample)
        if len(self._pending_odometry) > self.MAX_PENDING_ODOMETRY:
            self._pending_odometry.pop()

    def on_advance_route(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        response.success = False
        if self._state not in (FlightState.READY, FlightState.SETTLED):
            response.message = f"cannot advance the route while {self._state.value}."
            return response

        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._promote_pending_odometry(now_s)
        odom = self._odom_sample
        if odom is None or not self._odom_is_fresh(odom, now_s):
            response.message = "waiting for fresh odometry."
            return response

        controller = self._controller
        if self._state is FlightState.READY:
            if not self._startup_odometry_is_stable(odom, now_s):
                self._set_state(FlightState.WAITING_TO_START)
                response.message = "waiting for a stable odometry stream."
                return response
            if self._wrench_pub.get_subscription_count() == 0:
                response.message = "waiting for a wrench subscriber."
                return response

            try:
                controller = FlightController(
                    self._config.controller_config,
                    self._waypoints,
                    p_init=odom.position_world_m,
                    q_init=odom.q_world_body,
                )
            except ValueError as error:
                response.message = f"Invalid trajectory: {error}"
                self.get_logger().error(response.message)
                self._set_state(FlightState.ABORTED)
                return response
            self._controller = controller
            response.message = "starting trajectory."
        else:
            assert controller is not None

            if not self._within_settle_tolerance(odom, controller):
                response.message = "waiting for the drone to settle."
                return response

            if not controller.resume():
                response.message = "no held segment to resume."
                return response

            response.message = "resuming trajectory."

        self._settled_since_s = None
        self._waypoint_pub.publish(String(data=controller.target_waypoint.name))
        self._set_state(FlightState.TRACKING)

        response.success = True
        return response

    def _promote_pending_odometry(self, now_s: float) -> None:
        count = bisect_right(
            self._pending_odometry, now_s + self.MAX_ODOM_LEAD_S, key=attrgetter("stamp_s")
        )
        if count:
            self._odom_sample = self._pending_odometry[count - 1]
            del self._pending_odometry[:count]

    def _odom_is_fresh(self, odom: OdometrySample, now_s: float) -> bool:
        return now_s - self._config.max_odom_age_s <= odom.stamp_s <= now_s + self.MAX_ODOM_LEAD_S

    def _startup_odometry_is_stable(self, odom: OdometrySample | None, now_s: float) -> bool:
        max_gap_s = self._config.startup_odom_max_gap_s
        if odom is None or not self._odom_is_fresh(odom, now_s) or now_s > odom.stamp_s + max_gap_s:
            self._startup_odom_since_s = None
            self._startup_odom_stamp_s = None
            return False

        previous_stamp_s = self._startup_odom_stamp_s
        since_s = self._startup_odom_since_s
        if (
            since_s is None
            or previous_stamp_s is None
            or now_s < since_s
            or odom.stamp_s > previous_stamp_s + max_gap_s
        ):
            since_s = now_s
            self._startup_odom_since_s = since_s
        self._startup_odom_stamp_s = odom.stamp_s
        return now_s >= since_s + self._config.startup_odom_stable_s

    def _within_settle_tolerance(self, odom: OdometrySample, controller: FlightController) -> bool:
        pos_err = controller.position_reference.pos_m - odom.position_world_m

        pos_err_mag_m = float(np.linalg.norm(pos_err))
        speed_m_s = float(np.linalg.norm(odom.velocity_world_m_s))

        position_settled = (
            pos_err_mag_m <= self._config.settle_pos_tol_m
            and speed_m_s <= self._config.settle_speed_tol_m_s
        )
        if not position_settled:
            return False

        hold_yaw_rad = controller.target_waypoint.hold_yaw_rad
        if hold_yaw_rad is None:
            return True

        rotation_world_body = npq.as_rotation_matrix(odom.q_world_body)
        yaw_world_rad = atan2(rotation_world_body[1, 0], rotation_world_body[0, 0])
        yaw_error_rad = abs(remainder(hold_yaw_rad - yaw_world_rad, tau))
        return yaw_error_rad <= self.SETTLE_YAW_TOL_RAD

    def _update_hold_state(
        self, now_s: float, odom: OdometrySample, controller: FlightController
    ) -> None:
        if self._state is FlightState.FINAL_HOLD:
            return

        if not controller.holding:
            self._settled_since_s = None
            self._set_state(FlightState.TRACKING)
            return

        if not self._within_settle_tolerance(odom, controller):
            self._settled_since_s = None
            self._set_state(FlightState.SETTLING)
            return

        if self._settled_since_s is None:
            self._settled_since_s = now_s

        settled_s = now_s - self._settled_since_s
        if settled_s < self.SETTLE_DWELL_S:
            self._set_state(FlightState.SETTLING)
        elif controller.finished:
            self._set_state(FlightState.FINAL_HOLD)
        else:
            self._set_state(FlightState.SETTLED)

    def update(self) -> None:
        if self._state is FlightState.ABORTED:
            return

        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._promote_pending_odometry(now_s)
        odom = self._odom_sample
        controller = self._controller
        odom_is_fresh = odom is not None and self._odom_is_fresh(odom, now_s)

        if controller is None:
            odom_is_stable = self._startup_odometry_is_stable(odom, now_s)
            if odom_is_stable and self._wrench_pub.get_subscription_count() > 0:
                self._set_state(FlightState.READY)
            else:
                self._set_state(FlightState.WAITING_TO_START)
            return

        last_control_s = self._last_control_s
        clock_reversed = last_control_s is not None and now_s < last_control_s
        if odom is None or not odom_is_fresh or clock_reversed:
            self._wrench_pub.publish(Wrench())
            self._set_state(FlightState.ABORTED)
            if clock_reversed:
                reason = (
                    f"simulation clock moved backward from {last_control_s:.3f} s to {now_s:.3f} s"
                )
            elif odom is None:
                reason = "odometry is unavailable"
            else:
                odom_age_s = now_s - odom.stamp_s
                if odom_age_s < 0.0:
                    reason = (
                        f"odometry is {-odom_age_s:.3f} s ahead of the simulation clock "
                        f"(limit {self.MAX_ODOM_LEAD_S:.3f} s)"
                    )
                else:
                    reason = (
                        f"odometry is {odom_age_s:.3f} s old "
                        f"(limit {self._config.max_odom_age_s:.3f} s)"
                    )
            if odom is not None:
                reason += f" (clock {now_s:.6f} s, odometry stamp {odom.stamp_s:.6f} s)"
            if self._pending_odometry:
                pending = self._pending_odometry[0]
                reason += f" (pending odometry stamp {pending.stamp_s:.6f} s)"
            self.get_logger().error(f"Flight aborted because {reason}.")
            return

        wrench = controller.command(
            now_s,
            odom.position_world_m,
            odom.velocity_world_m_s,
            odom.q_world_body,
            odom.omega_body_rad_s,
        )
        self._last_control_s = now_s

        msg = Wrench()
        msg.force.x, msg.force.y, msg.force.z = wrench.force_N.tolist()
        msg.torque.x, msg.torque.y, msg.torque.z = wrench.torque_Nm.tolist()
        self._wrench_pub.publish(msg)

        self._update_hold_state(now_s, odom, controller)

    def stop(self) -> None:
        if self._controller is not None:
            self._wrench_pub.publish(Wrench())
            self._wrench_pub.wait_for_all_acked(Duration(seconds=self.SHUTDOWN_ACK_TIMEOUT_S))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None

    try:
        node = FlightControllerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()

            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
