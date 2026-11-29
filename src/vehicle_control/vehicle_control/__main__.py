import sys
from dataclasses import dataclass
from enum import StrEnum, auto

import numpy as np
import quaternion as npq
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .controller import FlightController, FlightControllerConfig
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
    team: str
    password: str
    control_freq_hz: float
    max_odom_age_s: float
    settle_pos_tol_m: float
    settle_speed_tol_m_s: float
    default_acceptance_radius_m: float


class FlightState(StrEnum):
    WAITING_TO_START = auto()
    TRACKING = auto()
    INSPECTING = auto()
    FINAL_HOLD = auto()
    ABORTED = auto()


class FlightControllerNode(Node):
    WRENCH_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    SCORE_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    PAUSED_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    def __init__(self):
        super().__init__("flight_controller")

        # LOAD CONFIG
        mass_kg = self._declare_param_double("mass_kg")
        gravity_m_s2 = self._declare_param_double("gravity_m_s2")
        torque_limit_nm = self._declare_param_double("torque_limit_nm")
        default_acceptance_radius_m = self._declare_param_double(
            "default_acceptance_radius_m", default=0.0
        )

        self._config = FlightControllerNodeConfig(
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
                ),
                pos_pid_config=Vector3PIDConfig(
                    kp=self._declare_param_vector3("position_kp"),
                    ki=self._declare_param_vector3("position_ki"),
                    kd=self._declare_param_vector3("position_kd"),
                    output_limit=self._declare_param_double("acceleration_limit_m_s2"),
                ),
                att_pid_config=Vector3PIDConfig(
                    kp=self._declare_param_vector3("attitude_kp"),
                    ki=self._declare_param_vector3("attitude_ki"),
                    kd=self._declare_param_vector3("attitude_kd"),
                    integral_limit=torque_limit_nm,
                    output_limit=torque_limit_nm,
                ),
                att_ref_natural_freq_rad_s=self._declare_param_double("att_ref_natural_freq_rad_s"),
                yaw_min_speed_m_s=self._declare_param_double("yaw_min_speed_m_s", default=0.0),
            ),
            team=self._declare_param_str("team"),
            password=self._declare_param_str("password"),
            control_freq_hz=self._declare_param_double("control_freq_hz"),
            max_odom_age_s=self._declare_param_double("max_odom_age_s"),
            settle_pos_tol_m=self._declare_param_double("settle_pos_tol_m"),
            settle_speed_tol_m_s=self._declare_param_double("settle_speed_tol_m_s"),
            default_acceptance_radius_m=default_acceptance_radius_m,
        )

        self._waypoints = self._load_waypoints(self._config.default_acceptance_radius_m)

        self._odom_sample: OdometrySample | None = None
        self._controller: FlightController | None = None

        self._state = FlightState.WAITING_TO_START
        self._last_control_s: float | None = None
        self._settled_since_s: float | None = None

        # PUBLISHERS
        self._wrench_pub = self.create_publisher(Wrench, "vehicle/wrench_cmd", self.WRENCH_QOS)
        self._score_pub = self.create_publisher(String, "score_tracker", self.SCORE_QOS)
        self._state_pub = self.create_publisher(String, "~/state", self.PAUSED_QOS)

        # SUBSCRIPTIONS
        self.create_subscription(
            Odometry, "odometry/filtered", self.on_odometry, qos_profile_sensor_data
        )

        # RESUME SERVICE
        self.create_service(Trigger, "~/step", self.on_resume)

        # START CONTROL LOOP
        self.create_timer(1.0 / self._config.control_freq_hz, self.update)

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
            waypoints.append(
                Waypoint(
                    name,
                    mode=WaypointMode(self._declare_param_str(f"{prefix}.mode")),
                    position_m=self._declare_param_vector3(f"{prefix}.position_m"),
                    acceptance_radius_m=self._declare_param_double(
                        f"{prefix}.acceptance_radius_m", default=default_acceptance_radius_m
                    ),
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
                "Ignoring odometry with an invalid orientation quaternion",
                throttle_duration_sec=0.25,
            )
            return
        elif not all(
            np.isfinite(vector).all()  #
            for vector in (pos_world_m, vel_body_m_s, omega_body_rad_s)  #
        ):
            self.get_logger().warning(
                "Ignoring odometry with an invalid position, velocity, and/or angular velocity reading.",
                throttle_duration_sec=0.25,
            )
            return

        q_world_body = npq.from_float_array(q_wxyz / q_norm)
        vel_world_m_s = npq.as_rotation_matrix(q_world_body) @ vel_body_m_s

        stamp = msg.header.stamp
        stamp_s = stamp.sec + stamp.nanosec * 1e-9

        self._odom_sample = OdometrySample(
            stamp_s,
            pos_world_m,
            q_world_body,
            vel_world_m_s,
            omega_body_rad_s,
        )

    def on_resume(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        assert self._controller is not None, "controller is not defined, cannot resume"

        response.success = self._controller.resume()
        response.message = (
            "Resuming trajectory." if response.success else "No held segment to resume."
        )
        return response

    def update(self):
        odom = self._odom_sample
        
        if odom is None or self._state is FlightState


def main():
    pass


if __name__ == "__main__":
    sys.exit(main())
