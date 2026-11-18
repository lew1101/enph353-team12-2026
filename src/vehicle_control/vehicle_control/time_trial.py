"""Run a short autonomous time trial with the competition drone."""

from enum import Enum, auto

import numpy as np
import rclpy
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String

from .flight_control import FlightController, VectorPID, level_rotation

MAX_CREDENTIAL_LENGTH = 8
TIMER_START_ID = 0
TIMER_STOP_ID = -1
TIMER_PLACEHOLDER = "NA"


def body_to_odom(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


class VehicleState(Enum):
    WAITING = auto()
    STARTING = auto()
    TAKEOFF = auto()
    TRANSLATING = auto()
    HOVER = auto()
    ABORTED = auto()


class TimeTrial(Node):
    def __init__(self):
        super().__init__("time_trial")
        self.team: str | None = self.declare_parameter("team", Parameter.Type.STRING).value
        self.password: str | None = self.declare_parameter("password", Parameter.Type.STRING).value

        for value in (self.team, self.password):
            if value is None:
                raise ValueError("Team and password parameter must be specified")
            if (
                not 1 <= len(value) <= MAX_CREDENTIAL_LENGTH
                or "," in value
                or any(c.isspace() for c in value)
            ):
                raise ValueError(
                    "Team and password must be 1-8 characters without commas or whitespace."
                )

        def tuning(name, *, minimum=0.0, maximum=np.inf):
            self.declare_parameter(name, Parameter.Type.DOUBLE)
            value = self.get_parameter(name).value
            if value is not None and not np.isfinite(value) or not minimum <= value <= maximum:
                raise ValueError(f"{name} must be finite and in [{minimum}, {maximum}].")
            return value

        mass = tuning("vehicle_mass_kg", minimum=np.finfo(float).tiny)
        gravity = tuning("gravity_m_s2")
        frequency = tuning("control_frequency_hz", minimum=np.finfo(float).tiny)
        self.controller = FlightController(
            mass,
            gravity,
            VectorPID(
                tuning("position_kp"),
                tuning("position_ki"),
                tuning("position_kd"),
                tuning("acceleration_limit_m_s2"),
            ),
            VectorPID(
                tuning("attitude_kp"),
                tuning("attitude_ki"),
                tuning("attitude_kd"),
                tuning("torque_limit_nm"),
            ),
        )
        self.takeoff_height = tuning("takeoff_height_m")
        self.forward_distance = tuning("forward_distance_m")
        self.ready_min_height = tuning("ready_min_height_m", minimum=-np.inf)
        self.ready_max_speed = tuning("ready_max_speed_m_s")
        self.ready_min_up_cosine = tuning("ready_min_up_cosine", maximum=1.0)
        self.ready_max_odom_age = tuning("ready_max_odom_age_s")
        self.ready_dwell = tuning("ready_dwell_s")
        self.quaternion_norm_tolerance = tuning("quaternion_norm_tolerance", maximum=1.0)
        self.start_delay = tuning("start_delay_s")
        self.takeoff_tolerance = tuning("takeoff_tolerance_m")
        self.settle_position = tuning("settle_position_tolerance_m")
        self.settle_speed = tuning("settle_speed_m_s")
        self.settle_dwell = tuning("settle_dwell_s")
        self.max_odom_age = tuning("max_odom_age_s")
        self.max_odom_lead = tuning("max_odom_lead_s")
        self.trial_timeout = tuning("trial_timeout_s")
        self.shutdown_timeout = tuning("shutdown_ack_timeout_s")

        self.sample = None
        self.ready_since = None
        self.settled_since = None
        self.started = None
        self.target_position = None
        self.target_yaw = None
        self.last_control_ns = None
        self.phase = VehicleState.WAITING

        def queue_depth(name):
            self.declare_parameter(name, Parameter.Type.INTEGER)
            depth = self.get_parameter(name).value
            if depth <= 0:
                raise ValueError(f"{name} must be positive.")
            return depth

        self.wrench = self.create_publisher(
            Wrench, "vehicle/wrench_cmd", queue_depth("wrench_queue_depth")
        )
        self.score = self.create_publisher(
            String, "score_tracker", queue_depth("score_queue_depth")
        )
        self.create_subscription(
            Odometry, "odometry/filtered", self.on_odometry, qos_profile_sensor_data
        )
        self.create_timer(1.0 / frequency, self.update)

    def on_odometry(self, msg):
        def vector(msg):
            return np.array([msg.x, msg.y, msg.z])

        pose = msg.pose.pose
        q = np.array([pose.orientation.w, *vector(pose.orientation)])
        position = vector(pose.position)
        velocity = vector(msg.twist.twist.linear)
        omega = vector(msg.twist.twist.angular)

        if (
            not all(np.isfinite(value).all() for value in (position, q, velocity, omega))
            or abs(np.linalg.norm(q) - 1.0) >= self.quaternion_norm_tolerance
        ):
            return

        rotation = body_to_odom(q)
        seconds = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9

        self.sample = seconds, position, rotation, rotation @ velocity, omega

    def set_target(self, position, yaw):
        """Set a position in odom-frame metres and a yaw in radians about odom +Z."""
        position = np.array(position, dtype=float, copy=True)
        yaw = float(yaw)

        if position.shape != (3,) or not np.isfinite(position).all() or not np.isfinite(yaw):
            raise ValueError("Target requires a finite 3D position and yaw.")

        if yaw != self.target_yaw or not np.array_equal(position, self.target_position):
            self.target_position = position
            self.target_yaw = yaw
            self.settled_since = None
            self.last_control_ns = None
            self.controller.reset()

    def timer_message(self, clue_id):
        data = f"{self.team},{self.password},{clue_id},{TIMER_PLACEHOLDER}"
        self.score.publish(String(data=data))

    def stop(self):
        if self.started is not None:
            self.timer_message(TIMER_STOP_ID)
            self.started = None
        if self.phase is not VehicleState.WAITING:
            self.wrench.publish(Wrench())
        self.last_control_ns = None
        self.controller.reset()

    def abort(self, reason):
        self.get_logger().error(f"Time trial aborted: {reason}")
        self.stop()
        self.phase = VehicleState.ABORTED

    def update(self):
        if self.sample is None or self.phase is VehicleState.ABORTED:
            return

        now_ns = self.get_clock().now().nanoseconds
        now = now_ns * 1e-9
        stamp, position, rotation, velocity, omega = self.sample
        age = now - stamp

        if not -self.max_odom_lead <= age <= self.max_odom_age:
            if self.phase is VehicleState.WAITING:
                self.ready_since = None
            else:
                self.abort(f"odometry is out of date (sample age {age:.3f} s)")
            return

        if self.started is not None and now - self.started > self.trial_timeout:
            self.abort(f"did not reach the target in {self.trial_timeout:g} seconds")
            return

        self.advance_mission(now, age, position, rotation, velocity)
        if self.phase in (VehicleState.WAITING, VehicleState.STARTING):
            return

        dt = 0.0
        if self.last_control_ns is not None:
            dt = (now_ns - self.last_control_ns) * 1e-9
            if dt < 0.0:
                self.abort("control clock moved backwards")
                return
        self.last_control_ns = now_ns
        force, torque = self.controller.command(
            position, rotation, velocity, omega, self.target_position, self.target_yaw, dt
        )
        msg = Wrench()
        msg.force.x, msg.force.y, msg.force.z = force.tolist()
        msg.torque.x, msg.torque.y, msg.torque.z = torque.tolist()
        self.wrench.publish(msg)

    def advance_mission(self, now, age, position, rotation, velocity):
        if self.phase is VehicleState.WAITING:
            ready = (
                self.wrench.get_subscription_count()
                and self.score.get_subscription_count()
                and age <= self.ready_max_odom_age
                and position[2] > self.ready_min_height
                and np.linalg.norm(velocity) < self.ready_max_speed
                and rotation[2, 2] > self.ready_min_up_cosine
            )
            if not ready:
                self.ready_since = None
                return
            if self.ready_since is None:
                self.ready_since = now
            if now - self.ready_since < self.ready_dwell:
                return

            self.origin = position.copy()
            self.initial_yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
            self.timer_message(TIMER_START_ID)
            self.started = now
            self.phase = VehicleState.STARTING
            self.get_logger().info("Timer started. Taking off next.")

        if self.phase is VehicleState.STARTING:
            # Let the score tracker receive the start command before applying force.
            if now - self.started < self.start_delay:
                return
            takeoff_target = self.origin + np.array([0.0, 0.0, self.takeoff_height])
            self.set_target(takeoff_target, self.initial_yaw)
            self.phase = VehicleState.TAKEOFF

        if self.phase is VehicleState.TAKEOFF:
            if abs(position[2] - self.target_position[2]) >= self.takeoff_tolerance:
                return
            forward = level_rotation(self.initial_yaw)[:, 0]
            forward_target = (
                self.origin
                + np.array([0.0, 0.0, self.takeoff_height])
                + self.forward_distance * forward
            )
            self.set_target(forward_target, self.initial_yaw)
            self.phase = VehicleState.TRANSLATING
            self.get_logger().info(f"Takeoff complete. Moving forward {self.forward_distance:g} m.")

        if self.phase is VehicleState.TRANSLATING:
            self.check_settling(now, position, velocity)

    def check_settling(self, now, position, velocity):
        if (
            np.linalg.norm(self.target_position - position) >= self.settle_position
            or np.linalg.norm(velocity) >= self.settle_speed
        ):
            self.settled_since = None
            return
        if self.settled_since is None:
            self.settled_since = now

        if now - self.settled_since >= self.settle_dwell:
            forward = level_rotation(self.initial_yaw)[:, 0]
            distance = (position - self.origin) @ forward
            self.timer_message(TIMER_STOP_ID)
            self.started = None
            self.phase = VehicleState.HOVER
            self.get_logger().info(
                f"Timer stopped. Forward displacement: {distance:.2f} m estimated."
            )


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = TimeTrial()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            timeout = Duration(seconds=node.shutdown_timeout)
            node.wrench.wait_for_all_acked(timeout=timeout)
            node.score.wait_for_all_acked(timeout=timeout)
            node.destroy_node()
        rclpy.shutdown()
