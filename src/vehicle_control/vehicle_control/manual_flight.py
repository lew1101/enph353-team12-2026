from dataclasses import dataclass
from enum import Enum, auto
from threading import Lock

import numpy as np
import rclpy
from geometry_msgs.msg import Wrench
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool

NANOSECONDS_PER_SECOND = 1_000_000_000
COMMAND_PERIOD_S = 0.02
COMMAND_SHUTDOWN_ACK_TIMEOUT_S = 0.2
MAX_POSE_AGE_S = 0.25
POSITION_KP = 9.0
POSITION_KD = 6.0
ATTITUDE_KP = 0.10
ATTITUDE_KD = 0.024
MAX_ACCEL_M_S2 = 4.0
MAX_TORQUE_NM = 0.12
MAX_TRACKING_ERROR_M = 0.65
MAX_TRACKING_ATTITUDE_ERROR_DEG = 35.0
MASS_KG = 1.5
GRAVITY_WORLD_M_S2 = np.array([0.0, 0.0, -9.8])
INERTIA_BODY_KG_M2 = np.array([0.0025, 0.0025, 0.0044])
WAYPOINT_FIELDS = 7


class FlightPhase(Enum):
    WAITING = auto()
    FLYING = auto()
    FINISHED = auto()


@dataclass
class PoseSample:
    stamp_ns: int
    position_world_m: np.ndarray
    rotation_world_body: Rotation


@dataclass
class Segment:
    end_s: float
    duration_s: float
    position_start_world_m: np.ndarray
    position_delta_world_m: np.ndarray
    rotation_start_world_body: Rotation
    rotation_delta_body_rad: np.ndarray

    def reference(self, elapsed_s):
        u = np.clip(1.0 - (self.end_s - elapsed_s) / self.duration_s, 0.0, 1.0)
        blend = u**3 * (10.0 + u * (-15.0 + 6.0 * u))
        blend_rate_per_s = 30.0 * u**2 * (1.0 - u) ** 2 / self.duration_s
        blend_accel_per_s2 = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / self.duration_s**2

        position_world_m = self.position_start_world_m + blend * self.position_delta_world_m
        velocity_world_m_s = blend_rate_per_s * self.position_delta_world_m
        accel_world_m_s2 = blend_accel_per_s2 * self.position_delta_world_m
        rotation_world_body = self.rotation_start_world_body * Rotation.from_rotvec(
            blend * self.rotation_delta_body_rad
        )
        angular_velocity_body_rad_s = blend_rate_per_s * self.rotation_delta_body_rad
        angular_accel_body_rad_s2 = blend_accel_per_s2 * self.rotation_delta_body_rad
        return (
            position_world_m,
            velocity_world_m_s,
            accel_world_m_s2,
            rotation_world_body,
            angular_velocity_body_rad_s,
            angular_accel_body_rad_s2,
        )


class ManualFlightNode(Node):
    def __init__(self):
        super().__init__("manual_flight")
        world = self.declare_parameter("world", "fast_world").value
        self.model = self.declare_parameter("model", "my_robot").value
        self.start_delay_s = self.declare_parameter("start_delay_s", 2.0).value
        route = np.asarray(
            self.declare_parameter("waypoints", Parameter.Type.DOUBLE_ARRAY).value,
            dtype=float,
        )
        if route.ndim != 1 or route.size < WAYPOINT_FIELDS or route.size % WAYPOINT_FIELDS:
            raise ValueError("waypoints must contain groups of duration, X, Y, Z, roll, pitch, yaw")
        self.waypoints = route.reshape(-1, WAYPOINT_FIELDS)
        if (
            not np.isfinite(self.waypoints).all()
            or np.any(self.waypoints[:, 0] <= 0.0)
            or not np.isfinite(self.start_delay_s)
            or self.start_delay_s < 0.0
        ):
            raise ValueError("Trajectory must be finite with positive segment durations")

        self.phase = FlightPhase.WAITING
        self.previous_pose = None
        self.latest_pose = None
        self.pose_lock = Lock()
        self.ready_stamp_ns = None
        self.start_stamp_ns = None
        self.segments = []
        self.segment_index = 0

        self.wrench = self.create_publisher(Wrench, "/vehicle/wrench_cmd", 1)
        self.finished = self.create_publisher(
            Bool, "~/finished", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.pose_topic = f"/world/{world}/dynamic_pose/info"
        self.gazebo = GazeboNode()
        if not self.gazebo.subscribe(Pose_V, self.pose_topic, self.on_pose):
            raise RuntimeError(f"Could not subscribe to {self.pose_topic}")
        self.create_timer(COMMAND_PERIOD_S, self.update)
        self.get_logger().info(f"Waiting for Gazebo pose and wrench bridge for {self.model}")

    def on_pose(self, message):
        for pose in message.pose:
            if pose.name == self.model:
                position = np.array([pose.position.x, pose.position.y, pose.position.z])
                q = np.array(
                    [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
                )
                if not np.isfinite(position).all() or not np.isfinite(q).all() or not np.any(q):
                    return

                stamp = message.header.stamp
                stamp_ns = stamp.sec * NANOSECONDS_PER_SECOND + stamp.nsec
                sample = PoseSample(stamp_ns, position, Rotation.from_quat(q))
                with self.pose_lock:
                    latest = self.latest_pose
                    if latest is not None and latest.stamp_ns == stamp_ns:
                        return
                    self.previous_pose = (
                        latest if latest is not None and latest.stamp_ns < stamp_ns else None
                    )
                    self.latest_pose = sample
                return

    def start(self, pose):
        position = pose.position_world_m
        rotation = pose.rotation_world_body
        end_s = 0.0
        for duration_s, x_m, y_m, z_m, roll_deg, pitch_deg, yaw_deg in self.waypoints:
            target_position = np.array([x_m, y_m, z_m])
            target_rotation = Rotation.from_euler(
                "xyz", [roll_deg, pitch_deg, yaw_deg], degrees=True
            )
            end_s += duration_s
            self.segments.append(
                Segment(
                    end_s,
                    duration_s,
                    position,
                    target_position - position,
                    rotation,
                    (rotation.inv() * target_rotation).as_rotvec(),
                )
            )
            position = target_position
            rotation = target_rotation
        self.start_stamp_ns = pose.stamp_ns
        self.phase = FlightPhase.FLYING
        self.get_logger().info(
            f"Manual route started with {len(self.segments)} segments over {end_s:.1f} sim s"
        )

    def stop(self, finished):
        if self.phase is FlightPhase.FLYING:
            self.wrench.publish(Wrench())
        self.phase = FlightPhase.FINISHED
        self.finished.publish(Bool(data=finished))

    def update(self):
        if self.phase is FlightPhase.FINISHED:
            return
        with self.pose_lock:
            pose = self.latest_pose
            previous = self.previous_pose
        if pose is None:
            return

        pose_age_s = (self.get_clock().now().nanoseconds - pose.stamp_ns) / NANOSECONDS_PER_SECOND
        if self.phase is FlightPhase.FLYING and (
            pose_age_s > MAX_POSE_AGE_S or pose.stamp_ns < self.start_stamp_ns
        ):
            self.get_logger().error("Manual route stopped because Gazebo pose is stale or reset")
            self.stop(False)
            return
        if previous is None:
            return

        if self.phase is FlightPhase.WAITING:
            if not self.wrench.get_subscription_count() or pose_age_s > MAX_POSE_AGE_S:
                self.ready_stamp_ns = None
                return
            if self.ready_stamp_ns is None or pose.stamp_ns < self.ready_stamp_ns:
                self.ready_stamp_ns = pose.stamp_ns
            ready_s = (pose.stamp_ns - self.ready_stamp_ns) / NANOSECONDS_PER_SECOND
            if ready_s < self.start_delay_s:
                return
            self.start(pose)

        elapsed_s = (pose.stamp_ns - self.start_stamp_ns) / NANOSECONDS_PER_SECOND
        if elapsed_s >= self.segments[-1].end_s:
            self.get_logger().info(f"Manual route finished in {elapsed_s:.1f} sim s")
            self.stop(True)
            return
        while elapsed_s >= self.segments[self.segment_index].end_s:
            self.segment_index += 1
            self.get_logger().info(f"Manual route segment {self.segment_index + 1}")
        segment = self.segments[self.segment_index]

        dt_s = (pose.stamp_ns - previous.stamp_ns) / NANOSECONDS_PER_SECOND
        velocity_world_m_s = (pose.position_world_m - previous.position_world_m) / dt_s
        rotation_body_world = pose.rotation_world_body.inv()
        omega_body_rad_s = -(rotation_body_world * previous.rotation_world_body).as_rotvec() / dt_s

        (
            target_position_world_m,
            target_velocity_world_m_s,
            target_accel_world_m_s2,
            target_rotation_world_body,
            target_omega_body_rad_s,
            target_angular_accel_body_rad_s2,
        ) = segment.reference(elapsed_s)
        position_error_world_m = target_position_world_m - pose.position_world_m
        position_error_m = np.linalg.norm(position_error_world_m)
        rotation_body_target = rotation_body_world * target_rotation_world_body
        attitude_error_body_rad = rotation_body_target.as_rotvec()
        attitude_error_deg = np.rad2deg(np.linalg.norm(attitude_error_body_rad))
        if (
            position_error_m > MAX_TRACKING_ERROR_M
            or attitude_error_deg > MAX_TRACKING_ATTITUDE_ERROR_DEG
        ):
            self.get_logger().error(
                f"Manual route stopped on segment {self.segment_index + 1} at {elapsed_s:.2f} s. "
                f"Tracking error {position_error_m:.2f} m and {attitude_error_deg:.1f} deg. "
                f"Gazebo position {pose.position_world_m.round(2).tolist()} m, "
                f"target {target_position_world_m.round(2).tolist()} m."
            )
            self.stop(False)
            return

        velocity_error_world_m_s = target_velocity_world_m_s - velocity_world_m_s
        accel_world_m_s2 = np.clip(
            target_accel_world_m_s2
            + POSITION_KP * position_error_world_m
            + POSITION_KD * velocity_error_world_m_s,
            -MAX_ACCEL_M_S2,
            MAX_ACCEL_M_S2,
        )
        force_body_n = MASS_KG * rotation_body_world.apply(accel_world_m_s2 - GRAVITY_WORLD_M_S2)

        omega_error_body_rad_s = (
            rotation_body_target.apply(target_omega_body_rad_s) - omega_body_rad_s
        )
        torque_body_nm = np.clip(
            INERTIA_BODY_KG_M2 * rotation_body_target.apply(target_angular_accel_body_rad_s2)
            + ATTITUDE_KP * attitude_error_body_rad
            + ATTITUDE_KD * omega_error_body_rad_s,
            -MAX_TORQUE_NM,
            MAX_TORQUE_NM,
        )
        command = Wrench()
        command.force.x, command.force.y, command.force.z = force_body_n.tolist()
        command.torque.x, command.torque.y, command.torque.z = torque_body_nm.tolist()
        self.wrench.publish(command)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = ManualFlightNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok() and node.phase is FlightPhase.FLYING:
                node.stop(False)
                node.wrench.wait_for_all_acked(Duration(seconds=COMMAND_SHUTDOWN_ACK_TIMEOUT_S))
            node.gazebo.unsubscribe(node.pose_topic)
            node.destroy_node()
        rclpy.try_shutdown()
