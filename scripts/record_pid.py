#!/usr/bin/env python3
"""Record PID inputs, outputs, and Gazebo pose.

Use in place of the competition executable with the same ROS parameter files.
"""

import argparse
import json
import math
import signal
import sys
import time
from datetime import UTC, datetime
from pathlib import Path

import quaternion as npq
import rclpy
from evaluate_eskf import pose_values, save_capture, vector
from geometry_msgs.msg import Wrench
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.wrench_pb2 import Wrench as GazeboWrench
from gz.transport13 import Node as GazeboNode
from rclpy.executors import ExternalShutdownException
from rclpy.publisher import Publisher
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from vehicle_control.controller_node import FlightControllerNode

WRENCH_COLUMNS = (
    *(f"force_body_{axis}_n" for axis in "xyz"),
    *(f"torque_body_{axis}_nm" for axis in "xyz"),
)
TRUTH_COLUMNS = (
    "stamp_ns",
    *(f"position_world_{axis}_m" for axis in "xyz"),
    *(f"q_world_body_{axis}" for axis in "xyzw"),
)
CONTROL_COLUMNS = (
    "stamp_ns",
    "odom_stamp_ns",
    "command_monotonic_ns",
    "waypoint",
    "holding",
    *(f"reference_position_world_{axis}_m" for axis in "xyz"),
    *(f"reference_velocity_world_{axis}_m_s" for axis in "xyz"),
    *(f"reference_acceleration_world_{axis}_m_s2" for axis in "xyz"),
    *(f"reference_q_world_body_{axis}" for axis in "wxyz"),
    *(f"target_q_world_body_{axis}" for axis in "wxyz"),
    *(f"reference_omega_ref_{axis}_rad_s" for axis in "xyz"),
    *(f"estimate_position_world_{axis}_m" for axis in "xyz"),
    *(f"estimate_velocity_world_{axis}_m_s" for axis in "xyz"),
    *(f"estimate_q_world_body_{axis}" for axis in "wxyz"),
    *(f"estimate_omega_body_{axis}_rad_s" for axis in "xyz"),
    *(f"command_acceleration_world_{axis}_m_s2" for axis in "xyz"),
    *WRENCH_COLUMNS,
)
NANOSECONDS_PER_SECOND = 1_000_000_000


class RecordingController(FlightControllerNode):
    def __init__(self):
        self.commands = []
        self.control_samples = []
        self._recorded_control_s = None
        super().__init__()

    def create_publisher(self, msg_type, topic, qos_profile, **kwargs):
        if msg_type is Wrench and topic == "vehicle/wrench_cmd":
            record = self._record_wrench

            class RecordingPublisher(Publisher):
                def publish(self, msg):
                    sent_ns = time.monotonic_ns()
                    super().publish(msg)
                    record(msg, sent_ns)

            kwargs["publisher_class"] = RecordingPublisher
        return super().create_publisher(msg_type, topic, qos_profile, **kwargs)

    def _record_wrench(self, msg, sent_ns):
        force_body_n = vector(msg.force)
        wrench = (*force_body_n, *vector(msg.torque))
        self.commands.append((sent_ns, *wrench))
        controller = self._controller
        odom = self._odom_sample
        control_s = self._last_control_s
        if controller is None or odom is None or control_s is None:
            return
        if control_s == self._recorded_control_s:
            return
        self._recorded_control_s = control_s

        pos_ref = controller.position_reference
        att_model = controller._att_ref_model
        settings = self._config.controller_config
        rotation_world_body = npq.as_rotation_matrix(odom.q_world_body)
        accel_world_m_s2 = rotation_world_body @ force_body_n / settings.mass_kg
        accel_world_m_s2[2] -= settings.gravity_m_s2
        self.control_samples.append(
            (
                round(control_s * NANOSECONDS_PER_SECOND),
                round(odom.stamp_s * NANOSECONDS_PER_SECOND),
                sent_ns,
                controller.target_waypoint.name,
                int(controller.holding),
                *pos_ref.pos_m,
                *pos_ref.vel_m_s,
                *pos_ref.accel_m_s2,
                *npq.as_float_array(att_model.ref.q),
                *npq.as_float_array(att_model.q_cmd),
                *att_model.ref.omega,
                *odom.position_world_m,
                *odom.velocity_world_m_s,
                *npq.as_float_array(odom.q_world_body),
                *odom.omega_body_rad_s,
                *accel_world_m_s2,
                *wrench,
            )
        )

    def metadata(self):
        settings = self._config.controller_config
        planner = settings.pos_ref_model_config
        metadata = {
            "controller_hz": self._config.control_freq_hz,
            "mass_kg": settings.mass_kg,
            "gravity_m_s2": settings.gravity_m_s2,
            "position_tolerance_m": self._config.settle_pos_tol_m,
            "speed_tolerance_m_s": self._config.settle_speed_tol_m_s,
            "yaw_tolerance_rad": self.SETTLE_YAW_TOL_RAD,
            "settle_dwell_s": self.SETTLE_DWELL_S,
            "attitude_reference_natural_frequency_rad_s": settings.att_ref_natural_freq_rad_s,
            "reference_speed_limit_m_s": planner.speed_max_m_s,
            "reference_acceleration_limit_m_s2": planner.accel_max_m_s2,
            "reference_force_limit_n": planner.force_plan_N,
            "last_flight_state": self._state.value,
        }
        for name, pid in (
            ("position", settings.pos_pid_config),
            ("attitude", settings.att_pid_config),
        ):
            metadata[name] = {
                "kp": pid.kp.tolist(),
                "ki": pid.ki.tolist(),
                "kd": pid.kd.tolist(),
                "output_limit": pid.output_limit,
            }
        return metadata


def record(args, stop_requested):
    truth = []
    arrivals = []
    transport = GazeboNode()
    truth_topic = f"/world/{args.world}/dynamic_pose/info"

    def on_truth(msg):
        for pose in msg.pose:
            if pose.name == args.model:
                stamp = msg.header.stamp
                truth.append((stamp.sec * NANOSECONDS_PER_SECOND + stamp.nsec, *pose_values(pose)))
                break

    def on_wrench(msg):
        arrivals.append((time.monotonic_ns(), *vector(msg.force), *vector(msg.torque)))

    if not transport.subscribe(Pose_V, truth_topic, on_truth):
        raise RuntimeError(f"Unable to subscribe to {truth_topic}.")
    try:
        if not transport.subscribe(GazeboWrench, args.gz_wrench_topic, on_wrench):
            raise RuntimeError(f"Unable to subscribe to {args.gz_wrench_topic}.")
        try:
            controller = RecordingController()
            try:
                deadline = time.monotonic() + args.duration if args.duration else math.inf
                while (
                    rclpy.ok()
                    and not stop_requested()
                    and (remaining := deadline - time.monotonic()) > 0
                ):
                    rclpy.spin_once(controller, timeout_sec=min(0.2, remaining))
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                try:
                    if rclpy.ok():
                        controller.stop()
                finally:
                    controller.destroy_node()
        finally:
            transport.unsubscribe(args.gz_wrench_topic)
    finally:
        transport.unsubscribe(truth_topic)

    args.output.mkdir(parents=True, exist_ok=False)
    save_capture(args.output / "control.csv", controller.control_samples, CONTROL_COLUMNS)
    save_capture(args.output / "gazebo_truth.csv", truth, TRUTH_COLUMNS)
    save_capture(
        args.output / "ros_wrench.csv", controller.commands, ("monotonic_ns", *WRENCH_COLUMNS)
    )
    save_capture(args.output / "gazebo_wrench.csv", arrivals, ("monotonic_ns", *WRENCH_COLUMNS))
    metadata = controller.metadata()
    metadata.update(
        world=args.world,
        model=args.model,
        gazebo_wrench_topic=args.gz_wrench_topic,
    )
    (args.output / "controller.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(
        f"Saved {len(controller.control_samples)} control samples, {len(truth)} Gazebo poses, "
        f"and {len(arrivals)} Gazebo wrench arrivals to {args.output}.",
        flush=True,
    )
    return 0 if controller.control_samples and truth and arrivals else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="fast_world")
    parser.add_argument("--model", default="my_robot")
    parser.add_argument("--gz-wrench-topic", default="/vehicle/wrench_cmd")
    parser.add_argument("--duration", type=float, help="Maximum recording time in wall seconds.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("log/pid-tuning") / datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ"),
    )
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and positive.")
    if args.output.exists():
        parser.error(f"Output path already exists: {args.output}")

    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        return record(args, lambda: stopping)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
