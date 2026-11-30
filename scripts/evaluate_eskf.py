#!/usr/bin/env python3
import argparse
import csv
import math
import signal
import sys
import time
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation, Slerp
from std_msgs.msg import Bool

FILTER_ERROR_STATES = (
    *(f"position_world_{axis}" for axis in "xyz"),
    *(f"velocity_world_{axis}" for axis in "xyz"),
    *(f"attitude_body_{axis}" for axis in "xyz"),
    *(f"gyro_bias_{axis}" for axis in "xyz"),
    *(f"accel_bias_{axis}" for axis in "xyz"),
    "ground_height",
)

FILTER_UPDATE_COLUMNS = (
    "stamp_ns",
    "sensor",
    "accepted",
    "residual_unit",
    "residual_0",
    "residual_1",
    *(f"gain_{state}_{component}" for component in range(2) for state in FILTER_ERROR_STATES),
    *(f"position_correction_world_{axis}_m" for axis in "xyz"),
)


@dataclass
class SamplingDiagnostics:
    estimate_time_s: np.ndarray
    truth_time_s: np.ndarray
    matched_estimate: np.ndarray
    interpolation_span_s: np.ndarray
    max_gap_s: float


def vector(message):
    return message.x, message.y, message.z


def pose_values(pose):
    return (*vector(pose.position), *vector(pose.orientation), pose.orientation.w)


def record(args):
    from vehicle_interfaces.msg import FilterUpdate

    estimates = {topic: [] for topic in args.estimate_topic}
    truth = []
    filter_updates = []
    finish_deadline = math.inf
    stop_requested = False

    def on_signal(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    sensors = {
        FilterUpdate.LIDAR: ("lidar", "m"),
        FilterUpdate.BAROMETER: ("barometer", "m"),
        FilterUpdate.OPTICAL_FLOW: ("optical_flow", "1/s"),
    }

    def on_estimate(message, topic):
        stamp = message.header.stamp
        estimates[topic].append(
            (
                stamp.sec * 10**9 + stamp.nanosec,
                *pose_values(message.pose.pose),
                *vector(message.twist.twist.linear),
            )
        )

    def on_finish(message):
        nonlocal finish_deadline
        status = "finished" if message.data else "stopped early"
        print(f"Manual route {status}. Saving the recording.", flush=True)
        finish_deadline = time.monotonic() + 0.25

    def on_filter_update(message):
        stamp = message.header.stamp
        sensor, unit = sensors[message.sensor]
        residual = list(message.residual)
        gain = list(message.kalman_gain)

        filter_updates.append(
            (
                stamp.sec * 10**9 + stamp.nanosec,
                sensor,
                int(message.accepted),
                unit,
                *residual,
                *([None] * (2 - len(residual))),
                *gain,
                *([None] * (2 * len(FILTER_ERROR_STATES) - len(gain))),
                *message.position_correction_world_m,
            )
        )

    def on_truth(message):
        stamp = message.header.stamp
        for pose in message.pose:
            if pose.name == args.model:
                truth.append((stamp.sec * 10**9 + stamp.nsec, *pose_values(pose)))
                break

    topic = f"/world/{args.world}/dynamic_pose/info"
    transport = Node()
    if not transport.subscribe(Pose_V, topic, on_truth):
        raise ValueError(f"Could not subscribe to Gazebo topic {topic}.")

    previous_handlers = {
        signum: signal.signal(signum, on_signal) for signum in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            node = rclpy.create_node("eskf_evaluation")
            try:
                for estimate_topic in estimates:
                    node.create_subscription(
                        Odometry,
                        estimate_topic,
                        lambda message, topic=estimate_topic: on_estimate(message, topic),
                        qos_profile_sensor_data,
                    )

                node.create_subscription(FilterUpdate, "/eskf/filter_update", on_filter_update, 128)
                if args.finish_topic:
                    node.create_subscription(
                        Bool,
                        args.finish_topic,
                        on_finish,
                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                    )

                print(
                    f"Recording {', '.join(estimates)} and Gazebo model {args.model!r}. "
                    "Press Ctrl+C to finish.",
                    flush=True,
                )

                deadline = time.monotonic() + args.duration if args.duration else math.inf

                while (
                    not stop_requested
                    and rclpy.ok()
                    and (remaining := min(deadline, finish_deadline) - time.monotonic()) > 0
                ):
                    rclpy.spin_once(node, timeout_sec=min(0.2, remaining))

            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
    finally:
        transport.unsubscribe(topic)
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
    return estimates, truth, filter_updates


def prepare(samples, name):
    if not samples:
        raise ValueError(f"No {name} samples received. Check the topic, model, and simulation.")

    timestamps = np.fromiter((sample[0] for sample in samples), dtype=np.int64)
    values = np.asarray([sample[1:] for sample in samples])

    # Keep one sample per timestamp and reject a capture spanning a simulator reset.
    if np.any(np.diff(timestamps) < 0):
        raise ValueError(f"{name} timestamps went backwards. Record one run between resets.")

    valid = np.isfinite(values).all(axis=1) & (np.linalg.norm(values[:, 3:7], axis=1) > 1e-8)
    timestamps, values = timestamps[valid], values[valid]
    timestamps, unique = np.unique(timestamps, return_index=True)

    if len(unique) < 2:
        raise ValueError(f"Need at least two valid {name} timestamps.")

    return timestamps, values[unique]


def save_capture(path, rows, columns):
    path.parent.mkdir(parents=True, exist_ok=True)

    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def compare(estimates, truth, max_gap, ground_z, yaw_offset_deg):
    t_est, estimates = prepare(estimates, "odometry")
    t_truth, truth = prepare(truth, "ground truth")

    origin = min(t_est[0], t_truth[0])

    t_est = (t_est - origin) * 1e-9
    t_truth = (t_truth - origin) * 1e-9

    matched_t, matched_est, positions, orientations, velocities = [], [], [], [], []
    interpolation_spans_s = []
    matched_estimate = np.zeros(len(t_est), dtype=bool)

    # Interpolate within continuous blocks only. Never differentiate across a missing span.
    boundaries = np.flatnonzero(np.diff(t_truth) > max_gap) + 1

    for block in np.split(np.arange(len(t_truth)), boundaries):
        if len(block) < 2:
            continue

        t = t_truth[block]
        mask = (t_est >= t[0]) & (t_est <= t[-1])

        if not np.any(mask):
            continue

        query = t_est[mask]
        matched_estimate |= mask

        right = np.searchsorted(t, query)
        left = np.maximum(right - 1, 0)

        interpolation_spans_s.append(np.where(t[right] == query, 0.0, t[right] - t[left]))
        position = truth[block, :3]
        velocity = np.gradient(position, t, axis=0)

        matched_t.append(query)
        matched_est.append(estimates[mask])
        positions.append(np.column_stack([np.interp(query, t, axis) for axis in position.T]))
        orientations.append(Slerp(t, Rotation.from_quat(truth[block, 3:7]))(query).as_quat())
        velocities.append(np.column_stack([np.interp(query, t, axis) for axis in velocity.T]))

    count = sum(len(block) for block in matched_t)
    if count < 2:
        raise ValueError("Need at least two odometry samples bracketed by nearby Gazebo poses.")

    elapsed = np.concatenate(matched_t)
    estimate = np.concatenate(matched_est)

    estimate_position = estimate[:, :3]
    estimate_attitude = Rotation.from_quat(estimate[:, 3:7])
    estimate_velocity = estimate_attitude.apply(estimate[:, 7:10])

    truth_position = np.concatenate(positions)
    truth_attitude = Rotation.from_quat(np.concatenate(orientations))
    truth_velocity = np.concatenate(velocities)

    if yaw_offset_deg is None:
        # Choose the fixed world-to-odom yaw from the first matched body headings.
        estimate_forward = estimate_attitude[0].apply([1, 0, 0])
        truth_forward = truth_attitude[0].apply([1, 0, 0])
        yaw_offset_deg = math.degrees(
            math.atan2(estimate_forward[1], estimate_forward[0])
            - math.atan2(truth_forward[1], truth_forward[0])
        )

    yaw_offset_deg = (yaw_offset_deg + 180.0) % 360.0 - 180.0
    alignment = Rotation.from_euler("z", yaw_offset_deg, degrees=True)

    truth_position = alignment.apply(truth_position)
    truth_position[:, :2] += estimate_position[0, :2] - truth_position[0, :2]
    truth_position[:, 2] -= ground_z
    truth_velocity = alignment.apply(truth_velocity)
    truth_attitude = alignment * truth_attitude

    attitude_error = np.rad2deg((truth_attitude.inv() * estimate_attitude).as_rotvec())

    return (
        elapsed - elapsed[0],
        estimate_position,
        truth_position,
        estimate_velocity,
        truth_velocity,
        attitude_error,
        count,
        len(estimates),
        yaw_offset_deg,
        SamplingDiagnostics(
            t_est, t_truth, matched_estimate, np.concatenate(interpolation_spans_s), max_gap
        ),
    )


def save_figure(plt, figure, output, filename):
    figure.savefig(output / filename, dpi=150)
    plt.close(figure)


def save_detail_plots(plt, output, t, tracks, z_error_m, errors):
    time_label = "Elapsed simulation time (s)"

    figure, path = plt.subplots(figsize=(13, 10), layout="constrained")
    for position, _, label, style in tracks:
        (line,) = path.plot(position[:, 0], position[:, 1], style, label=label)
        path.plot(*position[0, :2], marker="o", fillstyle="none", color=line.get_color())
        path.plot(*position[-1, :2], marker="x", color=line.get_color())

    path.set(
        title="Horizontal trajectory in odometry frame (○ start, × end)",
        xlabel="X (m)",
        ylabel="Y (m)",
        aspect="equal",
    )
    path.grid(alpha=0.25)
    path.legend()
    save_figure(plt, figure, output, "trajectory.png")

    figure, (height, height_error) = plt.subplots(
        2, 1, sharex=True, figsize=(14, 8), layout="constrained"
    )
    figure.suptitle("Height in odometry frame")
    for position, _, label, style in tracks:
        height.plot(t, position[:, 2], style, label=label)

    height.legend()
    height.set_ylabel("Z (m)")
    height_error.axhline(0, color="0.5", linewidth=0.8)
    height_error.plot(t, z_error_m, color="tab:red")
    height_error.set(xlabel=time_label, ylabel="ESKF − Gazebo Z (m)")

    for axis in (height, height_error):
        axis.grid(alpha=0.25)

    save_figure(plt, figure, output, "height.png")

    figure, axes = plt.subplots(4, 1, sharex=True, figsize=(14, 11), layout="constrained")
    figure.suptitle("Linear velocity in odometry frame")

    for _, velocity, label, style in tracks:
        axes[0].plot(t, np.linalg.norm(velocity, axis=1), style, label=label)
        for index, axis in enumerate(axes[1:]):
            axis.plot(t, velocity[:, index], style, label=label)
    axes[0].legend()

    for axis, label in zip(axes, ("Speed", "X", "Y", "Z")):
        axis.set_ylabel(f"{label} (m/s)")
        axis.grid(alpha=0.25)

    axes[-1].set_xlabel(time_label)
    save_figure(plt, figure, output, "velocity.png")

    figure, axes = plt.subplots(3, 1, sharex=True, figsize=(14, 10), layout="constrained")
    figure.suptitle("ESKF errors relative to aligned Gazebo ground truth")

    for axis, (title, values, unit) in zip(axes, errors):
        axis.axhline(0, color="0.5", linewidth=0.8)
        axis.plot(t, values, label=["X", "Y", "Z"])
        axis.plot(t, np.linalg.norm(values, axis=1), "--", color="0.2", label="Magnitude")
        axis.set(title=title, ylabel=unit)
        axis.grid(alpha=0.25)

    axes[0].legend(ncols=4)
    axes[-1].set_xlabel(time_label)
    save_figure(plt, figure, output, "errors.png")


def save_diagnostics(plt, output, sampling, errors):
    figure, axes = plt.subplots(2, 3, figsize=(15, 8), layout="constrained")
    figure.suptitle("ESKF evaluation diagnostics")
    cadence, coverage, interpolation = axes[0]
    time_label = "Simulation time since first valid sample (s)"

    for time_s, label in (
        (sampling.truth_time_s, "Gazebo"),
        (sampling.estimate_time_s, "ESKF"),
    ):
        cadence.plot(time_s[1:], np.diff(time_s) * 1e3, ".", markersize=2, label=label)

    cadence.set(title="Sample intervals", xlabel=time_label, ylabel="Interval (ms)", yscale="log")
    cadence.legend(markerscale=3)

    matched = sampling.matched_estimate
    coverage.plot(sampling.estimate_time_s[matched], np.ones(np.count_nonzero(matched)), "|")

    unmatched = sampling.estimate_time_s[~matched]
    coverage.plot(unmatched, np.zeros(len(unmatched)), "|", color="tab:red")
    coverage.set(
        title=f"Ground-truth coverage ({np.mean(matched):.1%} matched)",
        xlabel=time_label,
        yticks=[0, 1],
        yticklabels=["Unmatched", "Matched"],
        ylim=(-0.5, 1.5),
    )

    interpolation.plot(
        sampling.estimate_time_s[matched], sampling.interpolation_span_s * 1e3, ".", markersize=2
    )

    interpolation.axhline(
        sampling.max_gap_s * 1e3, color="tab:red", linestyle="--", label="Gap limit"
    )

    interpolation.set(title="Gazebo pose bracket span", xlabel=time_label, ylabel="Interval (ms)")
    interpolation.legend()

    for axis, (title, values, unit) in zip(axes[1], errors):
        magnitude = np.sort(np.linalg.norm(values, axis=1))
        percentile = np.arange(1, len(magnitude) + 1) * (100.0 / len(magnitude))
        p95 = np.percentile(magnitude, 95)

        axis.step(np.r_[magnitude[0], magnitude], np.r_[0, percentile], where="post")
        axis.axvline(p95, color="tab:red", linestyle="--", label=f"P95 = {p95:.3g} {unit}")
        axis.set(
            title=f"{title} distribution",
            xlabel=f"Error magnitude ({unit})",
            ylabel="Samples at or below (%)",
            ylim=(0, 101),
        )

        axis.legend()
    for axis in axes.flat:
        axis.grid(alpha=0.25)
    save_figure(plt, figure, output, "diagnostics.png")


def save_report(output, result):
    from matplotlib import use

    use("Agg")
    from matplotlib import pyplot as plt

    t, pos, truth_pos, vel, truth_vel, angle_error, count, total, yaw_offset, sampling = result
    pos_error = pos - truth_pos
    vel_error = vel - truth_vel
    tracks = ((truth_pos, truth_vel, "Gazebo", "-"), (pos, vel, "ESKF", "--"))
    errors = (
        ("Position error", pos_error, "m"),
        ("Linear velocity error", vel_error, "m/s"),
        ("Attitude error (body axes)", angle_error, "deg"),
    )

    groups = {
        "estimate_position_m": pos,
        "truth_position_m": truth_pos,
        "position_error_m": pos_error,
        "estimate_velocity_m_s": vel,
        "truth_velocity_m_s": truth_vel,
        "velocity_error_m_s": vel_error,
        "attitude_error_deg": angle_error,
    }

    columns = ["elapsed_sim_s", *(f"{field}_{axis}" for field in groups for axis in "xyz")]

    output.mkdir(parents=True, exist_ok=True)

    np.savetxt(
        output / "samples.csv",
        np.column_stack([t, *groups.values()]),
        fmt="%.9g",
        delimiter=",",
        header=",".join(columns),
        comments="",
    )

    figure, axes = plt.subplots(2, 3, figsize=(13, 7), layout="constrained")
    figure.suptitle("ESKF vs. Gazebo ground truth")

    path, height, speed, position, velocity, attitude = axes.flat

    for values, velocities, label, _ in tracks:
        path.plot(values[:, 0], values[:, 1], label=label)
        height.plot(t, values[:, 2], label=label)
        speed.plot(t, np.linalg.norm(velocities, axis=1), label=label)

    path.set(title="Horizontal trajectory", xlabel="X (m)", ylabel="Y (m)", aspect="equal")
    path.legend()

    height.set(title="Height", ylabel="Z (m)")
    speed.set(title="Linear speed", ylabel="Speed (m/s)")

    for axis, (title, values, unit) in zip((position, velocity, attitude), errors):
        axis.plot(t, values)
        axis.set(title=title, ylabel=unit)

    attitude.legend(["X", "Y", "Z"], ncols=3)

    for axis in (height, speed, position, velocity, attitude):
        axis.set_xlabel("Elapsed simulation time (s)")

    for axis in axes.flat:
        axis.grid(alpha=0.25)

    save_figure(plt, figure, output, "report.png")
    save_diagnostics(plt, output, sampling, errors)
    save_detail_plots(plt, output, t, tracks, pos_error[:, 2], errors)

    summary = [
        f"Matched {count}/{total} valid odometry samples over {t[-1]:.2f} sim s.",
        f"World-to-odom yaw offset: {yaw_offset:+.2f} deg.",
        "Error magnitude                 RMSE        P95        Max",
    ]

    for label, error, unit in (
        ("Position", pos_error, "m"),
        ("Linear velocity", vel_error, "m/s"),
        ("Attitude", angle_error, "deg"),
    ):
        norm = np.linalg.norm(error, axis=1)
        rmse = np.sqrt(np.mean(norm**2))
        summary.append(
            f"{label:16s} ({unit:3s})  {rmse:10.4f} {np.percentile(norm, 95):10.4f}"
            f" {max(norm):10.4f}"
        )

    message = "\n".join(summary)
    (output / "summary.txt").write_text(f"{message}\n", encoding="utf-8")
    print(f"{message}\nReport saved to {output.resolve()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--estimate-topic", action="append", help="Odometry topic, repeatable")
    parser.add_argument("--finish-topic", help="Stop recording when this Bool topic publishes")
    parser.add_argument("--world", default="fast_world", help="Gazebo world name")
    parser.add_argument("--model", default="my_robot", help="Gazebo model at the body origin")
    parser.add_argument("--duration", type=float, help="Stop after this many wall-clock seconds")
    parser.add_argument(
        "--max-gap",
        type=float,
        default=0.05,
        help="Max interpolation gap between Gazebo poses in sim seconds",
    )

    parser.add_argument(
        "--ground-z",
        type=float,
        default=0.0,
        help="Gazebo Z coordinate corresponding to odometry Z=0, in metres",
    )

    parser.add_argument(
        "--yaw-offset-deg",
        type=float,
        help="Known world-to-odom yaw offset, default uses the first matched pair",
    )

    parser.add_argument(
        "--output",
        type=Path,
        default=(Path("log/eskf-evaluation") / datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")),
    )

    args = parser.parse_args()

    if args.estimate_topic is None:
        args.estimate_topic = ["/odometry/filtered"]

    for name in ("duration", "max_gap"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error(f"--{name.replace('_', '-')} must be positive and finite")

    if not math.isfinite(args.ground_z) or (
        args.yaw_offset_deg is not None and not math.isfinite(args.yaw_offset_deg)
    ):
        parser.error("Ground height and yaw offset must be finite")

    try:
        estimates, truth, filter_updates = record(args)
        save_capture(args.output / "filter_updates.csv", filter_updates, FILTER_UPDATE_COLUMNS)

        pose_columns = ("stamp_ns", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")
        save_capture(args.output / "gazebo_truth.csv", truth, pose_columns)

        for topic, samples in estimates.items():
            output = args.output if len(estimates) == 1 else args.output / topic.strip("/")
            velocity_columns = tuple(f"v{axis}_body_m_s" for axis in "xyz")
            save_capture(output / "raw_odometry.csv", samples, pose_columns + velocity_columns)

        for topic, samples in estimates.items():
            output = args.output if len(estimates) == 1 else args.output / topic.strip("/")
            result = compare(samples, truth, args.max_gap, args.ground_z, args.yaw_offset_deg)
            save_report(output, result)

    except (ValueError, OSError, ImportError) as error:
        print(f"ESKF evaluation failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
