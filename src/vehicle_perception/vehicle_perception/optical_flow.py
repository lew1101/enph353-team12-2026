import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from numpy.typing import NDArray
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from vehicle_interfaces.msg import OpticalFlow


class OpticalFlowNode(Node):
    def __init__(self):
        super().__init__("optical_flow_node")

        def required(name, kind, minimum: float = 0.0, maximum: float = np.inf):
            self.declare_parameter(name, kind)

            value = self.get_parameter(name).value

            if value is None or not np.isfinite(value) or not minimum <= value <= maximum:
                raise ValueError(f"{name} must be finite and in [{minimum}, {maximum}].")
            return value

        self.max_corners = required("max_corners", Parameter.Type.INTEGER, 1)
        self.corner_quality_level = required("corner_quality_level", Parameter.Type.DOUBLE, 0.0, 1)
        self.min_corner_distance_px = required("min_corner_distance_px", Parameter.Type.DOUBLE)
        self.roi_min_fraction = required("roi_min_fraction", Parameter.Type.DOUBLE, 0, 1)
        self.roi_max_fraction = required("roi_max_fraction", Parameter.Type.DOUBLE, 0, 1)
        self.lk_window_size_px = required("lk_window_size_px", Parameter.Type.INTEGER, 3)
        self.lk_max_pyramid_level = required("lk_max_pyramid_level", Parameter.Type.INTEGER)
        self.min_inliers = required("min_inliers", Parameter.Type.INTEGER, 4)
        self.ransac_threshold_px = required("ransac_threshold_px", Parameter.Type.DOUBLE, 0.0)
        self.flow_std_floor = required("flow_std_floor", Parameter.Type.DOUBLE)
        self.min_spread = required("min_spread", Parameter.Type.DOUBLE)
        self.ransac_max_iterations = required("ransac_max_iterations", Parameter.Type.INTEGER, 1)
        self.ransac_confidence = required("ransac_confidence", Parameter.Type.DOUBLE)
        self.ransac_refine_iterations = required("ransac_refine_iterations", Parameter.Type.INTEGER)

        if self.roi_min_fraction >= self.roi_max_fraction:
            raise ValueError("roi_min_fraction must be less than roi_max_fraction.")
        if not 0 < self.ransac_confidence < 1:
            raise ValueError("ransac_confidence must be strictly between zero and one.")

        self._cv_bridge = CvBridge()

        self._prev_gray = None
        self._prev_stamp = None

        self._K: NDArray[np.float64] | None = None
        self._camera_info_sub = self.create_subscription(
            CameraInfo,
            "/optical_flow/camera_info",
            self.on_camera_info,
            qos_profile_sensor_data,
        )

        self._image_feed_sub = self.create_subscription(
            Image,
            "optical_flow/image_raw",
            self.on_image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        self._flow_pub = self.create_publisher(
            OpticalFlow,
            "optical_flow/normalized",
            qos_profile_sensor_data,
        )

    def on_camera_info(self, msg: CameraInfo) -> None:
        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if not np.isfinite(K).all() or K[0, 0] <= 0.0 or K[1, 1] <= 0.0:
            self.get_logger().warning(
                "Waiting for valid optical-flow camera calibration.",
                throttle_duration_sec=5.0,
            )
            return
        if self._K is None or not np.array_equal(self._K, K):
            self._K = K
            self._prev_gray = None
            self._prev_stamp = None
            self.get_logger().info("Received optical-flow camera calibration.")

    def on_image_callback(self, msg: Image) -> None:
        if self._K is None:
            self.get_logger().warning(
                "Waiting for /optical_flow/camera_info before processing images.",
                throttle_duration_sec=5.0,
            )
            return
        try:
            gray = self._cv_bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except CvBridgeError as exc:
            self.get_logger().warning(f"Image conversion failed: {exc}")
            return

        stamp = Time.from_msg(msg.header.stamp)

        try:
            if self._prev_gray is not None and self._prev_stamp is not None:
                interval_ns = (stamp - self._prev_stamp).nanoseconds
                if interval_ns <= 0 or gray.shape != self._prev_gray.shape:
                    return
                dt = interval_ns * 1e-9

                tracks = self.track_features(gray)
                if tracks is None:
                    return

                prev_points, curr_points = tracks

                flow_result = self.estimate_centre_flow(prev_points, curr_points, dt)
                if flow_result is None:
                    return

                flow, flow_cov = flow_result
                midpoint = self._prev_stamp + Duration(nanoseconds=interval_ns // 2)

                self._flow_pub.publish(
                    OpticalFlow(
                        header=Header(stamp=midpoint.to_msg(), frame_id=msg.header.frame_id),
                        flow=flow.tolist(),
                        covariance=flow_cov.ravel(order="C").tolist(),
                        dt=dt,
                        num_features_tracked=len(prev_points),
                    )
                )

        finally:
            self._prev_gray = gray.copy()
            self._prev_stamp = stamp

    def estimate_centre_flow(
        self,
        prev_points,
        curr_points,
        dt,
    ):
        if not np.isfinite(dt) or dt <= 0.0:
            return None

        if prev_points.shape != curr_points.shape:
            raise ValueError("Point arrays must have matching shapes.")

        if len(prev_points) < self.min_inliers:
            return None

        # just in case, make sure the right shape
        p0 = np.asarray(prev_points, dtype=np.float64).reshape(-1, 2)
        p1 = np.asarray(curr_points, dtype=np.float64).reshape(-1, 2)

        if self._K is None:
            return None

        fx = self._K[0, 0]
        fy = self._K[1, 1]
        cx = self._K[0, 2]
        cy = self._K[1, 2]

        f = np.array([fx, fy], dtype=np.float32)
        c = np.array([cx, cy], dtype=np.float32)

        n_p0 = (p0 - c) / f
        n_p1 = (p1 - c) / f

        threshold = self.ransac_threshold_px / np.sqrt(fx * fy)

        # model = [M | t]
        # RANSAC fits rotation, uniform scale, and translation.
        model, mask = cv2.estimateAffinePartial2D(
            n_p0,
            n_p1,
            method=cv2.RANSAC,
            ransacReprojThreshold=threshold,
            maxIters=self.ransac_max_iterations,
            confidence=self.ransac_confidence,
            refineIters=self.ransac_refine_iterations,
        )

        if model is None or mask is None:
            return None

        inliers = mask.ravel().astype(bool)

        n_p0 = n_p0[inliers]
        n_p1 = n_p1[inliers]
        n = len(n_p0)

        if n < max(self.min_inliers, 4):
            return None

        dev = n_p0 - n_p0.mean(axis=0)
        spread = np.linalg.svd(dev, compute_uv=False)
        if spread[-1] / np.sqrt(n) < self.min_spread:
            return None

        R = model[:, :2]
        t = model[:, 2]

        flow = t / dt

        # p1_hat = R*p0 + t
        # => p1_hat^T = p0^T * R^T + t^T
        n_p1_pred = n_p0 @ R.T + t

        residual_flow = (n_p1 - n_p1_pred) / dt

        # assume independent track errors, with equal covariance

        # Retain a conservative residual variance with n-3 degrees of freedom.
        track_cov = residual_flow.T @ residual_flow / (n - 3)

        # transfer to homogenous coords
        B = np.column_stack((n_p0, np.ones(n)))

        # fitted flow at the centre selects the translational component only
        centre = np.array([0.0, 0.0, 1.0])  # (0, 0)
        centre_leverage = centre @ np.linalg.solve(B.T @ B, centre)

        flow_cov = centre_leverage * track_cov
        flow_cov += self.flow_std_floor**2 * np.eye(2)

        flow_cov = 0.5 * (flow_cov + flow_cov.T)  # enforce symmetry

        return flow, flow_cov

    def track_features(
        self, gray: NDArray[np.uint8]
    ) -> tuple[NDArray[np.float32], NDArray[np.float32]] | None:
        p0: NDArray[np.float32] | None
        p1: NDArray[np.float32] | None
        status: NDArray[np.uint8] | None

        if self._prev_gray is None:
            return

        height, width = self._prev_gray.shape

        mask = np.zeros((height, width), dtype=np.uint8)
        mask[
            int(self.roi_min_fraction * height) : int(self.roi_max_fraction * height),
            int(self.roi_min_fraction * width) : int(self.roi_max_fraction * width),
        ] = 255

        p0 = cv2.goodFeaturesToTrack(
            self._prev_gray,
            maxCorners=self.max_corners,
            qualityLevel=self.corner_quality_level,
            minDistance=self.min_corner_distance_px,
            mask=mask,
        )

        if p0 is None:
            return

        p1, status, _ = cv2.calcOpticalFlowPyrLK(
            self._prev_gray,
            gray,
            p0,
            None,
            winSize=(self.lk_window_size_px, self.lk_window_size_px),
            maxLevel=self.lk_max_pyramid_level,
        )

        if p1 is None or status is None:
            return

        p0 = p0.reshape(-1, 2)
        p1 = p1.reshape(-1, 2)
        valid = (
            status.ravel().astype(bool)
            & np.isfinite(p0).all(axis=1)
            & np.isfinite(p1).all(axis=1)
            & (p1[:, 0] >= 0)
            & (p1[:, 0] < width)
            & (p1[:, 1] >= 0)
            & (p1[:, 1] < height)
        )

        return p0[valid], p1[valid]
