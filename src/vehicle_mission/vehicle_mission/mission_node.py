from dataclasses import dataclass
from enum import StrEnum, auto

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vehicle_control.controller_node import FlightState

from vehicle_interfaces.srv import CropBoard

SCORED_CLUE_COUNT = 8
MAX_CLUE_LENGTH = 12
ROUND_DURATION_S = 240.0
TIMER_START_ID = 0
TIMER_STOP_ID = -1
TIMER_PLACEHOLDER = "NA"


class MissionState(StrEnum):
    WAITING_TO_START = auto()
    FLYING = auto()
    INSPECTING = auto()
    ADVANCING = auto()
    DONE = auto()


@dataclass(frozen=True, slots=True)
class MissionNodeConfig:
    team: str
    password: str
    inspection_timeout_s: float
    crop_retry_period_s: float
    clue_ids: tuple[int, ...]
    advance_retry_period_s: float
    score_stop_delay_s: float


class MissionNode(Node):
    ADVANCE_LOG_THROTTLE_S = 2.0

    MISSION_STATE_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    FLIGHT_STATE_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )

    def __init__(self):
        super().__init__("mission_node")

        self._config = MissionNodeConfig(
            team=self._declare_param_str("team"),
            password=self._declare_param_str("password"),
            inspection_timeout_s=self._declare_param_double("inspection_timeout_s"),
            crop_retry_period_s=self._declare_param_double(
                "crop_retry_period_s", default=0.35, minimum=0.01
            ),
            clue_ids=self._declare_clue_ids(),
            advance_retry_period_s=self._declare_param_double(
                "advance_retry_period_s", default=0.25
            ),
            score_stop_delay_s=self._declare_param_double("score_stop_delay_s", default=0.2),
        )

        self._mission_state: MissionState = MissionState.WAITING_TO_START
        self._flight_state: FlightState | None = None

        self._segment_tracking_seen = False
        self._advance_request: Future | None = None
        self._crop_request: Future | None = None
        self._inspection_index = -1
        self._awaiting_clue_result = False
        self._score_started = False

        self._state_pub = self.create_publisher(String, "~/state", self.MISSION_STATE_QOS)
        self._score_pub = self.create_publisher(String, "score_tracker", 10)
        self._board_crop_pub = self.create_publisher(Image, "vision/board_crop", 1)

        self.create_subscription(
            String, "flight_controller/state", self._on_flight_state, self.FLIGHT_STATE_QOS
        )
        self._clue_result_sub = self.create_subscription(
            String, "~/clue_result", self._on_clue_result, 1
        )

        self._state_pub.publish(String(data=self._mission_state.value))

        self._advance_client = self.create_client(Trigger, "flight_controller/advance_route")
        self._crop_client = self.create_client(CropBoard, "vision/crop_board")

        self._inspection_timer = self.create_timer(
            self._config.inspection_timeout_s, self._on_inspection_timeout, autostart=False
        )
        self._crop_retry_timer = self.create_timer(
            self._config.crop_retry_period_s, self._try_crop_board, autostart=False
        )

        self._advance_retry_timer = self.create_timer(
            self._config.advance_retry_period_s, self._try_advance, autostart=False
        )

        self._score_stop_timer = self.create_timer(
            self._config.score_stop_delay_s, self.stop, autostart=False
        )
        self._round_timer = self.create_timer(ROUND_DURATION_S, self.stop, autostart=False)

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

    def _declare_clue_ids(self) -> tuple[int, ...]:
        value = self.declare_parameter("clue_ids", Parameter.Type.INTEGER_ARRAY).value
        if (
            not value
            or len(value) != len(set(value))
            or any(clue_id < 1 or clue_id > SCORED_CLUE_COUNT for clue_id in value)
        ):
            raise ValueError("clue_ids must give distinct board IDs in route order (1–8).")
        return tuple(value)

    def _set_state(self, mission_state: MissionState) -> None:
        if mission_state != self._mission_state:
            self._mission_state = mission_state
            self._state_pub.publish(String(data=mission_state.value))

    def _publish_score(self, clue_id: int, text: str) -> None:
        data = f"{self._config.team},{self._config.password},{clue_id},{text}"
        self._score_pub.publish(String(data=data))

        self.get_logger().info(f"Published clue: {data}")

    def _on_flight_state(self, msg: String) -> None:
        if self._mission_state is MissionState.DONE:
            return

        try:
            self._flight_state = FlightState(msg.data)
        except ValueError:
            return

        if self._flight_state is FlightState.ABORTED:
            self.get_logger().error("the flight controller aborted the flight.")
            self.stop()
            return

        if self._flight_state is FlightState.TRACKING:
            self._segment_tracking_seen = True

        if self._mission_state is MissionState.FLYING:
            self._check_arrival()
        else:
            self._try_advance()

    def _try_advance(self) -> None:
        match self._mission_state:
            case MissionState.WAITING_TO_START:
                expected_flight_state = FlightState.READY
            case MissionState.ADVANCING:
                expected_flight_state = FlightState.SETTLED
            case MissionState.FLYING | MissionState.INSPECTING | MissionState.DONE:
                return

        if self._flight_state is not expected_flight_state:
            # wait for a flight-state update before trying again.
            self._advance_retry_timer.cancel()
            return

        if self._advance_request is not None:
            # wait for the outstanding advance request to finish.
            self.get_logger().info(
                "waiting for outstanding advance request to finish",
                throttle_duration_sec=self.ADVANCE_LOG_THROTTLE_S,
            )
            return

        # require a score tracker subscriber before starting scoring.
        score_ready = self._score_started or self._score_pub.get_subscription_count() > 0
        if not score_ready or not self._advance_client.service_is_ready():
            waiting_for = (
                "a score tracker subscriber" if not score_ready else "the advance-route service"
            )
            self.get_logger().info(
                f"waiting for {waiting_for}",
                throttle_duration_sec=self.ADVANCE_LOG_THROTTLE_S,
            )
            self._schedule_advance_retry()
            return

        self._advance_retry_timer.cancel()
        if not self._score_started:
            # send the timer start signal before the first advance request.
            self._publish_score(TIMER_START_ID, TIMER_PLACEHOLDER)
            self._score_started = True
            self._round_timer.reset()
            self.get_logger().info("sent the score tracker timer start signal")

        self._segment_tracking_seen = False
        self._advance_request = self._advance_client.call_async(Trigger.Request())
        self._advance_request.add_done_callback(self._on_advance_response)

    def _schedule_advance_retry(self) -> None:
        if self._advance_retry_timer.is_canceled():
            self._advance_retry_timer.reset()

    def _on_advance_response(self, future: Future) -> None:
        if self._advance_request is not future:
            return

        self._advance_request = None
        try:
            response: Trigger.Response | None = future.result()

            assert isinstance(response, Trigger.Response)
        except Exception as error:
            self.get_logger().error(f"advance-route request failed: {error}")
            self.stop()
            return

        if not response.success:
            self.get_logger().warning(
                response.message, throttle_duration_sec=self.ADVANCE_LOG_THROTTLE_S
            )
            self._schedule_advance_retry()
            return

        # successful advance_route response means flight controller accepted
        # next segment and entered TRACKING
        self._set_state(MissionState.FLYING)
        self._check_arrival()

    def _check_arrival(self) -> None:
        settled = self._flight_state is FlightState.SETTLED and self._segment_tracking_seen
        if settled or self._flight_state is FlightState.FINAL_HOLD:
            self._inspection_index += 1
            if self._inspection_index >= len(self._config.clue_ids):
                self.get_logger().error("No clue ID is configured for this route stop.")
                self.stop()
                return
            self._set_state(MissionState.INSPECTING)
            self._inspection_timer.reset()
            self._crop_retry_timer.reset()

    def _try_crop_board(self) -> None:
        if (
            self._mission_state is not MissionState.INSPECTING
            or self._crop_request is not None
            or self._awaiting_clue_result
        ):
            return
        if not self._crop_client.service_is_ready():
            self.get_logger().warning(
                "Board crop service is unavailable.", throttle_duration_sec=2.0
            )
            return
        self._crop_request = self._crop_client.call_async(CropBoard.Request())
        self._crop_request.add_done_callback(self._on_crop_response)

    def _on_crop_response(self, future: Future) -> None:
        if self._crop_request is not future:
            return

        self._crop_request = None
        try:
            response = future.result()

            assert isinstance(response, CropBoard.Response), (
                f"Expected CropBoard.Response, got {type(response).__name__}"
            )
        except Exception as error:
            self.get_logger().warning(
                f"Board crop request failed: {error}", throttle_duration_sec=2.0
            )
            return

        if response.success:
            self._awaiting_clue_result = self._clue_result_sub.get_publisher_count() > 0
            self._board_crop_pub.publish(response.image)

            self.get_logger().info("Published a board crop.")

            if self._awaiting_clue_result:
                self._crop_retry_timer.cancel()
            else:
                self._finish_inspection(clue_submitted=False)
        else:
            self.get_logger().warning(
                f"Board crop failed: {response.message}", throttle_duration_sec=2.0
            )

    def _cancel_crop_request(self) -> None:
        self._crop_retry_timer.cancel()
        if self._crop_request is not None:
            request, self._crop_request = self._crop_request, None
            request.cancel()

    def _on_clue_result(self, msg: String) -> None:
        if self._mission_state is not MissionState.INSPECTING or not self._awaiting_clue_result:
            return

        label, separator, text = msg.data.partition(",")
        if separator and not label.strip():
            return
        # OCR publishes the clue text directly. Also accept the earlier label,text format.
        text = (text if separator else msg.data).strip()
        if not (
            text.isascii() and text.replace(" ", "").isalnum() and len(text) <= MAX_CLUE_LENGTH
        ):
            return

        clue_id = self._config.clue_ids[self._inspection_index]
        self._publish_score(clue_id, text.upper())
        self._finish_inspection(clue_submitted=True)

    def _on_inspection_timeout(self) -> None:
        if self._mission_state is MissionState.INSPECTING:
            self.get_logger().warning("Timed out waiting for a board crop or clue result.")
            self._finish_inspection(clue_submitted=False)

    def _finish_inspection(self, *, clue_submitted: bool) -> None:
        self._awaiting_clue_result = False
        self._inspection_timer.cancel()
        self._cancel_crop_request()
        self._set_state(MissionState.ADVANCING)

        if self._flight_state is FlightState.FINAL_HOLD:
            if clue_submitted:
                self._score_stop_timer.reset()
            else:
                self.stop()
        else:
            self._try_advance()

    def stop(self) -> None:
        self._inspection_timer.cancel()
        self._cancel_crop_request()
        self._advance_retry_timer.cancel()
        self._score_stop_timer.cancel()
        self._round_timer.cancel()

        if self._advance_request is not None:
            request, self._advance_request = self._advance_request, None
            request.cancel()

        if self._score_started:
            self._publish_score(TIMER_STOP_ID, TIMER_PLACEHOLDER)
            self._score_started = False

        self._set_state(MissionState.DONE)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None

    try:
        node = MissionNode()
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
    main()
