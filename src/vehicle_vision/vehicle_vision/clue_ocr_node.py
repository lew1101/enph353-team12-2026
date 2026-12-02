import json
from itertools import groupby
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


class ClueOCRReader:
    CTC_IDX = 0
    CLUE_INPUT_SHAPE = (144, 48)

    def __init__(self, model_path: str, chars_path: str):
        char_to_idx = json.loads(Path(chars_path).read_text(encoding="utf-8"))
        self.idx_to_char_map = {idx: char for char, idx in char_to_idx.items()}

        self.session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name

    def idx_to_char(self, id: int):
        return self.idx_to_char_map[id]

    def __call__(self, gray_crop):
        resized = cv2.resize(gray_crop, self.CLUE_INPUT_SHAPE, interpolation=cv2.INTER_AREA)
        input_img = resized[None, None, :, :].astype(np.float32) / 255.0

        logits = self.session.run(None, {self.input_name: input_img})[0]
        assert isinstance(logits, np.ndarray), (
            f"Expected dense ONNX logits, got {type(logits).__name__}"
        )

        token_ids = logits[0].argmax(axis=-1).tolist()
        return "".join(self.idx_to_char(id) for id, _ in groupby(token_ids) if id != self.CTC_IDX)


class ClueOCRNode(Node):
    CLUE_QOS = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    def __init__(self):
        super().__init__("clue_ocr_node")

        model_path = self._declare_param_str("model_path")
        chars_path = self._declare_param_str("chars_path")

        self._reader = ClueOCRReader(model_path, chars_path)
        self._cv_bridge = CvBridge()

        self.clue_pub = self.create_publisher(String, "/vision/clue_text", self.CLUE_QOS)
        self.image_sub = self.create_subscription(
            Image,
            "/vision/clue_crop",
            self.on_image,
            self.CLUE_QOS,
        )

    def _declare_param_str(self, name: str) -> str:
        value: str | None = self.declare_parameter(name, Parameter.Type.STRING).value
        assert value is not None, f"{name} cannot be None."
        return value

    def on_image(self, msg: Image):
        try:
            gray = self._cv_bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except CvBridgeError as e:
            self.get_logger().warning(f"Could not convert rectified board: {e}")
            return

        # The rectifier returns the whole board. Training uses its lower half.
        text = self._reader(gray[gray.shape[0] // 2 :])

        if text:
            self.clue_pub.publish(String(data=text))

        self.get_logger().info(f"OCR Output: {text}")


def main():
    rclpy.init()

    try:
        node = ClueOCRNode()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
