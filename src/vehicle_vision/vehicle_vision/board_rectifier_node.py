import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from vehicle_interfaces.srv import CropBoard

from .board_rectification import BoardRectifier


class BoardRectifierNode(Node):
    def __init__(self):
        super().__init__("board_rectifier")

        self.declare_parameter("template_path", "")
        self.rectifier = BoardRectifier(self.get_parameter("template_path").value)
        self.bridge = CvBridge()
        self.latest_image = None

        self.create_subscription(
            Image,
            "camera/image_raw",
            self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        self.create_service(CropBoard, "vision/crop_board", self.on_crop_board)

    def on_image(self, msg):
        self.latest_image = msg

    def on_crop_board(self, _request, response):
        msg = self.latest_image
        if msg is None:
            response.message = "No front-camera frame has arrived yet."
            return response

        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            board = self.rectifier.rectify_largest(image)
            if board is None:
                response.message = "No fully visible board found in the latest camera frame."
                return response

            response.image = self.bridge.cv2_to_imgmsg(board, encoding="bgr8")
        except (CvBridgeError, cv2.error) as error:
            self.get_logger().warning(
                f"Board rectification failed: {error}", throttle_duration_sec=2.0
            )
            response.message = "Could not process the latest camera frame."
            return response

        response.image.header = msg.header
        response.success = True
        response.message = "Board cropped."
        return response


def main():
    cv2.setNumThreads(1)
    rclpy.init()

    try:
        node = BoardRectifierNode()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
