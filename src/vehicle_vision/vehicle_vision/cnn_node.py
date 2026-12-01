from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CnnNode(Node):
    def __init__(self):
        super().__init__("cnn_node")

        self._cv_bridge = CvBridge()

        self._image_sub = self.create_subscription(
            Image, "image_raw", self._on_image, qos_profile_sensor_data
        )

    def _on_image(self, msg: Image):
        pass


def main():
    print("Hi from vehicle_vision.")


if __name__ == "__main__":
    main()
