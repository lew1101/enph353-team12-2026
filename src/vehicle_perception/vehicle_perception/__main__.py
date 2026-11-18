import rclpy
from rclpy.executors import ExternalShutdownException

from .optical_flow import OpticalFlowNode


def main():
    rclpy.init()

    of_node = OpticalFlowNode()

    try:
        rclpy.spin(of_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        of_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
