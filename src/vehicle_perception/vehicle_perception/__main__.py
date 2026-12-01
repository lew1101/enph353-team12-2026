import rclpy
from rclpy.executors import ExternalShutdownException

from .optical_flow import OpticalFlowNode


def main():
    rclpy.init()

    of_node = None

    try:
        of_node = OpticalFlowNode()
        rclpy.spin(of_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if of_node is not None:
            of_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
