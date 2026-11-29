import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")

    def stop(self) -> None:
        pass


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
