#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from example_interfaces.msg import Int64
from example_interfaces.srv import SetBool


class NumberCounterNode(Node):
    def __init__(self):
        super().__init__('number_counter')

        self.count = 0
        self.subscriber = self.create_subscription(
            Int64, 'number', self.callback_number, 10)
        self.publisher = self.create_publisher(Int64, 'number_count', 10)
        self.server = self.create_service(SetBool, 'reset_counter', self.callback_reset)
        self.get_logger().info('Python version has been started')

    def callback_number(self, msg):
        self.count += msg.data
        self.publish_count()

    def publish_count(self):
        msg = Int64()
        msg.data = self._count
        self.publisher.publish(msg)

    def callback_reset(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data:
            self._count = 0
            response.message = "Number Counter reset complete"
        else:
            response.message = "Number Counter not touched"
        response.success = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = NumberCounterNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
