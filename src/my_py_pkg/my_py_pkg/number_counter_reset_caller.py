#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from example_interfaces.srv import SetBool


class NumberCounterResetCallerNode(Node):
    def __init__(self):
        super().__init__('number_counter_reset_caller')
        self.client = self.create_client(SetBool, 'reset_counter')
        self.timer = self.create_timer(3, self.call_number_counter_reset)
        self.get_logger().info('Python version has been started')

    def call_number_counter_reset(self):
        if self.client.service_is_ready():
            request = SetBool.Request()
            request.data = True

            future = self.client.call_async(request)
            future.add_done_callback(self.callback_call_number_counter_reset)
        else:
            self.get_logger().warn('Server Number Counter not ready')

    def callback_call_number_counter_reset(self, future):
        try:
            response = future.result()
            self.get_logger().info(response.message)
        except Exception as e:
            self.get_logger().error('Service call failed %r' % (e, ))


def main(args=None):
    rclpy.init(args=args)
    node = NumberCounterResetCallerNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
