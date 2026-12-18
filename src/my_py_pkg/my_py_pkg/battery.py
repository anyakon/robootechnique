#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from functools import partial

from my_robot_interfaces.srv import SetLed


class BatteryNode(Node):
    def __init__(self):
        super().__init__('battery')
        self.client = self.create_client(SetLed, 'set_led')
        self.timer = None
        self.get_logger().info('Python version has been started')
        self.call_set_led(False)

    def call_set_led(self, state: bool):
        if self.timer is not None:
            self.destroy_timer(self.timer)
        if state:
            self.get_logger().info('Battery is empty! Charging the battery...')
            next_period = 6
        else:
            self.get_logger().info('Battery is ready!')
            next_period = 4
        self.timer = self.create_timer(
            next_period, partial(self.call_set_led, not state))
        if self.client.service_is_ready():
            request = SetLed.Request()
            request.led_number = 3
            request.state = state
            future = self.client.call_async(request)
            future.add_done_callback(
                partial(self.callback_call_set_led, state=state))
        else:
            self.get_logger().warn('Server Set Led not ready')

    def callback_call_set_led(self, future, state: bool):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('Set led %s complete' % ('ON' if state else 'OFF'))
            else:
                self.get_logger().error('Set led failed')
        except Exception as e:
            self.get_logger().error('Service call failed %r' % (e, ))


def main(args=None):
    rclpy.init(args=args)
    node = BatteryNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
