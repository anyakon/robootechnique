#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from rcl_interfaces.msg import ParameterDescriptor
from my_robot_interfaces.srv import SetLed
from my_robot_interfaces.msg import LedStates


class LedPanelNode(Node):
    def __init__(self):
        super().__init__('led_panel')
        self.max_leds = 3  # TODO: Get max value from LedStates
        param_desc_led_states = ParameterDescriptor(
            description='Initial led states')
        self.declare_parameter('led_states', [False] * self.max_leds,
                               descriptor=param_desc_led_states)
        self.node_name = 'Python Led Panel'
        self.led_states = self.get_parameter('led_states').value
        self.server = self.create_service(
            SetLed, 'set_led', self.callback_set_led)
        self.publisher = self.create_publisher(LedStates, 'led_states', 10)
        self.timer = self.create_timer(0.5, self.publish_led_states)
        self.get_logger().info('Python version has been started')

    def callback_set_led(self, request: SetLed.Request, response: SetLed.Response) -> SetLed.Response:
        if request.led_number > 0 and request.led_number <= self.max_leds:
            self.led_states[request.led_number - 1] = request.state
            response.success = True
            self.get_logger().info('Set led ' + str(request.led_number) +
                                   ' ' + ('ON' if request.state else 'OFF'))
        else:
            response.success = False
            self.get_logger().error('Wrong led number ' + str(request.led_number))
        return response

    def publish_led_states(self):
        msg = LedStates()
        msg.led_states = self._led_states.copy()
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LedPanelNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
