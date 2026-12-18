#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import random

from rcl_interfaces.msg import ParameterDescriptor
from example_interfaces.msg import Int64


class NumberPublisherNode(Node):
    def __init__(self):
        super().__init__('number_publisher')
        param_desc_use_random = ParameterDescriptor(description='Use random')
        self.declare_parameter('use_random', True,
                               descriptor=param_desc_use_random)
        param_desc_number_to_publish = ParameterDescriptor(
            description='Number value')
        self.declare_parameter('number_to_publish', 0,
                               descriptor=param_desc_number_to_publish)
        param_desc_publish_frequency = ParameterDescriptor(
            description='Publish frequency')
        self.declare_parameter('publish_frequency', 2.0,
                               descriptor=param_desc_publish_frequency)
        self.use_random = self.get_parameter('use_random').value
        self.number_to_publish = self.get_parameter('number_to_publish').value
        self.publish_frequency = self.get_parameter('publish_frequency').value

        self.publisher = self.create_publisher(Int64, 'number', 10)
        self.timer = self.create_timer(
            1.0 / self.publish_frequency, self.publish_number)
        self.get_logger().info('Python version has been started')

    def publish_number(self):
        msg = Int64()
        msg.data = random.randint(1, 100) if self.use_random else self.number_to_publish
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NumberPublisherNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
