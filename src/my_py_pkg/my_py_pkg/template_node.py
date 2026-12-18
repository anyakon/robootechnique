#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSPresetProfiles, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, LivelinessPolicy, Duration
from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks
from functools import partial

from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

PARAM_VALUE = 0

PERIOD_WRITE = 1
PERIOD_WRITE_QOS = 1
PERIOD_TAKE = 1
PERIOD_STATE_MACHINE = 0.1

ARG_VALUE = True


class TemplateNode(Node):
    def __init__(self):
        super().__init__('template_node')

        param_desc = ParameterDescriptor(type=ParameterType.PARAMETER_INTEGER,
                                         description='Parameter description')
        self.declare_parameter('parameter', PARAM_VALUE,
                               descriptor=param_desc)

        # Topics write
        self.publisher = self.create_publisher(
            Bool, 'topic_write', QoSPresetProfiles.get_from_short_key('sensor_data'))

        publisher_qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,  # Can limit the publisher message queue size with the value given below
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,  # Enables the 'message_lost' callback in the subscriber
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # Try to keep messages for the late-subscribers
            deadline=Duration(seconds=0, nanoseconds=0),
            lifespan=Duration(seconds=0, nanoseconds=0),  # Determines how long the message will wait in the publisher queue before silently disappear
            liveliness=LivelinessPolicy.MANUAL_BY_TOPIC,  # Enables the 'liveliness' callback both in the publisher and in the subscriber
            liveliness_lease_duration=Duration(seconds=0, nanoseconds=0)
        )
        publisher_qos_event_callbacks = PublisherEventCallbacks(
            deadline=self.callback_write_qos_deadline,
            liveliness=self.callback_write_qos_liveliness
        )

        self.publisher_qos = self.create_publisher(
            Bool, 'topic_write_qos', qos_profile=publisher_qos_profile, event_callbacks=publisher_qos_event_callbacks)

        # Topics read
        self.subscriber = self.create_subscription(
            Bool, 'topic_read', self.callback_read, QoSPresetProfiles.get_from_short_key('sensor_data'))

        subscriber_qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,  # Can limit the subscriber message queue size with the value given below
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,  # Should match the publisher
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # Should match the publisher
            deadline=Duration(seconds=0, nanoseconds=0),  # Should match the publisher
            lifespan=Duration(seconds=0, nanoseconds=0),  # Determines how long the message will wait in the subscriber queue before silently disappear
            liveliness=LivelinessPolicy.MANUAL_BY_TOPIC,  # Should match the publisher
            liveliness_lease_duration=Duration(seconds=0, nanoseconds=0)  # Should match the publisher
        )

        subscriber_qos_event_callbacks = SubscriptionEventCallbacks(
            deadline=self.callback_read_qos_deadline,
            liveliness=self.callback_read_qos_liveliness,
            message_lost=self.callback_read_qos_message_lost
        )

        self.subscriber_qos = self.create_subscription(
            Bool, 'topic_read_qos', self.callback_read_qos, qos_profile=subscriber_qos_profile, event_callbacks=subscriber_qos_event_callbacks)

        # Services give
        self.server = self.create_service(
            SetBool, 'service_give', self.callback_give)

        # Services take
        self.client = self.create_client(SetBool, 'service_take')
        while not self.client.wait_for_service(1):
            self.get_logger().warn('Waiting for server...')

        # Timers
        self.timer_write = self.create_timer(
            PERIOD_WRITE, partial(self.write, arg=ARG_VALUE))
        self.timer_write_qos = self.create_timer(
            PERIOD_WRITE_QOS, partial(self.write_qos, arg=ARG_VALUE))
        self.timer_take = self.create_timer(
            PERIOD_TAKE, partial(self.take, arg=ARG_VALUE))
        self.timer_state_machine = self.create_timer(
            PERIOD_STATE_MACHINE, self.state_machine)

        self.get_logger().info('Python version has been started')

    # Topics write
    def write(self, arg):
        self.get_logger().info('write: arg = ' + str(arg))
        msg = Bool()
        msg.data = arg
        self.publisher.publish(msg)

    def write_qos(self, arg):
        self.get_logger().info('write_qos: arg = ' + str(arg))
        msg = Bool()
        msg.data = arg
        self.publisher_qos.publish(msg)

    def callback_write_qos_deadline(self, info):
        self.get_logger().info('callback_write_qos_deadline: total_count = ' + str(info.total_count) +
                               ', total_count_change = ' + str(info.total_count_change))
        self.timer_write_qos.cancel()
        self.destroy_timer(self.timer_write_qos)
        self.destroy_publisher(self.publisher_qos)

    def callback_write_qos_liveliness(self, info):
        self.get_logger().info('callback_write_qos_liveliness: total_count = ' + str(info.total_count) +
                               ', total_count_change = ' + str(info.total_count_change))

    # Topics read
    def callback_read(self, msg: Bool):
        self.get_logger().info('callback_read: msg.data = ' + str(msg.data))

    def callback_read_qos(self, msg: Bool):
        self.get_logger().info('callback_read_qos: msg.data = ' + str(msg.data))

    def callback_read_qos_deadline(self, info):
        self.get_logger().info('callback_read_qos_deadline: total_count = ' + str(info.total_count) +
                               ', total_count_change = ' + str(info.total_count_change))
        self.destroy_subscription(self.subscriber_qos)

    def callback_read_qos_liveliness(self, info):
        self.get_logger().info('callback_read_qos_liveliness: alive_count = ' + str(info.alive_count) +
                               ', alive_count_change = ' + str(info.alive_count_change) +
                               ', not_alive_count = ' + str(info.not_alive_count) +
                               ', not_alive_count_change = ' + str(info.not_alive_count_change))

    def callback_read_qos_message_lost(self, info):
        self.get_logger().info('callback_read_qos_message_lost: total_count = ' + str(info.total_count) +
                               ', total_count_change = ' + str(info.total_count_change))

    # Services give
    def callback_give(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        self.get_logger().info('callback_give: request.data = ' + str(request.data))
        response.success = True
        response.message = 'request.data = ' + str(request.data)
        return response

    # Services take
    def take(self, arg):
        if self.client.service_is_ready():
            request = SetBool.Request()
            request.data = arg
            future = self.client.call_async(request)
            future.add_done_callback(
                partial(self.callback_take, arg=request.data))
        else:
            self.get_logger().warn('Server not ready')

    def callback_take(self, future, arg):
        self.get_logger().info('called take: arg = ' + str(arg))
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warn('Server call not successful')
            self.get_logger().info(response.message)
        except Exception as e:
            self.get_logger().error('Server call failed %r' % (e, ))

    # Inner state machine
    def state_machine(self):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = TemplateNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
