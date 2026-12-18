#!/usr/bin/env python3
"""
Move the arm through named poses with the FollowJointTrajectory action.

    ros2 run thumper_arm arm_demo                      # sequence "demo"
    ros2 run thumper_arm arm_demo --sequence wave
    ros2 run thumper_arm arm_demo --poses reach raise home --speed 0.4
    ros2 run thumper_arm arm_demo --list

The poses and sequences live in config/arm_poses.yaml.  The node only talks to
/arm_controller, so it never interferes with the wheels driven by ArduPilot.
"""

import argparse
import sys

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

# Joint velocity limits of the URDF, used to pace the moves.
VELOCITY_LIMITS = [1.5, 1.2, 1.5, 2.5, 2.5, 3.0]
MIN_SEGMENT = 1.5
START_TIME = 2.5


def to_duration(seconds):
    """Convert seconds to builtin_interfaces/Duration."""
    whole = int(seconds)
    return Duration(sec=whole, nanosec=int((seconds - whole) * 1e9))


class ArmDemo(Node):
    """Action client that streams one multi-point trajectory."""

    def __init__(self, action_name):
        super().__init__('arm_demo')
        self.client = ActionClient(self, FollowJointTrajectory, action_name)
        self.last_log = -1.0

    def run(self, joints, waypoints, speed):
        """Send the trajectory and block until the controller reports the result."""
        if not self.client.wait_for_server(timeout_sec=20.0):
            self.get_logger().error('arm_controller action server is not available')
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        # the first waypoint is reached from wherever the arm currently is
        elapsed = START_TIME
        previous = None
        for name, positions in waypoints:
            if previous is not None:
                elapsed += max(
                    MIN_SEGMENT,
                    max(abs(a - b) / (limit * speed)
                        for a, b, limit in zip(positions, previous, VELOCITY_LIMITS)))
            point = JointTrajectoryPoint(positions=list(positions),
                                         velocities=[0.0] * len(joints))
            point.time_from_start = to_duration(elapsed)
            goal.trajectory.points.append(point)
            previous = positions
            self.get_logger().info(f'waypoint {name:<11} at t = {elapsed:5.1f} s')

        future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('trajectory goal was rejected')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        ok = result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info(
            'trajectory finished' if ok else f'trajectory failed: {result.error_string}')
        return ok

    def on_feedback(self, message):
        """Log the tracking error about once per two seconds."""
        stamp = message.feedback.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        if now - self.last_log >= 2.0:
            self.last_log = now
            error = max(abs(e) for e in message.feedback.error.positions)
            self.get_logger().info(f'tracking, max joint error {error:.3f} rad')


def load_config():
    """Read config/arm_poses.yaml of the installed package."""
    share = get_package_share_directory('thumper_arm')
    with open(f'{share}/config/arm_poses.yaml', encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def main(argv=None):
    """Entry point of `ros2 run thumper_arm arm_demo`."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--sequence', default='demo', help='sequence from arm_poses.yaml')
    parser.add_argument('--poses', nargs='+', help='explicit list of pose names')
    parser.add_argument('--speed', type=float, default=0.5,
                        help='fraction of the joint velocity limits, 0.05..1')
    parser.add_argument('--list', action='store_true', help='print poses and sequences')
    parser.add_argument('--action', default='/arm_controller/follow_joint_trajectory')
    args = parser.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])

    config = load_config()
    if args.list:
        print('poses:', ', '.join(config['poses']))
        for name, items in config['sequences'].items():
            print(f'sequence {name}: ' + ' -> '.join(items))
        return 0

    names = args.poses or config['sequences'].get(args.sequence)
    if not names:
        print(f'unknown sequence {args.sequence!r}', file=sys.stderr)
        return 2
    unknown = [n for n in names if n not in config['poses']]
    if unknown:
        print(f'unknown pose(s): {", ".join(unknown)}', file=sys.stderr)
        return 2
    speed = min(max(args.speed, 0.05), 1.0)

    rclpy.init(args=argv)
    node = ArmDemo(args.action)
    try:
        ok = node.run(config['joints'], [(n, config['poses'][n]) for n in names], speed)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
