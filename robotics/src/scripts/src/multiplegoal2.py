#!/usr/bin/env python3
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration as RclpyDuration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class LiveTargetAction(Node):
    def __init__(self):
        super().__init__('live_target_node')

        self._action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_done = threading.Event()
        self.goal_done.set()

        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server ready.')

    def coordinate_to_joint_angles(self, x2, y2, ze):
        l = 0.25

        x = -0.203152
        y = 0.30722
        z = 0.0942152 - 0.082

        z2 = ze - 0.082

        v1 = math.sqrt(x * x + y * y) / l
        w1 = z / l

        v2 = math.sqrt(x2 * x2 + y2 * y2) / l
        w2 = z2 / l

        del1 = math.atan2(y, x)
        a1 = math.atan2(w1, v1) + math.acos(0.5 * math.sqrt(x * x + y * y + z * z) / l)
        b1 = math.atan2(v1 - math.cos(a1), math.sin(a1) - w1)

        del2 = math.atan2(y2, x2)
        a2 = math.atan2(w2, v2) + math.acos(0.5 * math.sqrt(x2 * x2 + y2 * y2 + z2 * z2) / l)
        b2 = math.atan2(v2 - math.cos(a2), math.sin(a2) - w2)

        hip_joint_net = del1 - del2
        lower_joint_net = -a1 + a2
        upper_joint_net = b1 - b2 - a1 + a2
        return [hip_joint_net, lower_joint_net, upper_joint_net, 0.0, 0.0]

    def send_target(self, x2, y2, ze):
        try:
            joint_positions = self.coordinate_to_joint_angles(x2, y2, ze)
        except ValueError:
            print('  Target is out of reach (no valid joint solution). Try another point.')
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = [
            'hip_joint', 'lower_link_joint', 'upper_link_joint', 'ee_joint', 'upper_gear2'
        ]

        point = JointTrajectoryPoint()
        point.positions = joint_positions
        point.time_from_start = Duration(sec=1)
        goal_msg.trajectory.points.append(point)

        self.goal_done.clear()
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected')
            self.goal_done.set()
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.log_end_effector_position()
        self.goal_done.set()

    def log_end_effector_position(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time(),
                timeout=RclpyDuration(seconds=0.1),
            )
        except TransformException as ex:
            self.get_logger().warn(f'Could not read end-effector position: {ex}')
            return
        pos = t.transform.translation
        self.get_logger().info(f'pos: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}')


def input_loop(node):
    print('\nEnter target coordinates as:  x y z (else q to quit)')

    while rclpy.ok():
        try:
            line = input('target> ').strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not line:
            continue
        if line.lower() in ('q', 'quit', 'exit'):
            break

        parts = line.replace(',', ' ').split()
        try:
            x2, y2, ze = (float(p) for p in parts)
        except ValueError:
            print('  Could not parse numbers')
            continue

        node.send_target(x2, y2, ze)
        node.goal_done.wait()  


def main(args=None):
    rclpy.init(args=args)
    node = LiveTargetAction()
    spin= threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    try:
        input_loop(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()