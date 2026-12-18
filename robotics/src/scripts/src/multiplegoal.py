#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class SquareTrajectoryAction(Node):
    def __init__(self):
        super().__init__('square_goal_node')

        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory',
        )

        self.joint_names = [
            'hip_joint',
            'lower_link_joint',
            'upper_link_joint',
            'ee_joint',
        ]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path_points_coordinates = [
            (-0.15, 0.225, 0.1),
            (-0.20, 0.300, 0.1),
            (-0.15, 0.225, 0.1),
            (-0.20, 0.300, 0.1),
            (-0.15, 0.225, 0.1),
            (-0.20, 0.300, 0.1),
        ]
        self.path_points = self.compute_joint_angles(self.path_points_coordinates)
        self.current_point_index = 0

        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server ready.')

        self.init_timer = self.create_timer(0.5, self.start_sequence)

    def compute_joint_angles(self, coordinates):
        l = 0.25
        x1, y1, z1 = -0.203152, 0.30722, 0.0942152 - 0.082

        v1 = math.hypot(x1, y1) / l
        w1 = z1 / l
        del1 = math.atan2(y1, x1)
        a1 = math.atan2(w1, v1) + math.acos(0.5 * math.sqrt(x1**2 + y1**2 + z1**2) / l)
        b1 = math.atan2(v1 - math.cos(a1), math.sin(a1) - w1)

        joint_points = []
        for x2, y2, ze in coordinates:
            z2 = ze - 0.082
            v2 = math.hypot(x2, y2) / l
            w2 = z2 / l
            del2 = math.atan2(y2, x2)
            a2 = math.atan2(w2, v2) + math.acos(0.5 * math.sqrt(x2**2 + y2**2 + z2**2) / l)
            b2 = math.atan2(v2 - math.cos(a2), math.sin(a2) - w2)

            hip_joint = del1 - del2
            lower_joint = a2 - a1
            upper_joint = b1 - b2 - a1 + a2
            joint_points.append([hip_joint, lower_joint, upper_joint, 0.0])

        return joint_points

    def start_sequence(self):
        self.init_timer.cancel()
        self.log_end_effector_position()
        self.send_next_point()

    def send_next_point(self):
        if self.current_point_index >= len(self.path_points):
            self.get_logger().info('Trajectory finished.')
            rclpy.shutdown()
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = self.path_points[self.current_point_index]
        point.time_from_start = Duration(sec=1)
        goal_msg.trajectory.points.append(point)

        send_future = self._action_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by controller.')
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        if result.error_code != 0:
            self.get_logger().warn(f'Trajectory ended with error code: {result.error_code}')
        self.log_end_effector_position()
        self.current_point_index += 1
        self.send_next_point()

    def log_end_effector_position(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2),
            )
            pos = t.transform.translation
            self.get_logger().info(f'pos: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}')
        except TransformException as ex:
            self.get_logger().warn(f'TF lookup failed: {ex}')


def main(args=None):
    rclpy.init(args=args)
    node = SquareTrajectoryAction()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()