#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class SquareTrajectoryAction(Node):
    def __init__(self):
        super().__init__('square_goal_node')
        
        self._action_client = ActionClient(self, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.path_points_coordinates = [
            (-0.15, 0.225, 0.1),
            (-0.2, 0.3, 0.1),
            (-0.15, 0.225, 0.1),
            (-0.2, 0.3, 0.1),
            (-0.15, 0.225, 0.1),
            (-0.2, 0.3, 0.1),
        ]
        self.path_points = []
        self.coordinate_to_joint_angles()
        self.current_point_index = 0
        
        self._action_client.wait_for_server()
        
        self.init_timer = self.create_timer(0.2, self.start_sequence)

    def coordinate_to_joint_angles(self):
        l_index = len(self.path_points_coordinates) - 1
        current_index = 0
        while current_index <= l_index:
            L1 = 0.25
            L2 = 0.25

            x = -0.203152
            y = 0.30722
            z = 0.0942152 - 0.082

            x2, y2, ze = self.path_points_coordinates[current_index]
            z2 = ze - 0.082

            theta1 = math.atan2(y, x)

            # Horizontal distance
            r = math.sqrt(x**2 + y**2)

            # Distance from shoulder to target
            D = math.sqrt(r**2 + z**2)

            # Reachability check
            if D > (L1 + L2):
                print("Target out of reach")
                return

            cos_theta3 = (D**2 - L1**2 - L2**2) / (2 * L1 * L2)

            if cos_theta3 < -1 or cos_theta3 > 1:
                print("No valid solution")
                return

            # ==========================
            # Elbow-Down Solution
            # ==========================
            theta3 = math.acos(cos_theta3)

            theta2 = (
                math.atan2(z, r)
                - math.atan2(
                    L2 * math.sin(theta3),
                    L1 + L2 * math.cos(theta3)
                )
            )

            # ==========================
            # Elbow-Up Solution
            # ==========================
            theta4 = -math.acos(cos_theta3)

            theta5 = (
                math.atan2(z, r)
                - math.atan2(
                    L2 * math.sin(theta4),
                    L1 + L2 * math.cos(theta4)
                )
            )

            # target point

            theta12 = math.atan2(y2, x2)

            r2 = math.sqrt(x2**2 + y2**2)

            # Distance from shoulder to target
            D2 = math.sqrt(r2**2 + z2**2)

            # Reachability check
            if D2 > (L1 + L2):
                print("Target out of reach")
                return

            cos_theta32 = (D2**2 - L1**2 - L2**2) / (2 * L1 * L2)

            if cos_theta32 < -1 or cos_theta32 > 1:
                print("No valid solution")
                return

            # ==========================
            # Elbow-Down Solution
            # ==========================
            theta32 = math.acos(cos_theta32)

            theta22 = (
                math.atan2(z2, r2)
                - math.atan2(
                    L2 * math.sin(theta32),
                    L1 + L2 * math.cos(theta32)
                )
            )

            # ==========================
            # Elbow-Up Solution
            # ==========================
            theta42 = -math.acos(cos_theta32)

            theta52 = (
                math.atan2(z2, r2)
                - math.atan2(
                    L2 * math.sin(theta42),
                    L1 + L2 * math.cos(theta42)
                )
            )

            del1 = theta1
            a1 = theta4
            b1 = theta5

            del2 = theta12
            a2 = theta42
            b2 = theta52

            # hip_joint_net = del1 - del2
            # lower_joint_net = -a1 + a2
            # upper_joint_net = b1 - b2 - a1 + a2
            hip_joint_net = del1 - del2
            lower_joint_net = a1 - a2
            upper_joint_net = -b1 + b2 + a1 - a2
            self.path_points.append([hip_joint_net, lower_joint_net, upper_joint_net, 0.0])
            current_index += 1
        return self.path_points

    def start_sequence(self):
        self.init_timer.cancel()
        self.log_end_effector_position()
        self.send_next_corner()

    def send_next_corner(self):
        if self.current_point_index >= len(self.path_points):
            self.get_logger().info("Trajectory finished")
            rclpy.shutdown()
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = ['hip_joint', 'lower_joint', 'upper_joint', 'ee_joint']

        point = JointTrajectoryPoint()
        point.positions = self.path_points[self.current_point_index]
        point.time_from_start = Duration(sec=1)
        goal_msg.trajectory.points.append(point)
        
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.log_end_effector_position()
        self.current_point_index += 1
        self.send_next_corner()

    def log_end_effector_position(self):
        t = self.tf_buffer.lookup_transform(
            'base_link', 
            'ee_link', 
            rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=0.1)
        )
        pos = t.transform.translation
        self.get_logger().info(f"pos: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}")

def main(args=None):
    rclpy.init(args=args)
    node = SquareTrajectoryAction()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()