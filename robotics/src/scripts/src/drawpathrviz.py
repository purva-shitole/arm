#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class SquareTrajectoryAction(Node):
    def __init__(self):
        super().__init__('square_goal_node')
        
        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Marker publisher
        self.marker_pub = self.create_publisher(Marker, '/trajectory_marker', 10)

        # store path points
        self.path_trace = []

        self.path_points_coordinates = [
            (-0.15, 0.225, 0.1),
            (-0.25, 0.32, 0.0),
            (-0.1, 0.3, 0.2),
            (-0.2, 0.2, 0.3),
            (-0.0, 0.12, 0.1),
            (-0.14, 0.23, 0.2),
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

            l = 0.25

            x = -0.203152
            y = 0.30722
            z = 0.0942152 - 0.082

            x2, y2, ze = self.path_points_coordinates[current_index]
            z2 = ze - 0.082

            v1 = (math.sqrt((x*x)+(y*y)))/l
            w1 = z/l

            v2 = (math.sqrt((x2*x2)+(y2*y2)))/l
            w2 = z2/l

            del1 = math.atan2(y,x)
            a1 = math.atan2(w1,v1) + math.acos(0.5*(math.sqrt((x*x)+(y*y)+(z*z)))/l)
            b1 = math.atan2((v1-math.cos(a1)),((math.sin(a1))-w1))

            del2 = math.atan2(y2,x2)
            a2 = math.atan2(w2,v2) + math.acos(0.5*(math.sqrt((x2*x2)+(y2*y2)+(z2*z2)))/l)
            b2 = math.atan2((v2-math.cos(a2)),((math.sin(a2))-w2))

            hip_joint_net = del1 - del2
            lower_joint_net = -a1 + a2
            upper_joint_net = b1 - b2 - a1 + a2

            self.path_points.append(
                [hip_joint_net, lower_joint_net, upper_joint_net, 0.0]
            )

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

        goal_msg.trajectory.joint_names = [
            'hip_joint',
            'lower_joint',
            'upper_joint',
            'ee_joint'
        ]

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

        try:

            t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            pos = t.transform.translation

            self.get_logger().info(
                f"x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}"
            )

            p = Point()
            p.x = pos.x
            p.y = pos.y
            p.z = pos.z

            self.path_trace.append(p)

            marker = Marker()

            marker.header.frame_id = "base_link"
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD

            marker.scale.x = 0.01

            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            marker.points = self.path_trace

            self.marker_pub.publish(marker)

        except TransformException:
            pass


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