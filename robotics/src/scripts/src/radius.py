#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class RadiusTrajectory(Node):
    def __init__(self):
        super().__init__('Radius_trajectory_node')
        self.publisher = self.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.r = 0.21
        self.timer = self.create_timer(1.0, self.send_square_command)

    def angles_relation(self):
        phi = math.acos(self.r / 0.42)
        theta = math.pi - (2 * phi)
        phi = phi - 0.787
        theta = theta - 0.722
        return phi, theta

    def send_square_command(self):
        self.timer.cancel()
        msg = JointTrajectory()
        msg.joint_names = ['hip_joint', 'lower_joint', 'upper_joint', 'ee_joint']
        t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time())
            
        pos = t.transform.translation
        rot = t.transform.rotation
        
        phi, theta = self.angles_relation() 
        print(phi, theta)
        path_points = [
            {'pos': [0.0, phi, theta, 0.0], 'time': 1}
        ]
        for p in path_points:
            point = JointTrajectoryPoint()
            point.positions = p['pos']
            point.time_from_start = Duration(sec=p['time'])
            self.get_logger().info(f"x={pos.x:.2f}, y={pos.y:.2f}, z={pos.z:.2f}")
            msg.points.append(point)
        
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RadiusTrajectory()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()