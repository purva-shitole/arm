#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class GoalBased(Node):
    def __init__(self):
        super().__init__('Goal_based_node')
        self.publisher = self.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.x = -0.203152
        self.y = 0.30722
        self.z = 0.0942152 - 0.082

        self.target = (0.0, 0.0, 0.5)
        
        self.timer = self.create_timer(1.0, self.goal_command)

    def goal_command(self):
        t = self.tf_buffer.lookup_transform('base_link','ee_link',rclpy.time.Time())

        pos = t.transform.translation

        msg = JointTrajectory()
        msg.joint_names = ['hip_joint', 'lower_joint', 'upper_joint', 'ee_joint']

        l = 0.25

        x = self.x
        y = self.y
        z = self.z

        x2, y2, ze = self.target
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

        point = JointTrajectoryPoint()
        point.positions = [hip_joint_net, lower_joint_net, upper_joint_net, 0.0]
        point.time_from_start = Duration(sec=1)

        msg.points.append(point)
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = GoalBased()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()