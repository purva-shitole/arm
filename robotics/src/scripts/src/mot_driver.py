#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

class test(Node):

    def __init__(self):
        super().__init__('test')
        self.sub = self.create_subscription(String,'/ir_sensor',self.read_sensor,10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.velocity_publisher)

    def read_sensor(self, msg):
        self.COMMAND = msg.data
        self.W = self.COMMAND[0]
        self.A = self.COMMAND[1]
        self.S = self.COMMAND[2]
        self.D = self.COMMAND[3]
        
    def velocity_publisher(self):
        vel = Twist()
        if self.W == '0':
            vel.linear.x = 2.5
            print("Moving Forward")
        elif self.A == '0':
            vel.angular.z = 2.5
            print("Turning Left")
        elif self.D == '1':
            vel.angular.z = -2.5
            print("Turning Right")
        elif self.S == '0':
            vel.linear.x = -2.5
            print("Moving Backward")
        else:
            vel.linear.x = 0.0
            vel.angular.z = 0.0
            print("Stopping")
        self.pub.publish(vel)

def main(args=None):
    rclpy.init(args=args)
    node = test()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()