#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

class IrDetector(Node):

    def __init__(self):
        super().__init__('ir_detector')
        self.subscription = self.create_subscription(Bool,'/ir_sensor',self.callback,10)
        self.get_logger().info("IR Detector Started")

    def callback(self, msg):
        if msg.data:
            self.get_logger().warn("OBSTACLE DETECTED!")
        else:
            self.get_logger().info("Path Clear")


def main(args=None):
    rclpy.init(args=args)
    node = IrDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()