#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3

class LastCoordinateNode(Node):
    def __init__(self):
        super().__init__('last_coordinate_node')
        self.current_pos = None
        self.sub = self.create_subscription(Vector3, '/current_position', self.coordinate_callback, 10)
        self.pub = self.create_publisher(Vector3, '/last_position', 10)
        self.create_timer(0.1, self.publish_last_position)
        self.get_logger().info('last_coordinate_node has been initialized')

    def coordinate_callback(self, msg):
        self.current_pos = msg

    def publish_last_position(self):
        if self.current_pos is None:
            return
        msg = Vector3()
        msg.x = self.current_pos.x
        msg.y = self.current_pos.y
        msg.z = self.current_pos.z
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LastCoordinateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()