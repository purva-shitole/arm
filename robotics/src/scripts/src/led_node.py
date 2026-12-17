#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial

arduino_data = serial.Serial('/dev/ttyUSB0',115200)

class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        self.sub = self.create_subscription(String,'led_control',self.led_control_callback,10)
        self.get_logger().info('led_node has been initialized')
        while True:
            mycmd = input('please enter the command:')
            mycmd = mycmd + '\r'
            arduino_data.write(mycmd.encode())

    def led_control_callback(self,msg):
        self.get_logger().info('sending command: "%s"' % msg.data)


def main(args=None):
    rclpy.init(args=args)
    led_node = LedNode()
    rclpy.spin(led_node)
    led_node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()