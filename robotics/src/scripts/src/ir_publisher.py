#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial
import time

class IRPublisher(Node):

    def __init__(self):
        super().__init__('ir_publisher')
        self.publisher_ = self.create_publisher(String,'/ir_sensor',10)
        self.serial_port = serial.Serial('/dev/ttyUSB0',115200,timeout=1)
        time.sleep(2) 
        self.serial_port.reset_input_buffer()
        self.timer = self.create_timer(0.1,self.read_sensor)
        self.get_logger().info("IR Publisher Started")

    def read_sensor(self):
        if self.serial_port.in_waiting:
            line = self.serial_port.readline().decode('utf-8').strip()
            self.get_logger().info(f"Received: {line}")
            value = str(line)
            self.get_logger().info(f"Value = {value}")
            msg = String()
            msg.data = value
            self.publisher_.publish(msg)
            self.get_logger().info(f"Published: {msg.data}")

def main(args=None):
    rclpy.init(args=args)
    node = IRPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()