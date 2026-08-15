#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial
import time

arduino_data=serial.Serial('/dev/ttyUSB0',115200,timeout=1)
time.sleep(2) 
print("ESP32 is ready")

class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        self.sub = self.create_subscription(String,'led_control',self.led_control_callback,10)
        self.get_logger().info('led_node has been initialized')
        self.delta_cmd=[6.283185307179586]
        self.step=0.03141592653589793

    def led_control_callback(self,msg):
        self.get_logger().info('sending command: "%s"' % msg.data)
        self.steps=[]
        for i in range(len(self.delta_cmd)):
            self.delta_cmd_=self.delta_cmd[i]
            self.j=int(round(self.delta_cmd_/self.step))
                
            m=self.j
            self.steps.append(m)

        if self.steps:
            mycmd=str(self.steps[0])+'\n'
            arduino_data.write(mycmd.encode())
            self.get_logger().info(f'Successfully sent step target to ESP32:{mycmd}')



def main(args=None):
    rclpy.init(args=args)
    led_node = LedNode()
    rclpy.spin(led_node)
    led_node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()