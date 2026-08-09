#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial

arduino_data = serial.Serial('/dev/ttyUSB0',9600)

class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        self.sub = self.create_subscription(String,'led_control',self.led_control_callback,10)
        self.get_logger().info('led_node has been initialized')
        self.delta_cmd=[[-0.15, 0.225, 0.1,0.0],
                        [-0.2, 0.3, 0.1,0.0],
                        [-0.15, 0.225, 0.1,0.0],
                        [-0.2, 0.3, 0.1,0.0],
                        [-0.15, 0.225, 0.1,0.0],
                        [-0.2, 0.3, 0.1,0.0]]
        self.step=0.017904931097838226
        self.steps=[]

    def led_control_callback(self,msg):
        self.get_logger().info('sending command: "%s"' % msg.data)
        for i in range(len(self.delta_cmd)):
            self.delta_cmd.data=self.delta_cmd[i]
            self.i=self.delta_cmd.data[0]/self.step
            self.j=self.delta_cmd.data[1]/self.step
            self.k=self.delta_cmd.data[2]/self.step
            self.l=self.delta_cmd.data[3]/self.step
                
            m=[self.i,self.j,self.k,self.l]
            self.steps.append(m)

        while True:
            mycmd = self.steps
            arduino_data.write(mycmd.encode())

        
        
                


def main(args=None):
    rclpy.init(args=args)
    led_node = LedNode()
    rclpy.spin(led_node)
    led_node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()