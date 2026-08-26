#!/usr/bin/env python3
from http import server

import serial

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import socket
import time

time.sleep(2) 
print("ESP32 is ready!")

class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        self.sub = self.create_subscription(String,'led_control',self.led_control_callback,10)
        self.get_logger().info('led_node has been initialized')

        HOST='0.0.0.0'
        PORT=5000

        server=socket.socket(socket.AF_INET,socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        server.bind((HOST,PORT))
        server.listen(1)
        print(f'Waiting for ESP32 to connect on port {PORT}')
        self.conn,addr=server.accept()
        print(f'ESP32 connected:{addr}')

        
        self.delta_cmd=[6.283185307179586,6.283185307179586]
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
            target_step_1=self.steps[0]
            target_step_2=self.steps[1]
            mycmd1=str(target_step_1)
            mycmd2=str(target_step_2)
        
        self.conn.sendall((mycmd1+'\n').encode())
        print(f'Sent:{mycmd1}')
        self.conn.sendall((mycmd2+'\n').encode())
        print(f'Sent:{mycmd2}')
          
        


def main(args=None):
    rclpy.init(args=args)
    led_node = LedNode()
    rclpy.spin(led_node)
    led_node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()