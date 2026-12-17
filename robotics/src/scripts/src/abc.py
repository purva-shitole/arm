#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import socket
import time




class LedNode(Node):
    def __init__(self):
        super().__init__('led_node')
        self.sub = self.create_subscription(String,'led_control',self.led_control_callback,10)
        self.get_logger().info('led_node has been initialized')
        self.esp32_ip = "10.190.88.135"  
        self.esp32_port = 8888
        
        # Create a wireless UDP network socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.delta_cmd=[6.283185307179586]
        self.step=0.017904931097838226
        

    def led_control_callback(self,msg):
        self.get_logger().info('sending command: "%s"' % msg.data)
        self.steps=[]
        for i in range(len(self.delta_cmd)):
            self.delta_cmd_=self.delta_cmd[i]
            self.j=int(round(self.delta_cmd_/self.step))
                
            m=self.j
            self.steps.append(m)

        if self.steps:
            target_step = self.steps[0] # Ensure this matches below!
            
            # Format the integer number into a plain clean string
            mycmd = str(target_step)
            
            try:
                self.sock.sendto(mycmd.encode('utf-8'), (self.esp32_ip, self.esp32_port))
                self.get_logger().info(f'Wirelessly beamed step target to ESP32: {target_step}') 
            except Exception as e:
                self.get_logger().error(f'Wireless transmission failed: {e}')



def main(args=None):
    rclpy.init(args=args)
    led_node = LedNode()
    rclpy.spin(led_node)
    led_node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()




