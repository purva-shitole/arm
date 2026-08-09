#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class JointServoNode(Node):
    def __init__(self):
        super().__init__('joint_servo_node')
        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        
        # Setup TF listener to get the actual pose from the robot state
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer_period = 0.1 
        self.timer = self.create_timer(self.timer_period, self.control_loop)

        # Your robot has 4 joints: [hip, lower, upper, ee]
        self.delta_cmd = Float64MultiArray()
        self.delta_cmd.data = [0.0, 0.0, 0.0, 0.0] 
        self.initial_state=[0.0,0.0,0.0,0.0]

        self.step=0.017904931097838226
        self.i=self.delta_cmd.data[0]/self.step
        self.j=self.delta_cmd.data[1]/self.step
        self.k=self.delta_cmd.data[2]/self.step
        self.l=self.delta_cmd.data[3]/self.step
        self.tolerance=0.01
        self.a,self.b,self.c,self.d=0,0,0,0

    def control_loop(self):
        # 1. Try to get the current position of the end effector (ee_link) 
        # relative to the base (base_link)
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time())
            
            pos = t.transform.translation
            rot = t.transform.rotation
            
            self.get_logger().info(f"x={pos.x:.2f}, y={pos.y:.2f}, z={pos.z:.2f}")
            # Now you can use 'pos' to calculate your next movement!
            
            for x in range(0,4):
                if self.a<=int(self.i):
                    self.initial_state[x]+=self.step
                    self.a+=1
                elif self.b<=int(self.j):
                    self.initial_state[x]+=self.step
                    self.b+=1
                elif self.c<=int(self.k):
                    self.initial_state[x]+=self.step
                    self.c+=1
                elif self.d<=int(self.l):
                    self.initial_state[x]+=self.step
                    self.d+=1                    
                                                        

    

        except TransformException as ex:
            self.get_logger().info(f'Could not transform base_link to ee_link: {ex}')

        self.delta_cmd=self.initial_state
        # 2. Publish your command
        self.pub.publish(self.delta_cmd)

def main(args=None):
    rclpy.init(args=args)
    node = JointServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()