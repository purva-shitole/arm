#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Float64MultiArray
from tf_transformations import (
    quaternion_multiply,
    quaternion_inverse,
)
import time

Z_BIAS = 0.08
SPEED_LIM = 0.3
ANG_VEL_LIM = 1.0

THRESHOLD = 0.03
HEIGHT_THRESHOLD = 0.01


def clamp(val, lim):
    return max(min(val, lim), -lim)


def calculate_P_correction(k, curr_val, fin_val):
    return k * (fin_val - curr_val)


def calculate_quart_correction(k, curr_q, final_q):
    q_err = quaternion_multiply(final_q, quaternion_inverse(curr_q))
    try:
        angle = 2 * math.acos(q_err[3])
    except:
        angle = 0
    if angle > math.pi:
        angle -= 2 * math.pi
    mag = math.sqrt(q_err[0] ** 2 + q_err[1] ** 2 + q_err[2] ** 2)
    axis = (q_err[0] / mag, q_err[1] / mag, q_err[2] / mag)
    x = clamp(k * angle * axis[0], ANG_VEL_LIM)
    y = clamp(k * angle * axis[1], ANG_VEL_LIM)
    z = clamp(k * angle * axis[2], ANG_VEL_LIM)
    return (x, y, z)


def quat_OK(q1, q2):
    a = math.fabs(q1[0] - q2[0]) < THRESHOLD
    b = math.fabs(q1[1] - q2[1]) < THRESHOLD
    c = math.fabs(q1[2] - q2[2]) < THRESHOLD
    d = math.fabs(q1[3] - q2[3]) < THRESHOLD
    return a and b and c and d


class JointServoNode(Node):
    def __init__(self):
        super().__init__("joint_servo_node")
        self.pub_rot = self.create_publisher(Float64MultiArray, "/delta_joint_cmds", 10)
        self.pub_lin = self.create_publisher(Twist, "/delta_twist_cmds", 10)

        self.end_pt_sub = self.create_subscription(
            PoseStamped, "/tcp_pose_raw", self.end_pos_callback, 10
        )

        self.targets = [
            ((-0.214, -0.532, 0.557), (0.707, 0.028, 0.034, 0.707)),
            ((0.114, -0.109, 0.557), (0.707, 0.028, 0.034, 0.707)),
            ((0.214, 0.501, 0.557), (0.4545195, 0.5416752, 0.5416752, 0.4545195)),
            ((-0.159, 0.501, 0.415), (0.029, 0.997, 0.045, 0.033)),
            ((-0.606, 0.301, 0.557), (0.029, 0.997, 0.045, 0.033)),
            ((-0.806, 0.010, 0.182), (-0.684, 0.726, 0.05, 0.008)),
        ]
        self.target_index = 0
        self.target_pos = self.targets[0][0]
        self.target_quat = self.targets[0][1]
        self.position = None

        self.current_mode = 0
        self.quat = None

        self.timer_period = 0.05
        self.timer_lin = self.create_timer(self.timer_period, self.publish_twist)
        self.control_loop_timer = self.create_timer(
            self.timer_period, self.control_loop
        )

        self.twist_cmd = Twist()

        self.running = True

    def control_loop(self):
        if self.position == None or self.quat == None:
            print("No pos or rot")
            return

        match self.current_mode:
            case 0:
                z_corr = calculate_P_correction(
                    5.0, self.position[2], self.target_pos[2]
                )
                z_corr = clamp(z_corr, SPEED_LIM)
                self.twist_cmd.linear.z = z_corr

                if math.fabs(self.target_pos[2] - self.position[2]) < HEIGHT_THRESHOLD:
                    self.stop()
                    self.current_mode = 1
            case 1:
                ang_vels = calculate_quart_correction(1.0, self.quat, self.target_quat)
                self.twist_cmd.angular.x = ang_vels[0]
                self.twist_cmd.angular.y = ang_vels[1]
                self.twist_cmd.angular.z = ang_vels[2]

                if quat_OK(self.quat, self.target_quat):
                    self.current_mode = 2
                    self.stop()
            case 2:
                x_corr = calculate_P_correction(
                    2.0, self.position[0], self.target_pos[0]
                )
                y_corr = calculate_P_correction(
                    2.0, self.position[1], self.target_pos[1]
                )
                x_corr = clamp(x_corr, SPEED_LIM)
                y_corr = clamp(y_corr, SPEED_LIM)
                self.twist_cmd.linear.x = x_corr
                self.twist_cmd.linear.y = y_corr

                if (
                    math.fabs(self.position[0] - self.target_pos[0]) < THRESHOLD
                    and math.fabs(self.position[1] - self.target_pos[1]) < THRESHOLD
                ):
                    self.stop()
                    self.current_mode = 0
                    self.next_target()

            case _:
                return

    def publish_twist(self):
        self.pub_lin.publish(self.twist_cmd)

    def next_target(self):
        time.sleep(1.0)
        self.target_index += 1
        print("-" * 5, "Target reached", "-" * 5)
        print(self.target_index)
        print(self.position)
        print(self.quat)
        print("-" * 25)
        if self.target_index == len(self.targets):
            self.running = False
            return
        self.target_pos = self.targets[self.target_index][0]
        self.target_quat = self.targets[self.target_index][1]

    def stop(self):
        self.twist_cmd = Twist()
        self.pub_lin.publish(self.twist_cmd)

    def end_pos_callback(self, msg: PoseStamped):
        pos = msg.pose.position
        q = msg.pose.orientation
        self.quat = (q.x, q.y, q.z, q.w)
        self.position = (pos.x, pos.y, pos.z - Z_BIAS)


def main(args=None):
    rclpy.init(args=args)
    node = JointServoNode()
    while node.running:
        rclpy.spin_once(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
