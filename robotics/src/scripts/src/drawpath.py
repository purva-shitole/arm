#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

# External libs for plotting
import numpy as np
import cv2

class SquareTrajectoryAction(Node):
    def __init__(self):
        super().__init__('square_goal_node')

        # Action client (same as your original)
        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # GUI / plotting parameters
        self.canvas_size = 100                     # pixels (square canvas)
        self.center = self.canvas_size // 2        # pixel center (origin)
        self.scale = 50.0                         # pixels per meter (tweak as needed)
        self.bg_color = (255, 255, 255)            # white background
        self.path_points_world = []                # list of (x,y,z) tuples

        # create three named windows
        cv2.namedWindow("XY Plane", cv2.WINDOW_NORMAL)
        cv2.namedWindow("YZ Plane", cv2.WINDOW_NORMAL)
        cv2.namedWindow("XZ Plane", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("XY Plane", 500, 500)
        cv2.resizeWindow("YZ Plane", 500, 500)
        cv2.resizeWindow("XZ Plane", 500, 500)

        # path coordinates and joint conversion (kept from your code)
        self.path_points_coordinates = [
            (-0.15, 0.225, 0.1),
            (0.25, -0.32, 0.0),
            (-0.1, 0.3, 0.2),
            (-0.2, -0.2, 0.3),
            (-0.0, 0.12, 0.1),
            (-0.14, 0.23, 0.2),
        ]
        self.path_points = []
        self.coordinate_to_joint_angles()
        self.current_point_index = 0

        # wait for action server
        self._action_client.wait_for_server()

        # start sequence after small delay
        self.init_timer = self.create_timer(0.2, self.start_sequence)

        # GUI update timer: samples TF & redraws at ~20 Hz
        self.gui_timer = self.create_timer(0.05, self.update_gui)

    def coordinate_to_joint_angles(self):
        l_index = len(self.path_points_coordinates) - 1
        current_index = 0
        while current_index <= l_index:
            l = 0.25

            x = -0.203152
            y = 0.30722
            z = 0.0942152 - 0.082

            x2, y2, ze = self.path_points_coordinates[current_index]
            z2 = ze - 0.082

            v1 = (math.sqrt((x*x)+(y*y)))/l
            w1 = z/l

            v2 = (math.sqrt((x2*x2)+(y2*y2)))/l
            w2 = z2/l

            del1 = math.atan2(y,x)
            a1 = math.atan2(w1,v1) + math.acos(0.5*(math.sqrt((x*x)+(y*y)+(z*z)))/l)
            b1 = math.atan2((v1-math.cos(a1)),((math.sin(a1))-w1))

            del2 = math.atan2(y2,x2)
            a2 = math.atan2(w2,v2) + math.acos(0.5*(math.sqrt((x2*x2)+(y2*y2)+(z2*z2)))/l)
            b2 = math.atan2((v2-math.cos(a2)),((math.sin(a2))-w2))

            hip_joint_net = del1 - del2
            lower_joint_net = -a1 + a2
            upper_joint_net = b1 - b2 - a1 + a2
            self.path_points.append([hip_joint_net, lower_joint_net, upper_joint_net, 0.0])
            current_index += 1
        return self.path_points

    def start_sequence(self):
        # run once
        self.init_timer.cancel()
        self.log_end_effector_position()   # log initial pos
        self.send_next_corner()

    def send_next_corner(self):
        if self.current_point_index >= len(self.path_points):
            self.get_logger().info("Trajectory finished")
            # let timers finish then shutdown (cv windows destroyed in main finally)
            rclpy.shutdown()
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = ['hip_joint', 'lower_joint', 'upper_joint', 'ee_joint']

        point = JointTrajectoryPoint()
        point.positions = self.path_points[self.current_point_index]
        point.time_from_start = Duration(sec=1)
        goal_msg.trajectory.points.append(point)

        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning("Goal not accepted")
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        # after action completes for this point
        self.log_end_effector_position()
        self.current_point_index += 1
        self.send_next_corner()

    def log_end_effector_position(self):
        # Single TF lookup & log (keeps behavior similar to your original)
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time()
            )
            pos = t.transform.translation
            self.get_logger().info(f"pos: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}")
        except TransformException:
            # ignore failures here; GUI timer will keep trying
            pass

    def update_gui(self):
        """
        Called periodically: sample TF, append to trace, render three 2D projections,
        and show them in OpenCV windows.
        """
        # 1) sample TF
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'ee_link',
                rclpy.time.Time()
            )
            pos = t.transform.translation
            x, y, z = float(pos.x), float(pos.y), float(pos.z)

            # append only if changed significantly to avoid huge repeated identical points
            if len(self.path_points_world) == 0 or np.linalg.norm(np.array([x, y, z]) - np.array(self.path_points_world[-1])) > 1e-4:
                self.path_points_world.append((x, y, z))

        except TransformException:
            # skip if TF not available yet
            pass

        # 2) prepare blank canvases
        img_xy = np.full((self.canvas_size, self.canvas_size, 3), self.bg_color, dtype=np.uint8)
        img_yz = np.full((self.canvas_size, self.canvas_size, 3), self.bg_color, dtype=np.uint8)
        img_xz = np.full((self.canvas_size, self.canvas_size, 3), self.bg_color, dtype=np.uint8)

        # axes lines (center)
        cv2.line(img_xy, (self.center, 0), (self.center, self.canvas_size), (200,200,200), 1)
        cv2.line(img_xy, (0, self.center), (self.canvas_size, self.center), (200,200,200), 1)
        cv2.line(img_yz, (self.center, 0), (self.center, self.canvas_size), (200,200,200), 1)
        cv2.line(img_yz, (0, self.center), (self.canvas_size, self.center), (200,200,200), 1)
        cv2.line(img_xz, (self.center, 0), (self.center, self.canvas_size), (200,200,200), 1)
        cv2.line(img_xz, (0, self.center), (self.canvas_size, self.center), (200,200,200), 1)
        # 3) draw path for each plane
        if len(self.path_points_world) >= 1:
            pts_xy = []
            pts_yz = []
            pts_xz = []
            for (x, y, z) in self.path_points_world:
                px_xy = int(self.center + x * self.scale)
                py_xy = int(self.center - y * self.scale)   # invert y for image coords
                pts_xy.append((px_xy, py_xy))

                px_yz = int(self.center + y * self.scale)
                py_yz = int(self.center - z * self.scale)
                pts_yz.append((px_yz, py_yz))

                px_xz = int(self.center + x * self.scale)
                py_xz = int(self.center - z * self.scale)
                pts_xz.append((px_xz, py_xz))

            # Draw polylines (path)
            if len(pts_xy) >= 2:
                cv2.polylines(img_xy, [np.array(pts_xy, dtype=np.int32)], False, (0, 0, 255), 2)
            if len(pts_yz) >= 2:
                cv2.polylines(img_yz, [np.array(pts_yz, dtype=np.int32)], False, (0, 0, 255), 2)
            if len(pts_xz) >= 2:
                cv2.polylines(img_xz, [np.array(pts_xz, dtype=np.int32)], False, (0, 0, 255), 2)

            # draw last point as filled circle
            last_xy = pts_xy[-1]
            last_yz = pts_yz[-1]
            last_xz = pts_xz[-1]
            cv2.circle(img_xy, last_xy, 5, (0, 128, 255), -1)
            cv2.circle(img_yz, last_yz, 5, (0, 128, 255), -1)
            cv2.circle(img_xz, last_xz, 5, (0, 128, 255), -1)

        # 4) show text labels (optional)
        cv2.putText(img_xy, "X -> right, Y -> up", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (50,50,50), 1)
        cv2.putText(img_yz, "Y -> right, Z -> up", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (50,50,50), 1)
        cv2.putText(img_xz, "X -> right, Z -> up", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (50,50,50), 1)

        # 5) display
        cv2.imshow("XY Plane", img_xy)
        cv2.imshow("YZ Plane", img_yz)
        cv2.imshow("XZ Plane", img_xz)
        # required for OpenCV windows to update
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = SquareTrajectoryAction()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # ensure windows are closed on exit
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()