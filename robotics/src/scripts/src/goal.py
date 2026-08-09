#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration as RclpyDuration
from rclpy.action import ActionClient

from moveit_msgs.srv import GetPositionIK
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PositionIKRequest

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

print("NODE STARTED")

# ----- NOTE: update these names to match your robot config -----
JOINT_NAMES = ['hip_joint', 'lower_joint', 'upper_joint', 'ee_joint']
IK_SERVICE = '/compute_ik'   # must be provided by MoveIt or another IK node
IK_GROUP_NAME = 'joint_trajectory_controller'        # planning group used by the IK solver (SRDF/MoveIt group)
CONTROLLER_ACTION = '/joint_trajectory_controller/follow_joint_trajectory'
# ---------------------------------------------------------------

class CartesianSquareIK(Node):
    def __init__(self):
        super().__init__('cartesian_square_ik')

        # Action client for trajectory controller
        self._action_client = ActionClient(self, FollowJointTrajectory, CONTROLLER_ACTION)
        self.get_logger().info(f"Waiting for action server `{CONTROLLER_ACTION}`...")
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn(f"Action server `{CONTROLLER_ACTION}` not available yet. Continuing; will try to send later.")

        # IK service client
        self.ik_client = self.create_client(GetPositionIK, IK_SERVICE)
        if not self.ik_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(f"IK service `{IK_SERVICE}` not available (yet). The node still starts but IK calls will fail until service is up.")

        # subscription to joint_states (we send current joint state in IK request)
        self.latest_joint_state = None
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)

        # define square in Cartesian base_link frame (meters)
        self.square_points = [
            [-0.203,  0.307, 0.081],
            [-0.115, 0.382, 0.056],
            [-0.090,0.318, 0.126],
            [-0.310, 0.251, 0.056],
            [-0.203,  0.307, 0.081],
        ]
        self.current_idx = 0
        self.send_in_progress = False

        # Start after a short delay to let joint_states populate
        self.create_timer(1.0, self.start_sequence, callback_group=None)

    def joint_state_cb(self, msg: JointState):
        self.latest_joint_state = msg

    def start_sequence(self):
        # one-shot timer
        try:
            self.destroy_timer(self.timers[0])
        except Exception:
            pass

        self.get_logger().info("Starting Cartesian square sequence (IK -> controller).")
        self.send_next_point()

    def send_next_point(self):
        if self.send_in_progress:
            return

        if self.current_idx >= len(self.square_points):
            self.get_logger().info("Finished all waypoints.")
            return

        xyz = self.square_points[self.current_idx]
        self.get_logger().info(f"Requesting IK for point {self.current_idx}: {xyz}")
        self.request_ik_async(xyz[0], xyz[1], xyz[2])

    def request_ik_async(self, x, y, z):
        if not self.ik_client.service_is_ready():
            self.get_logger().error(f"IK service `{IK_SERVICE}` not available. Cannot compute IK.")
            return

        req = GetPositionIK.Request()
        # Build PositionIKRequest inside the service request
        req.ik_request = PositionIKRequest()
        req.ik_request.group_name = IK_GROUP_NAME
        req.ik_request.ik_link_name = "ee_link"  
        req.ik_request.avoid_collisions = False

        # desired pose (PoseStamped)
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = 'base_link'
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose.position.x = x
        pose_stamped.pose.position.y = y
        pose_stamped.pose.position.z = z
        # simple neutral orientation (identity quaternion)
        pose_stamped.pose.orientation.x = 0.0
        pose_stamped.pose.orientation.y = 0.0
        pose_stamped.pose.orientation.z = 0.0
        pose_stamped.pose.orientation.w = 1.0
        req.ik_request.pose_stamped = pose_stamped

        # robot_state.joint_state: important to seed IK with current positions
        if self.latest_joint_state is not None:
            req.ik_request.robot_state.joint_state = self.latest_joint_state
        else:
            # fallback: send a default joint state with zeros (not ideal)
            js = JointState()
            js.name = JOINT_NAMES
            js.position = [0.0] * len(JOINT_NAMES)
            req.ik_request.robot_state.joint_state = js
            self.get_logger().warn("No joint_states received yet; sending zeros in IK request (may be invalid).")

        future = self.ik_client.call_async(req)
        future.add_done_callback(self.ik_response_cb)

    def ik_response_cb(self, future):
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().error(f"IK service call threw exception: {e}")
            return

        # check error code (1 usually means success in MoveIt error codes)
        err_val = getattr(resp.error_code, "val", None)
        if err_val != 1:
            self.get_logger().error(f"IK failed (error_code={err_val}). Skipping this point.")
            # you might want to retry or abort here
            self.current_idx += 1
            self.send_next_point()
            return

        # find joint positions for our joint order
        sol_js = resp.solution.joint_state
        # Solution may contain many joints; pick ones in JOINT_NAMES order
        joint_positions = []
        name_to_pos = dict(zip(sol_js.name, sol_js.position))
        try:
            for j in JOINT_NAMES:
                joint_positions.append(float(name_to_pos[j]))
        except KeyError:
            self.get_logger().error("IK solution does not contain all required joints. Response joints: " + str(sol_js.name))
            return

        # send to controller
        self.get_logger().info(f"IK success — joints: {joint_positions}")
        self.send_to_controller(joint_positions)

    def send_to_controller(self, joint_positions):
        # Construct FollowJointTrajectory.Goal
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions = joint_positions

        # set time_from_start = 2 seconds
        d = Duration()
        d.sec = 2
        d.nanosec = 0
        point.time_from_start = d

        goal_msg.trajectory.points.append(point)

        self.get_logger().info("Sending trajectory goal to controller...")
        self.send_in_progress = True
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f"Goal send error: {e}")
            self.send_in_progress = False
            return

        if not goal_handle.accepted:
            self.get_logger().error("Trajectory goal was rejected by controller.")
            self.send_in_progress = False
            return

        self.get_logger().info("Trajectory goal accepted, waiting for result...")
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_cb)

    def get_result_cb(self, future):
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().error(f"Get result exception: {e}")
            self.send_in_progress = False
            return

        self.get_logger().info("Controller finished with result.")
        self.send_in_progress = False
        # go to next point
        self.current_idx += 1
        # small delay to allow joint_states to update (optional)
        self.create_timer(0.05, lambda: self.send_next_point())

def main(args=None):
    rclpy.init(args=args)
    node = CartesianSquareIK()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()