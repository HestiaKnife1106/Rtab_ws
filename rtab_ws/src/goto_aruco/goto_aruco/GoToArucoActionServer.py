#!/usr/bin/python3
import math
from rclpy.executors import MultiThreadedExecutor
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, PoseStamped, Pose
import tf_transformations
import copy, threading, time

from goto_aruco_action_interface.action import GotoAruco

class GoToArucoActionServer(Node):
    def __init__(self):
        '''
        Action server that moves the robot to a specified distance from an ArUco marker.
        - Subscribe to ArUco marker poses
        - Compute an averaged goal position (aruco_pose_callback)
        - Publish that as a PoseStamped (aruco_goal_pose)
        - Then move the robot toward it via a GotoAruco action server

        topic: 
        - cmd_vel (Twist): to command robot velocity (publisher)
        - odom: Get robot position from odometry (subscriber)
        - aruco_poses (PoseArray): detected ArUco marker poses (subscriber) needs to be published by another node
        - aruco_goal_pose (PoseStamped): the computed goal pose to reach near the ArUco marker (publisher)
        - action server for go_to_aruco (GotoAruco): action server to move to the ArUco marker
        '''
        super().__init__('go_to_aruco_action_server')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.goal_x = None # example goal
        self.goal_y = None  # example goal
        self.goal_theta = 0 #math.pi / 2 # Radians
        self.Kp_linear = 0.5
        self.Kp_angular = 2.0
        self.max_v_linear = 0.1
        self.min_v_linear = 0.007
        self.max_v_angular = 1.0#4.0
        self.min_v_angular = 0.04
        self.linear_tolerance = 0.03#0.03
        self.orientation_tolerance = 0.01
        self.aruco_pose_sub = self.create_subscription(PoseArray, 'aruco_poses', self.aruco_pose_callback, 10)
        self.goal_pub = self.create_publisher(PoseStamped, 'aruco_goal_pose', 10)

        self.goal_reached = False
        self.flag_waiting_for_aruco = False
        # self._lock_flag_waiting_for_aruco = threading.Lock()
        self.distance_to_pose = 0.54
        self._action_server = ActionServer(
            self,
            GotoAruco,
            'go_to_aruco',
            self.execute_callback)
        
        self.odom_frame = 'odom'

        self.marker_timestamp = None

        # Buffer to average several ArUco detections to reduce camera shake noise
        self.aruco_buffer = []      # list of (x, y, yaw)
        self.aruco_buffer_size = 20  # number of samples to average (tuneable)
        # Outlier filtering parameters (tune as needed)
        self.aruco_outlier_distance_k = 2.0        # multiplier for distance std to reject outliers
        self.aruco_outlier_min_samples = 5        # minimum samples required after filtering
        self.aruco_outlier_angle_thresh = 0.785   # 45 degrees (radians) angular threshold

        self.latest_raw_aruco_pose = None

        self.get_logger().info("GoToAruco Action Server has been started.")

    def execute_callback(self, goal_handle: ServerGoalHandle):
        self.get_logger().info('Executing goal...')
        self.distance_to_pose = goal_handle.request.distance_to_pose
        self.linear_tolerance = goal_handle.request.linear_tolerance
        self.orientation_tolerance = goal_handle.request.orientation_tolerance
        self.get_logger().info(f"Requested distance to pose: {self.distance_to_pose}")
        self.get_logger().info(f"Requested linear tolerance: {self.linear_tolerance}")
        self.get_logger().info(f"Requested orientation tolerance: {self.orientation_tolerance}")
        result = GotoAruco.Result()
        self.goal_reached = False
        feedback_msg = GotoAruco.Feedback()
        feedback_msg.distance_remaining = 5487.0
        result.success = False
        while self.goal_reached is False:
            time.sleep(5.5)
            goal_handle.publish_feedback(feedback_msg)
            self.get_logger().info(f'goal_reached: {self.goal_reached}')

        result.success = True
        goal_handle.succeed()
        self.get_logger().info(f'Goal succeeded at distance to ArUco: {self.distance_to_pose}')
        self.goal_x = None
        self.goal_y = None
        return result

    def aruco_pose_callback(self, msg): #msg is of type geometry_msgs/msg/PoseArray, where msg.poses is a list of detected ArUco marker poses.
        if not msg.poses or self.goal_reached is True or self.goal_x is not None or self.goal_y is not None:
            return
        # use timestamp of message
        self.marker_timestamp = msg.header.stamp # store timestamp of latest marker detection

        # copy the incoming pose so _move_along_z_axis doesn't mutate msg
        marker_pose = copy.deepcopy(msg.poses[0]) # Deep-copies the first detected pose so later modifications don’t affect the original message (msg).
        shift_marker_pose, z_yaw = self._move_along_z_axis(marker_pose, distance=self.distance_to_pose)

        # collect sample (x, y, yaw)
        # Each time an ArUco marker is detected, the system records one sample of (x, y, yaw) into a buffer.This helps smooth noisy detections by averaging multiple readings.
        sample_x = shift_marker_pose.position.x
        sample_y = shift_marker_pose.position.y
        sample_yaw = z_yaw
        self.aruco_buffer.append((sample_x, sample_y, sample_yaw)) # 為什麼存的是robot在odom的座標，而不是marker在robot的座標？

        # wait until we have enough samples
        if len(self.aruco_buffer) < self.aruco_buffer_size:
            self.flag_waiting_for_aruco = True
            self.get_logger().info(f"Collected {len(self.aruco_buffer)}/{self.aruco_buffer_size} ArUco samples, waiting to average.")
            return
        else:
            self.flag_waiting_for_aruco = False

        filtered_aruco_buffer = self._filter_aruco_outliers(self.aruco_buffer)
        
        # compute averaged position
        avg_x = sum(s[0] for s in filtered_aruco_buffer) / len(filtered_aruco_buffer)
        avg_y = sum(s[1] for s in filtered_aruco_buffer) / len(filtered_aruco_buffer)

        # compute circular mean for yaw
        sin_sum = sum(math.sin(s[2]) for s in filtered_aruco_buffer)
        cos_sum = sum(math.cos(s[2]) for s in filtered_aruco_buffer)
        avg_yaw = math.atan2(sin_sum, cos_sum)

        # set averaged goal
        self.goal_x = avg_x
        self.goal_y = avg_y
        self.goal_theta = ((avg_yaw + math.pi) + math.pi) % (2 * math.pi) - math.pi
        self.get_logger().info(f"Averaged goal set: ({self.goal_x}, {self.goal_y}, {self.goal_theta})")

        # publish goal pose
        goal_msg = PoseStamped() # Create a new PoseStamped message to publish the computed goal pose.
        goal_msg.header.frame_id = self.odom_frame
        goal_msg.pose.position.x = self.goal_x
        goal_msg.pose.position.y = self.goal_y
        goal_msg.pose.position.z = 0.0

        # Convert yaw to quaternion for orientation
        quat = tf_transformations.quaternion_from_euler(0.0, 0.0, self.goal_theta)
        goal_msg.pose.orientation.x = quat[0]
        goal_msg.pose.orientation.y = quat[1]
        goal_msg.pose.orientation.z = quat[2]
        goal_msg.pose.orientation.w = quat[3]

        # When enough samples collected (default 20), compute average position and orientation, reject outliers, and publish a single averaged PoseStamped goal.
        self.goal_pub.publish(goal_msg)

        # clear buffer for next averaging cycle
        self.aruco_buffer.clear()

    def _filter_aruco_outliers(self, buf):
        """
        Remove positional and angular outliers from a buffer of (x, y, yaw) samples.
        Returns a filtered list; if filtering leaves too few samples, returns the original buffer.
        """
        if not buf:
            return []

        # position mean
        mean_x = sum(s[0] for s in buf) / len(buf)
        mean_y = sum(s[1] for s in buf) / len(buf)

        # distances from mean
        dists = [math.hypot(s[0] - mean_x, s[1] - mean_y) for s in buf]
        mean_dist = sum(dists) / len(dists)
        var_dist = sum((d - mean_dist) ** 2 for d in dists) / len(dists)
        std_dist = math.sqrt(var_dist)

        # circular mean for yaw (used for angular filtering)
        sin_sum = sum(math.sin(s[2]) for s in buf)
        cos_sum = sum(math.cos(s[2]) for s in buf)
        mean_yaw = math.atan2(sin_sum, cos_sum)

        # distance threshold (if std_dist ~ 0, allow all)
        if std_dist < 1e-6:
            dist_threshold = float('inf')
        else:
            dist_threshold = max(0.02, self.aruco_outlier_distance_k * std_dist)

        # filter samples
        filtered = []
        for s, d in zip(buf, dists):
            ang_diff = self.normalize_angle(s[2] - mean_yaw)
            if d <= dist_threshold and abs(ang_diff) <= self.aruco_outlier_angle_thresh:
                filtered.append(s)

        # fallback: if too few samples after filtering, use original buffer
        if len(filtered) < self.aruco_outlier_min_samples:
            self.get_logger().info(f"Filtered ArUco samples too few ({len(filtered)}), using all {len(buf)} samples.")
            return buf

        return filtered
    
    def odom_callback(self, msg):
        '''
        Move the robot toward the goal position using proportional control.
        
        If farther than linear_tolerance:
        → drive forward and rotate toward goal (twist.linear.x, twist.angular.z)

        Else if close but orientation off:
        → rotate in place to align

        Else:
        → stop and mark goal_reached = True

        That variable ends the action loop and returns success to the client.
        '''
        if self.goal_reached or self.goal_x is None or self.goal_y is None:
            return
        odom_x = msg.pose.pose.position.x
        odom_y = msg.pose.pose.position.y

        # extract yaw from quaternion
        orientation_q = msg.pose.pose.orientation
        siny_cosp = 2 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y)
        cosy_cosp = 1 - 2 * (orientation_q.y * orientation_q.y + orientation_q.z * orientation_q.z)
        theta = math.atan2(siny_cosp, cosy_cosp)

        # If no recent ArUco detection, spin to find it
        # if self.marker_timestamp is None or \
        #     (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - \
        #      self.marker_timestamp.sec + self.marker_timestamp.nanosec * 1e-9) > 60.0:
        #     self.goal_x = odom_x
        #     self.goal_y = odom_y
        #     self.goal_theta = ((theta + 0.1) + math.pi) % (2 * math.pi) - math.pi

        dx = self.goal_x - odom_x
        dy = self.goal_y - odom_y
        distance = math.sqrt(dx**2 + dy**2)
        angle_to_goal = math.atan2(dy, dx)
        angle_diff_to_goalPose = self.normalize_angle(angle_to_goal - theta)
        angle_diff_to_goalOrient = self.normalize_angle(self.goal_theta - theta)

        twist = Twist()
        if distance > self.linear_tolerance:
            # self.min_v_linear self.min_v_angular
            # twist.linear.x = min(self.Kp_linear * distance, self.max_v_linear)
            linear_x = self.Kp_linear * distance
            twist.linear.x = math.copysign(min(max(abs(linear_x), self.min_v_linear), self.max_v_linear),linear_x)
            # twist.angular.z = min(self.Kp_angular * angle_diff_to_goalPose, self.max_v_angular)
            angular_z = self.Kp_angular * angle_diff_to_goalPose
            twist.angular.z = math.copysign(min(max(abs(angular_z), self.min_v_angular), self.max_v_angular),angular_z)
        # elif abs(angle_diff_to_goalOrient) > self.orientation_tolerance:
        elif abs(angle_diff_to_goalOrient) > self.orientation_tolerance: # orientation adjustment
            # Rotate in place to match final orientation
            twist.linear.x = 0.0
            # twist.angular.z = min(self.Kp_angular * angle_diff_to_goalOrient, self.max_v_angular)
            angular_z = self.Kp_angular * angle_diff_to_goalOrient
            twist.angular.z = math.copysign(min(max(abs(angular_z), self.min_v_angular), self.max_v_angular),angular_z)
        elif self.flag_waiting_for_aruco: # don't consider goal reached until we have a refined ArUco pose
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.get_logger().info("Waiting for ArUco pose to refine goal...")
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.get_logger().info("Goal reached!")
            self.goal_reached = True

        self.cmd_pub.publish(twist)

    def _move_along_z_axis(self, pose: Pose, distance=0.1):
        """
        Move the pose along its local z-axis by a certain distance.
        Args:
            pose (Pose): The original pose.
            distance (float): Distance to move along the local z-axis.
        Returns:
            Pose: The new pose after moving along the z-axis.
            float: The yaw of the z-axis in the world frame.
        """
        # Extract the quaternion
        q = pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        
        # Get rotation matrix from quaternion
        rot_matrix = tf_transformations.quaternion_matrix(quat)  # 4x4 matrix
        
        # The local z axis of the pose in world frame
        z_axis = rot_matrix[0:3, 2]  # Extract Z column from rotation matrix
        
        # Add distance along z axis to position
        pose.position.x += z_axis[0] * distance
        pose.position.y += z_axis[1] * distance
        pose.position.z += z_axis[2] * distance

        # The yaw of the z-axis on frame
        z_yaw = math.atan2(z_axis[1], z_axis[0])
        return pose, z_yaw

    def orientation_from_pose_to_pose(self, from_pose: Pose, to_pose: Pose):
        dx = to_pose.position.x - from_pose.position.x
        dy = to_pose.position.y - from_pose.position.y
        yaw = math.atan2(dy, dx)
        return yaw

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = GoToArucoActionServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # proper cleanup
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()
    # rclpy.spin(node)
    # node.destroy_node()
    # rclpy.shutdown()

if __name__ == '__main__':
    main()