#!/usr/bin/python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Pose
import tf_transformations

class GoToPose(Node):
    def __init__(self):
        super().__init__('go_to_pose')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.goal_x = 1.0 # example goal
        self.goal_y = 0.0  # example goal
        self.goal_theta = math.pi / 2 # Radians
        self.Kp_linear = 0.5
        self.Kp_angular = 2.0
        self.max_v_linear = 0.1
        self.max_v_angular = 4.0
        self.linear_tolerance = 0.05
        self.orientation_tolerance = 0.1
        self.aruco_pose_sub = self.create_subscription(PoseArray, 'aruco_poses', self.aruco_pose_callback, 10)

        self.get_logger().info("GoToPose node has been started.")

    def aruco_pose_callback(self, msg):
        if msg.poses:
            # Get the first detected marker's pose
            marker_pose = msg.poses[0]
            self.goal_x = marker_pose.position.x
            self.goal_y = marker_pose.position.y
            quat = [marker_pose.orientation.x, marker_pose.orientation.y, marker_pose.orientation.z, marker_pose.orientation.w]
            (roll, pitch, yaw) = tf_transformations.euler_from_quaternion(quat)
            self.goal_theta = yaw
            self.get_logger().info(f"New goal set: ({self.goal_x}, {self.goal_y}, {self.goal_theta})")

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        # extract yaw from quaternion
        orientation_q = msg.pose.pose.orientation
        siny_cosp = 2 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y)
        cosy_cosp = 1 - 2 * (orientation_q.y * orientation_q.y + orientation_q.z * orientation_q.z)
        theta = math.atan2(siny_cosp, cosy_cosp)

        dx = self.goal_x - x
        dy = self.goal_y - y
        distance = math.sqrt(dx**2 + dy**2)
        angle_to_goal = math.atan2(dy, dx)
        angle_diff_to_goalPose = self.normalize_angle(angle_to_goal - theta)
        angle_diff_to_goalOrient = self.normalize_angle(self.goal_theta - theta)

        twist = Twist()
        if distance > self.linear_tolerance:
            twist.linear.x = min(self.Kp_linear * distance, self.max_v_linear)
            twist.angular.z = min(self.Kp_angular * angle_diff_to_goalPose, self.max_v_angular)
        elif abs(angle_diff_to_goalOrient) > self.orientation_tolerance:
            # Rotate in place to match final orientation
            twist.linear.x = 0.0
            twist.angular.z = min(self.Kp_angular * angle_diff_to_goalOrient, self.max_v_angular)
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.get_logger().info("Goal reached!")

        self.cmd_pub.publish(twist)

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = GoToPose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()