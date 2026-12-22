import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
import time

from goto_aruco_action_interface.action import GotoAruco


class GoToArucoActionClient(Node):
    ''' Action Client to send goals to the GoToAruco Action Server '''

    def __init__(self):
        super().__init__('go_to_aruco_action_client')
        self.success = False
        self._action_client = ActionClient(self, GotoAruco, 'go_to_aruco')

    def send_goal(self, distance_to_pose=0.54, # distance in meters to stop in front of the marker
                        linear_tolerance=0.1, # acceptable linear error in meters
                        orientation_tolerance=0.01): # acceptable angular error in radians
        self.success = False
        goal_msg = GotoAruco.Goal()
        goal_msg.distance_to_pose = distance_to_pose
        goal_msg.linear_tolerance = linear_tolerance
        goal_msg.orientation_tolerance = orientation_tolerance
        self._action_client.wait_for_server()

        self._send_goal_future = self._action_client.send_goal_async(goal_msg)

        self._send_goal_future.add_done_callback(self.goal_response_callback)

        return self._send_goal_future

    def goal_response_callback(self, future):
        goal_handle  = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return
        self.get_logger().info('Goal accepted :)')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Result: {result.success}')
        self.success = result.success
        # self.get_logger().info('Shutting down node.')
        # self.destroy_node()

def main(args=None):
    rclpy.init(args=args)

    action_client = GoToArucoActionClient()

    # action_run_cnt = 0
    # # while rclpy.ok():
    # action_run_cnt += 1
    # rclpy.spin(action_client)
    future = action_client.send_goal(distance_to_pose = 0.6,
                                     linear_tolerance = 0.3,
                                     orientation_tolerance = 0.01)
    while rclpy.ok() and not action_client.success:
        rclpy.spin_once(action_client)

    future = action_client.send_goal(distance_to_pose = 0.53,
                                     linear_tolerance = 0.1,
                                     orientation_tolerance = 0.01)
    while rclpy.ok() and not action_client.success:
        rclpy.spin_once(action_client)
    rclpy.shutdown()


if __name__ == '__main__':
    main()  