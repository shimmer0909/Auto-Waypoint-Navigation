import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped 
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from std_msgs.msg import Bool


class WaypointExecutor(Node):
    def __init__(self):
        super().__init__('waypoint_executor')
        self.create_subscription(PoseStamped, '/next_waypoint', self.wp_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.goal_queue = []
        self.current_goal_active = False
        self.consecutive_failures = 0

        self.reached_pub = self.create_publisher(Bool, "/waypoint_reached", 10)
        self.declare_parameter('max_consecutive_failures', 12)

    def wp_callback(self, wp):
        self.goal_queue.append(wp)
        if not self.current_goal_active:
            self.send_next_goal()

    def send_next_goal(self):
        if len(self.goal_queue) == 0:
            self.current_goal_active = False
            return

        wp = self.goal_queue.pop(0)
        goal = NavigateToPose.Goal()
        goal.pose = wp

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 action server not available after 5 s — skipping waypoint")
            self.current_goal_active = False
            self.send_next_goal()
            return
        self.get_logger().info(
            f"Navigating → ({wp.pose.position.x:.2f}, {wp.pose.position.y:.2f})"
        )
        self.current_goal_active = True
        send_goal_future = self.nav_client.send_goal_async(goal)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by Nav2 action server")
            self.current_goal_active = False
            self.send_next_goal()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        status = future.result().status
        MAX_CONSECUTIVE_FAILURES = self.get_parameter('max_consecutive_failures').value

        if status == 4:  # STATUS_SUCCEEDED
            self.get_logger().info("Waypoint reached")
            self.consecutive_failures = 0
            self.reached_pub.publish(Bool(data=True))
        else:
            self.consecutive_failures += 1
            if self.consecutive_failures >= MAX_CONSECUTIVE_FAILURES:
                self.get_logger().warn(
                    f"Goal aborted (status={status}) — {self.consecutive_failures} consecutive "
                    f"failures, stopping feed until recovery (press Back Up)"
                )
                self.reached_pub.publish(Bool(data=False))  # stop generator
            else:
                self.get_logger().warn(
                    f"Goal aborted (status={status}) — skipping "
                    f"({self.consecutive_failures}/{MAX_CONSECUTIVE_FAILURES})"
                )
                self.reached_pub.publish(Bool(data=True))   # continue to next waypoint

        self.current_goal_active = False
        self.send_next_goal()

def main(args=None):
    rclpy.init(args=args)

    node = WaypointExecutor()
    rclpy.spin(node)

    rclpy.shutdown()
