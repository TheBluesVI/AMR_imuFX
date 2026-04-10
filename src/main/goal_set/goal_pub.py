#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose

WAYPOINTS = [
    (1.5,   0.2,  0.0),   # x, y, yaw(deg)
    (-7.0, 4.0, 90.0),
]
TOTAL_LAPS = 40

class NavGoalSender(Node):
    def __init__(self):
        super().__init__('nav_goal_sender')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self._waypoints = WAYPOINTS
        self._total_laps = TOTAL_LAPS
        self._current_lap = 0
        self._current_wp = 0

    def start(self):
        self.get_logger().info(
            f"Bắt đầu chạy {self._total_laps} vòng "
            f"với {len(self._waypoints)} waypoints"
        )
        self._client.wait_for_server()
        self._send_next_goal()

    def _send_next_goal(self):
        # Kiểm tra hoàn thành
        if self._current_lap >= self._total_laps:
            self.get_logger().info(
                f"✅ Hoàn thành {self._total_laps} vòng!"
            )
            rclpy.shutdown()
            return

        x, y, yaw_deg = self._waypoints[self._current_wp]
        yaw = math.radians(yaw_deg)

        self.get_logger().info(
            f"[Vòng {self._current_lap + 1}/{self._total_laps}] "
            f"[WP {self._current_wp + 1}/{len(self._waypoints)}] "
            f"→ x={x:.1f}, y={y:.1f}, yaw={yaw_deg:.0f}°"
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        future = self._client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal bị từ chối, thử lại...")
            self._send_next_goal()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        result = future.result()
        status = result.status

        if status == 4:  # SUCCEEDED
            self.get_logger().info(
                f"✅ Đến WP {self._current_wp + 1} thành công"
            )
        else:
            self.get_logger().warn(
                f"⚠️ WP {self._current_wp + 1} thất bại (status={status}), bỏ qua"
            )

        # Chuyển waypoint tiếp theo
        self._current_wp += 1
        if self._current_wp >= len(self._waypoints):
            self._current_wp = 0
            self._current_lap += 1
            self.get_logger().info(
                f"🔄 Hoàn thành vòng {self._current_lap}/{self._total_laps}"
            )

        self._send_next_goal()


def main(args=None):
    rclpy.init(args=args)
    node = NavGoalSender()
    node.start()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
