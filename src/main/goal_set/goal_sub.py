import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

class GoalSubscriber(Node):

    def __init__(self):
        super().__init__('goal_subscriber')

        qos_profile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.subscription = self.create_subscription(
            Vector3,
            '/goal_send',
            self.listener_callback,
            qos_profile
        )

    def listener_callback(self, msg):
        self.get_logger().info(
            f"Received goal -> x={msg.x}, y={msg.y}, yaw={msg.z}"
        )

def main(args=None):
    rclpy.init(args=args)
    print("goal")
    node = GoalSubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()