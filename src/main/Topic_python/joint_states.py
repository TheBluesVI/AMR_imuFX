#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class EncoderJointStatePublisher(Node):
    def __init__(self, motor_left, motor_right):
        super().__init__('encoder_joint_state_node')

        self.motor_left = motor_left
        self.motor_right = motor_right

        # ============================================================
        # Encoder / wheel config
        # ============================================================
        self.ticks_per_rev = 10000.0
        self.gear_ratio = 0.2          # wheel_rev = motor_rev * gear_ratio
        self.read_timeout = 0.03

        # lọc mẫu lỗi / reset bất thường
        self.max_tick_jump = 200000

        # publish nhanh hơn 10 Hz để TF bánh mượt hơn
        self.publish_period = 0.02     # 50 Hz

        # log throttle
        self.warn_interval = 1.0
        self.last_warn_time = 0.0

        # ============================================================
        # Integrated wheel state
        # ============================================================
        self.left_angle = 0.0
        self.right_angle = 0.0
        self.left_velocity = 0.0
        self.right_velocity = 0.0

        # ============================================================
        # Init encoder ticks
        # ============================================================
        try:
            self.prev_left_ticks = self.motor_left.get_actual_position(timeout=self.read_timeout)
            self.prev_right_ticks = self.motor_right.get_actual_position(timeout=self.read_timeout)
            self.get_logger().info(
                f"Encoder init: left={self.prev_left_ticks}, right={self.prev_right_ticks}"
            )
        except Exception as e:
            self.get_logger().error(f"Loi doc encoder ban dau: {e}")
            self.prev_left_ticks = 0
            self.prev_right_ticks = 0

        self.last_time = self.get_clock().now().nanoseconds / 1e9

        # ============================================================
        # Publisher
        # ============================================================
        self.pub_joint = self.create_publisher(JointState, 'joint_states', 20)

        # ============================================================
        # Timer
        # ============================================================
        self.timer = self.create_timer(self.publish_period, self.publish_joint_state)

    # ============================================================
    # Utils
    # ============================================================
    def _warn_throttled(self, text: str):
        now = time.time()
        if now - self.last_warn_time >= self.warn_interval:
            self.get_logger().warn(text)
            self.last_warn_time = now

    def _read_encoder_ticks(self):
        try:
            left = self.motor_left.get_actual_position(timeout=self.read_timeout)
            right = self.motor_right.get_actual_position(timeout=self.read_timeout)
            return left, right
        except Exception as e:
            self._warn_throttled(f"Loi doc encoder: {e}")
            return self.prev_left_ticks, self.prev_right_ticks

    def _ticks_to_wheel_angle(self, delta_ticks: float) -> float:
        return (2.0 * math.pi * delta_ticks / self.ticks_per_rev) * self.gear_ratio

    # ============================================================
    # Main publish loop
    # ============================================================
    def publish_joint_state(self):
        current_left_ticks, current_right_ticks = self._read_encoder_ticks()

        now_msg = self.get_clock().now()
        now = now_msg.nanoseconds / 1e9
        dt = now - self.last_time

        if dt <= 1e-4:
            return

        self.last_time = now

        # ------------------------------------------------------------
        # Tick delta
        # ------------------------------------------------------------
        delta_left_ticks = current_left_ticks - self.prev_left_ticks
        delta_right_ticks = current_right_ticks - self.prev_right_ticks

        # bỏ mẫu lỗi lớn bất thường
        if abs(delta_left_ticks) > self.max_tick_jump or abs(delta_right_ticks) > self.max_tick_jump:
            self._warn_throttled(
                f"Bo qua mau encoder bat thuong: dL={delta_left_ticks}, dR={delta_right_ticks}"
            )
            self.prev_left_ticks = current_left_ticks
            self.prev_right_ticks = current_right_ticks
            return

        # ------------------------------------------------------------
        # Convention chiều quay
        # Giữ quy ước hiện tại: bánh trái đảo dấu để forward cùng chiều robot
        # ------------------------------------------------------------
        delta_left_ticks = -delta_left_ticks

        # ------------------------------------------------------------
        # Convert to wheel angle delta (rad)
        # ------------------------------------------------------------
        delta_left_angle = self._ticks_to_wheel_angle(delta_left_ticks)
        delta_right_angle = self._ticks_to_wheel_angle(delta_right_ticks)

        # ------------------------------------------------------------
        # Integrate angle continuously
        # ------------------------------------------------------------
        self.left_angle += delta_left_angle
        self.right_angle += delta_right_angle

        # ------------------------------------------------------------
        # Velocity
        # ------------------------------------------------------------
        self.left_velocity = delta_left_angle / dt
        self.right_velocity = delta_right_angle / dt

        # ------------------------------------------------------------
        # Save tick state
        # ------------------------------------------------------------
        self.prev_left_ticks = current_left_ticks
        self.prev_right_ticks = current_right_ticks

        # ------------------------------------------------------------
        # Publish JointState
        # ------------------------------------------------------------
        msg = JointState()
        msg.header.stamp = now_msg.to_msg()
        msg.name = ['wheel_left_joint', 'wheel_right_joint']
        msg.position = [self.left_angle, self.right_angle]
        msg.velocity = [self.left_velocity, self.right_velocity]
        msg.effort = []

        self.pub_joint.publish(msg)


def main(args=None):
    from Library.ezi_servo_controller import EziServoController

    rclpy.init(args=args)

    motor_left = None
    motor_right = None
    node = None

    try:
        motor_left = EziServoController("192.168.10.7", 2001)
        motor_right = EziServoController("192.168.10.2", 2002)

        node = EncoderJointStatePublisher(motor_left, motor_right)

        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.get_logger().info("Dung node bang Ctrl+C")

    except Exception as e:
        print(f"Loi ket noi EziServo: {e}")

    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass

        if motor_left is not None:
            try:
                motor_left.close()
            except Exception:
                pass

        if motor_right is not None:
            try:
                motor_right.close()
            except Exception:
                pass

        try:
            rclpy.shutdown()
        except Exception:
            pass

        print("Node encoder_joint_state_node da tat an toan.")


if __name__ == '__main__':
    main()