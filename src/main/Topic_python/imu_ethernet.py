import socket
import json
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf_transformations import quaternion_from_euler


class ImuEthernetPublisher(Node):
    def __init__(self, host='192.168.10.177', port=23):
        super().__init__('imu_ethernet_publisher')

        self.host = host
        self.port = int(port)

        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.command_sub = self.create_subscription(
            String,
            'imu_command',
            self.command_callback,
            10
        )

        self.buffer = ""
        self.send_queue = []
        self.last_imu_msg = None
        self.resume_timer = None
        self.reading_enabled = True
        self.connected = False

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

        try:
            self.sock.connect((self.host, self.port))
            self.sock.settimeout(0.02)
            self.sock.sendall(b'\n')
            self.connected = True
            self.get_logger().info(f"Connected to IMU server at {self.host}:{self.port}")
        except Exception as e:
            self.get_logger().error(f"Cannot connect to IMU server: {e}")
            raise

        self.read_timer = self.create_timer(0.02, self.read_imu)
        self.send_timer = self.create_timer(0.02, self.send_commands)

    def _wrap_to_pi(self, a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def command_callback(self, msg: String):
        data = msg.data.lower().strip()

        if data == "t":
            self.get_logger().info("Stopping IMU reading for calibration...")
            self.reading_enabled = False
            self.buffer = ""
            self.send_queue.append(b"t\n")
            self.get_logger().info("Queued command: t")
            self.get_logger().info("Calibrating... wait 3 seconds...")

            if self.resume_timer is not None:
                self.resume_timer.cancel()
                self.resume_timer = None

            self.resume_timer = self.create_timer(3.0, self.resume_imu_read)

    def resume_imu_read(self):
        self.get_logger().info("Resuming IMU reading...")

        if self.resume_timer is not None:
            self.resume_timer.cancel()
            self.resume_timer = None

        self.buffer = ""

        try:
            if self.connected:
                self.sock.sendall(b'\n')
                self.get_logger().info("Triggered IMU to start streaming again")
        except Exception as e:
            self.get_logger().error(f"Failed to trigger IMU: {e}")
            return

        self.reading_enabled = True

    def send_commands(self):
        if not self.send_queue:
            return

        cmd = self.send_queue.pop(0)
        try:
            if not self.connected:
                self.get_logger().warn("IMU socket is not connected")
                return

            self.sock.sendall(cmd)
            self.get_logger().info(f"Sent command: {cmd.decode(errors='ignore').strip()}")
        except Exception as e:
            self.get_logger().error(f"Failed to send command: {e}")

    def read_imu(self):
        if not self.reading_enabled:
            return

        if not self.connected:
            return

        try:
            data = self.sock.recv(1024)
            if not data:
                self.connected = False
                self.get_logger().warn("IMU socket closed by peer")
                return

            self.buffer += data.decode('utf-8', errors='ignore')

        except socket.timeout:
            return
        except Exception as e:
            self.get_logger().error(f"Loi nhan du lieu tu IMU: {e}")
            return

        processed = 0
        max_frames_per_cycle = 10

        while processed < max_frames_per_cycle:
            start_idx = self.buffer.find('{')
            if start_idx == -1:
                self.buffer = ""
                return

            end_idx = self.buffer.find('}', start_idx)
            if end_idx == -1:
                self.buffer = self.buffer[start_idx:]
                if len(self.buffer) > 2000:
                    self.get_logger().warn("Buffer overflow, clearing")
                    self.buffer = ""
                return

            json_str = self.buffer[start_idx:end_idx + 1]
            self.buffer = self.buffer[end_idx + 1:]

            try:
                data_json = json.loads(json_str)
            except json.JSONDecodeError:
                continue

            self.process_imu_data(data_json)
            processed += 1

    def process_imu_data(self, data_json):
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'

        # theta là yaw (rad) do IMU tính ra
        theta = float(data_json.get("theta", 0.0))
        theta = self._wrap_to_pi(theta)

        # Đổi yaw -> quaternion chuẩn ROS
        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, theta)
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw

        imu_msg.angular_velocity.x = float(data_json.get("angular_vel[x]", 0.0))
        imu_msg.angular_velocity.y = float(data_json.get("angular_vel[y]", 0.0))
        imu_msg.angular_velocity.z = float(data_json.get("angular_vel[z]", 0.0))

        imu_msg.linear_acceleration.x = float(data_json.get("linear_acc[x]", 0.0))
        imu_msg.linear_acceleration.y = float(data_json.get("linear_acc[y]", 0.0))
        imu_msg.linear_acceleration.z = float(data_json.get("linear_acc[z]", 0.0))

        imu_msg.orientation_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.02
        ]
        imu_msg.angular_velocity_covariance = [
            0.02, 0.0, 0.0,
            0.0, 0.02, 0.0,
            0.0, 0.0, 0.02
        ]
        imu_msg.linear_acceleration_covariance = [
            0.10, 0.0, 0.0,
            0.0, 0.10, 0.0,
            0.0, 0.0, 0.10
        ]

        self.last_imu_msg = imu_msg
        self.imu_pub.publish(imu_msg)

    def destroy_node(self):
        try:
            self.connected = False
            self.reading_enabled = False

            if self.resume_timer is not None:
                self.resume_timer.cancel()
                self.resume_timer = None

            if hasattr(self, 'read_timer') and self.read_timer is not None:
                self.read_timer.cancel()

            if hasattr(self, 'send_timer') and self.send_timer is not None:
                self.send_timer.cancel()

            self.sock.close()
        except Exception:
            pass

        super().destroy_node()


def main():
    rclpy.init()
    imu_node = None

    try:
        imu_node = ImuEthernetPublisher('192.168.10.177', 23)
        rclpy.spin(imu_node)

    except KeyboardInterrupt:
        print("\nDung chuong trinh")

    finally:
        try:
            if imu_node is not None:
                imu_node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

