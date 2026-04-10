#!/usr/bin/env python3
import time
import math
import rclpy
import threading
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.time import Time

from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import TransformStamped, Twist
from geometry_msgs.msg import Quaternion
from tf_transformations import quaternion_from_euler, euler_from_quaternion
from tf2_ros import TransformBroadcaster

from Library.ezi_servo_controller import EziServoController
from Topic_python.joint_states import EncoderJointStatePublisher
from Topic_python.imu_ethernet import ImuEthernetPublisher


class LocalizationController(Node):
    def __init__(self, motor_left, motor_right):
        super().__init__('localization_controller')

        self.motor_left = motor_left
        self.motor_right = motor_right

        self.ctrl_group = ReentrantCallbackGroup()
        self.imu_group = ReentrantCallbackGroup()
        self.odom_group = ReentrantCallbackGroup()

        # ============================================================
        # Robot geometry
        # ============================================================
        self.radius = 0.075
        self.wheel_distance = 0.5

        # ============================================================
        # Safety / limits
        # ============================================================
        self.max_linear_speed = 4.0
        self.max_angular_speed = 4.5
        self.max_wheel_rpm = 3000.0

        # ============================================================
        # Odom state
        # ============================================================
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.last_linear_vel = 0.0
        self.last_angular_vel = 0.0

        # ============================================================
        # IMU state
        # ============================================================
        self.imu_yaw = 0.0
        self.imu_angular_z = 0.0
        self.imu_ready = False

        # ============================================================
        # IMU debug / monitor
        # ============================================================
        self.imu_debug_enable = True
        self.imu_log_period = 1.0
        self.last_imu_log_time = time.time()
        self.imu_sample_count = 0
        self.imu_yaw_min = None
        self.imu_yaw_max = None
        self.imu_gyro_z_sum = 0.0
        self.imu_last_yaw = 0.0

        # ============================================================
        # cmd_vel state
        # ============================================================
        self.prev_v = 0.0
        self.prev_w = 0.0
        self.cmd_threshold = 0.001
        self.target_v = 0.0
        self.target_w = 0.0

        # ============================================================
        # Locks
        # ============================================================
        self.motor_lock = threading.Lock()
        self.lock = threading.Lock()

        # ============================================================
        # Motor command state
        # ============================================================
        self.cmd_rpm_left = 0.0
        self.cmd_rpm_right = 0.0

        self.active_dir_left = 0
        self.active_dir_right = 1
        self.pending_dir_left = 0
        self.pending_dir_right = 1

        self.dir_change_in_progress = False
        self.wait_stop_start_time = None

        self.actual_rpm_left = 0.0
        self.actual_rpm_right = 0.0

        # Tăng chậm, giảm nhanh
        self.max_rpm_step_up = 5.0
        self.max_rpm_step_down = 40.0

        self.zero_rpm_threshold = 3.0
        self.stop_settle_time = 0.08
        self.command_gap = 0.005
        self.control_period = 0.02
        self.last_status_time = 0.0

        self.ACCEL_TIME_MS = 250

        # ============================================================
        # START / LOW SPEED HANDLING
        # ============================================================
        self.min_keep_rpm = 8.0
        self.min_start_rpm_left = 18.0
        self.min_start_rpm_right = 18.0
        self.start_detect_rpm = 0.2
        self.start_timeout = 1.2

        # debug
        self.debug_low_speed = True

        # ============================================================
        # Encoder state
        # ============================================================
        self.last_encoder = None
        self.last_time = None

        # ============================================================
        # Publishers / TF
        # ============================================================
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # ============================================================
        # Subscribers
        # ============================================================
        self.create_subscription(
            Twist, 'cmd_vel', self.cmd_callback, 10,
            callback_group=self.ctrl_group
        )

        self.create_subscription(
            JointState, 'joint_states', self.encoder_callback, 20,
            callback_group=self.odom_group
        )

        self.create_subscription(
            Imu, 'imu', self.imu_callback, 20,
            callback_group=self.imu_group
        )

        # ============================================================
        # Timers
        # ============================================================
        self.create_timer(
            self.control_period, self.control_loop,
            callback_group=self.ctrl_group
        )

    # ============================================================
    # UTILS
    # ============================================================
    def _wrap_to_pi(self, a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _clamp(self, value: float, min_v: float, max_v: float) -> float:
        return max(min(value, max_v), min_v)

    def _quat_from_yaw(self, yaw: float):
        q = quaternion_from_euler(0.0, 0.0, yaw)
        quat = Quaternion()
        quat.x = q[0]
        quat.y = q[1]
        quat.z = q[2]
        quat.w = q[3]
        return quat

    def _deadband_rpm(self, rpm: float) -> float:
        if rpm <= 0.0:
            return 0.0
        if rpm < self.min_keep_rpm:
            return 0.0
        return rpm

    def _apply_start_deadband(self, rpm: float, min_start_rpm: float) -> float:
        rpm = self._deadband_rpm(rpm)
        if rpm <= 0.0:
            return 0.0
        if rpm < min_start_rpm:
            return min_start_rpm
        return rpm

    def _imu_debug_update(self, yaw: float, gyro_z: float):
        if not self.imu_debug_enable:
            return

        self.imu_sample_count += 1
        self.imu_gyro_z_sum += gyro_z
        self.imu_last_yaw = yaw

        if self.imu_yaw_min is None or yaw < self.imu_yaw_min:
            self.imu_yaw_min = yaw

        if self.imu_yaw_max is None or yaw > self.imu_yaw_max:
            self.imu_yaw_max = yaw

        now = time.time()
        if now - self.last_imu_log_time < self.imu_log_period:
            return

        yaw_span = 0.0
        if self.imu_yaw_min is not None and self.imu_yaw_max is not None:
            yaw_span = self.imu_yaw_max - self.imu_yaw_min

        gyro_mean = 0.0
        if self.imu_sample_count > 0:
            gyro_mean = self.imu_gyro_z_sum / self.imu_sample_count

        self.get_logger().info(
            f"yaw={yaw:+.4f} rad ({math.degrees(yaw):+.2f} deg), "
            # f"yaw_min={self.imu_yaw_min:+.4f}, "
            # f"yaw_max={self.imu_yaw_max:+.4f}, "
            # f"yaw_span={yaw_span:+.5f} rad ({math.degrees(yaw_span):.3f} deg), "
            # f"gyro_z_mean={gyro_mean:+.5f} rad/s, "
            # f"gyro_z_now={gyro_z:+.5f} rad/s"
        )

        self.last_imu_log_time = now
        self.imu_sample_count = 0
        self.imu_yaw_min = yaw
        self.imu_yaw_max = yaw
        self.imu_gyro_z_sum = 0.0

    # ============================================================
    # CMD_VEL
    # ============================================================
    def cmd_callback(self, msg: Twist):
        v = self._clamp(msg.linear.x, -self.max_linear_speed, self.max_linear_speed)
        w = self._clamp(msg.angular.z, -self.max_angular_speed, self.max_angular_speed)

        if abs(v - self.prev_v) < self.cmd_threshold and abs(w - self.prev_w) < self.cmd_threshold:
            return

        self.prev_v = v
        self.prev_w = w

        with self.motor_lock:
            self.target_v = v
            self.target_w = w

    # ============================================================
    # MOTOR STATUS
    # ============================================================
    def read_motor_status(self):
        try:
            rpm_left = self.motor_left.get_actual_velocity_rpm(timeout=0.05)
            rpm_right = self.motor_right.get_actual_velocity_rpm(timeout=0.05)

            self.actual_rpm_left = rpm_left
            self.actual_rpm_right = rpm_right
        except Exception as e:
            self.get_logger().warn(f"Motor status error: {e}")

    # ============================================================
    # KINEMATICS
    # ============================================================
    def _vw_to_wheel_cmd(self, v: float, w: float):
        v_left = v - (w * self.wheel_distance / 2.0)
        v_right = v + (w * self.wheel_distance / 2.0)

        rpm_left = (v_left / (2 * math.pi * self.radius)) * 60.0
        rpm_right = (v_right / (2 * math.pi * self.radius)) * 60.0

        rpm_left = self._clamp(rpm_left, -self.max_wheel_rpm, self.max_wheel_rpm)
        rpm_right = self._clamp(rpm_right, -self.max_wheel_rpm, self.max_wheel_rpm)

        dir_left = 0 if rpm_left > 0 else 1
        dir_right = 1 if rpm_right > 0 else 0

        rpm_left_abs = abs(rpm_left)
        rpm_right_abs = abs(rpm_right)

        rpm_left_abs = self._deadband_rpm(rpm_left_abs)
        rpm_right_abs = self._deadband_rpm(rpm_right_abs)

        return rpm_left_abs, rpm_right_abs, dir_left, dir_right

    def _ramp(self, current: float, target: float) -> float:
        if current < target:
            return min(current + self.max_rpm_step_up, target)
        if current > target:
            return max(current - self.max_rpm_step_down, target)
        return current

    def _send_velocity_ex(self, motor, rpm: float, direction: int):
        return motor.move_velocity_ex_rpm(
            rpm=rpm,
            direction=direction,
            accel_decel_time_ms=self.ACCEL_TIME_MS,
            timeout=0.08,
        )

    def _both_wheels_stopped(self) -> bool:
        actual_rpm_left = abs(self.motor_left.get_actual_velocity_rpm(timeout=0.08))
        actual_rpm_right = abs(self.motor_right.get_actual_velocity_rpm(timeout=0.08))

        return (
            actual_rpm_left < self.zero_rpm_threshold and
            actual_rpm_right < self.zero_rpm_threshold
        )

    def _wait_wheels_started(self, target_rpm_left: float, target_rpm_right: float, timeout: float = None) -> bool:
        if timeout is None:
            timeout = self.start_timeout

        t0 = time.time()
        last_l = 0.0
        last_r = 0.0

        left_required = target_rpm_left >= self.min_keep_rpm
        right_required = target_rpm_right >= self.min_keep_rpm

        while time.time() - t0 < timeout:
            try:
                last_l = abs(self.motor_left.get_actual_velocity_rpm(timeout=0.05))
                last_r = abs(self.motor_right.get_actual_velocity_rpm(timeout=0.05))

                left_ok = (not left_required) or (last_l > self.start_detect_rpm)
                right_ok = (not right_required) or (last_r > self.start_detect_rpm)

                if left_ok and right_ok:
                    return True
            except Exception:
                pass

            time.sleep(0.02)

        self.get_logger().warn(
            f"Start timeout: actualL={last_l:.2f}, actualR={last_r:.2f}, "
            f"targetL={target_rpm_left:.2f}, targetR={target_rpm_right:.2f}"
        )
        return False

    def _stop_both_and_reset(self):
        try:
            self.motor_left.stop(timeout=0.08)
        except Exception:
            pass

        time.sleep(self.command_gap)

        try:
            self.motor_right.stop(timeout=0.08)
        except Exception:
            pass

        self.cmd_rpm_left = 0.0
        self.cmd_rpm_right = 0.0
        self.dir_change_in_progress = False
        self.wait_stop_start_time = None

    # ============================================================
    # CONTROL LOOP
    # ============================================================
    def control_loop(self):
        now = time.time()

        if now - self.last_status_time > 0.1:
            self.read_motor_status()
            self.last_status_time = now

        with self.motor_lock:
            target_rpm_left, target_rpm_right, target_dir_left, target_dir_right = \
                self._vw_to_wheel_cmd(self.target_v, self.target_w)

            need_dir_change = (
                (target_rpm_left > 0.0 and target_dir_left != self.active_dir_left) or
                (target_rpm_right > 0.0 and target_dir_right != self.active_dir_right)
            )

            if need_dir_change:
                self.pending_dir_left = target_dir_left
                self.pending_dir_right = target_dir_right
                self.dir_change_in_progress = True

            if self.dir_change_in_progress:
                if self.cmd_rpm_left > 0.0 or self.cmd_rpm_right > 0.0:
                    self.cmd_rpm_left = self._ramp(self.cmd_rpm_left, 0.0)
                    self.cmd_rpm_right = self._ramp(self.cmd_rpm_right, 0.0)

                    ok_left = self.motor_left.velocity_override_rpm(self.cmd_rpm_left, timeout=0.08)
                    time.sleep(self.command_gap)
                    ok_right = self.motor_right.velocity_override_rpm(self.cmd_rpm_right, timeout=0.08)

                    if not (ok_left and ok_right):
                        self.get_logger().warn("Failed to ramp both wheels to zero -> stopping both")
                        self._stop_both_and_reset()
                    return

                if not self._both_wheels_stopped():
                    return

                now = time.time()
                if self.wait_stop_start_time is None:
                    self.wait_stop_start_time = now
                    return

                if now - self.wait_stop_start_time < self.stop_settle_time:
                    return

                left_ok = True
                right_ok = True

                start_rpm_left = self._apply_start_deadband(target_rpm_left, self.min_start_rpm_left)
                start_rpm_right = self._apply_start_deadband(target_rpm_right, self.min_start_rpm_right)

                if self.debug_low_speed:
                    self.get_logger().info(
                        f"[DIR CHANGE START] targetL={target_rpm_left:.2f}->{start_rpm_left:.2f}, "
                        f"targetR={target_rpm_right:.2f}->{start_rpm_right:.2f}"
                    )

                if start_rpm_left > 0.0:
                    left_ok = self.motor_left.move_velocity_ex_rpm(
                        rpm=start_rpm_left,
                        direction=self.pending_dir_left,
                        accel_decel_time_ms=self.ACCEL_TIME_MS,
                        timeout=0.08,
                    )
                    time.sleep(self.command_gap)

                if start_rpm_right > 0.0:
                    right_ok = self.motor_right.move_velocity_ex_rpm(
                        rpm=start_rpm_right,
                        direction=self.pending_dir_right,
                        accel_decel_time_ms=self.ACCEL_TIME_MS,
                        timeout=0.08,
                    )
                    time.sleep(self.command_gap)

                if not (left_ok and right_ok):
                    self.get_logger().warn("Direction change failed on one wheel -> stopping both")
                    self._stop_both_and_reset()
                    return

                if not self._wait_wheels_started(start_rpm_left, start_rpm_right):
                    self.get_logger().warn("One wheel did not actually start after dir change -> stopping both")
                    self._stop_both_and_reset()
                    return

                self.cmd_rpm_left = start_rpm_left
                self.cmd_rpm_right = start_rpm_right

                self.active_dir_left = self.pending_dir_left
                self.active_dir_right = self.pending_dir_right
                self.dir_change_in_progress = False
                self.wait_stop_start_time = None
                return

            left_need_start = (self.cmd_rpm_left == 0.0 and target_rpm_left > 0.0)
            right_need_start = (self.cmd_rpm_right == 0.0 and target_rpm_right > 0.0)

            if left_need_start or right_need_start:
                left_ok = True
                right_ok = True

                start_rpm_left = self._apply_start_deadband(target_rpm_left, self.min_start_rpm_left)
                start_rpm_right = self._apply_start_deadband(target_rpm_right, self.min_start_rpm_right)

                if self.debug_low_speed:
                    self.get_logger().info(
                        f"[START] targetL={target_rpm_left:.2f}->{start_rpm_left:.2f}, "
                        f"targetR={target_rpm_right:.2f}->{start_rpm_right:.2f}, "
                        f"dirL={target_dir_left}, dirR={target_dir_right}"
                    )

                if left_need_start and start_rpm_left > 0.0:
                    left_ok = self.motor_left.move_velocity_ex_rpm(
                        rpm=start_rpm_left,
                        direction=target_dir_left,
                        accel_decel_time_ms=self.ACCEL_TIME_MS,
                        timeout=0.08,
                    )
                    time.sleep(self.command_gap)

                if right_need_start and start_rpm_right > 0.0:
                    right_ok = self.motor_right.move_velocity_ex_rpm(
                        rpm=start_rpm_right,
                        direction=target_dir_right,
                        accel_decel_time_ms=self.ACCEL_TIME_MS,
                        timeout=0.08,
                    )
                    time.sleep(self.command_gap)

                if not (left_ok and right_ok):
                    self.get_logger().warn("One wheel failed to start -> stopping both")
                    self._stop_both_and_reset()
                    return

                if not self._wait_wheels_started(start_rpm_left, start_rpm_right):
                    self.get_logger().warn("One wheel did not actually start -> stopping both")
                    self._stop_both_and_reset()
                    return

                if left_need_start and start_rpm_left > 0.0:
                    self.active_dir_left = target_dir_left
                    self.cmd_rpm_left = start_rpm_left

                if right_need_start and start_rpm_right > 0.0:
                    self.active_dir_right = target_dir_right
                    self.cmd_rpm_right = start_rpm_right

            self.cmd_rpm_left = self._ramp(self.cmd_rpm_left, target_rpm_left)
            self.cmd_rpm_right = self._ramp(self.cmd_rpm_right, target_rpm_right)

            ok_left = self.motor_left.velocity_override_rpm(self.cmd_rpm_left, timeout=0.08)
            time.sleep(self.command_gap)
            ok_right = self.motor_right.velocity_override_rpm(self.cmd_rpm_right, timeout=0.08)

            if not (ok_left and ok_right):
                self.get_logger().warn("Velocity override failed -> stopping both")
                self._stop_both_and_reset()
                return

    # ============================================================
    # IMU CALLBACK
    # ============================================================
    def imu_callback(self, msg: Imu):
        q = [
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ]

        roll, pitch, yaw = euler_from_quaternion(q)
        yaw = self._wrap_to_pi(yaw)
        gyro_z = msg.angular_velocity.z

        with self.lock:
            self.imu_yaw = yaw
            self.imu_angular_z = gyro_z
            self.imu_ready = True

        self._imu_debug_update(yaw, gyro_z)

    # ============================================================
    # ENCODER CALLBACK -> ODOM + TF
    # ============================================================
    def encoder_callback(self, msg: JointState):
        if len(msg.position) < 2:
            self.get_logger().warn("joint_states.position khong du 2 phan tu")
            return

        current_time = Time.from_msg(msg.header.stamp)

        if self.last_encoder is None:
            self.last_encoder = [msg.position[0], msg.position[1]]
            self.last_time = current_time
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 1e-6:
            return

        delta_left_angle = msg.position[0] - self.last_encoder[0]
        delta_right_angle = msg.position[1] - self.last_encoder[1]

        self.last_encoder = [msg.position[0], msg.position[1]]
        self.last_time = current_time

        # wheel travel
        d_left = delta_left_angle * self.radius
        d_right = delta_right_angle * self.radius

        # differential drive odom
        d_center = 0.5 * (d_left + d_right)
        delta_th = (d_right - d_left) / self.wheel_distance

        if abs(d_center) < 1e-5:
            d_center = 0.0

        v = d_center / dt
        w_enc = delta_th / dt

        with self.lock:
            # midpoint integration: chuẩn hơn cách dùng heading cuối
            th_mid = self.th + 0.5 * delta_th

            self.x += d_center * math.cos(th_mid)
            self.y += d_center * math.sin(th_mid)
            self.th = self._wrap_to_pi(self.th + delta_th)

            x_used = self.x
            y_used = self.y
            th_used = self.th

            # giữ gyro_z để xuất twist nếu có IMU
            if self.imu_ready:
                wz_used = self.imu_angular_z
            else:
                wz_used = w_enc

        quat = quaternion_from_euler(0.0, 0.0, th_used)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_footprint'
        tf_msg.transform.translation.x = x_used
        tf_msg.transform.translation.y = y_used
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = quat[0]
        tf_msg.transform.rotation.y = quat[1]
        tf_msg.transform.rotation.z = quat[2]
        tf_msg.transform.rotation.w = quat[3]
        self.tf_broadcaster.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'

        odom.pose.pose.position.x = x_used
        odom.pose.pose.position.y = y_used
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = quat[0]
        odom.pose.pose.orientation.y = quat[1]
        odom.pose.pose.orientation.z = quat[2]
        odom.pose.pose.orientation.w = quat[3]

        odom.twist.twist.linear.x = v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = wz_used

        odom.pose.covariance = [
            0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05
        ]

        odom.twist.covariance = [
            0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05
        ]

        self.odom_pub.publish(odom)

# ============================================================
# MAIN
# ============================================================
def main():
    rclpy.init()

    driver_io_lock = threading.Lock()

    motor_left = EziServoController("192.168.10.7", 2001)
    motor_right = EziServoController("192.168.10.2", 2002)

    motor_right.reset_alarm()
    motor_left.reset_alarm()

    motor_left.set_servo_enable(True)
    motor_right.set_servo_enable(True)

    motor_left.clear_position()
    motor_right.clear_position()

    controller = LocalizationController(motor_left, motor_right)
    encoder_node = EncoderJointStatePublisher(motor_left, motor_right)
    imu_node = ImuEthernetPublisher()

    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(controller)
    executor.add_node(encoder_node)
    executor.add_node(imu_node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            motor_left.stop()
        except Exception:
            pass

        try:
            motor_right.stop()
        except Exception:
            pass

        rclpy.shutdown()


if __name__ == "__main__":
    main()