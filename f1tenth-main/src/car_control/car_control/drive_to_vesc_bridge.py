#!/usr/bin/env python3
import signal

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float64


class DriveToVescBridge(Node):
    def __init__(self):
        super().__init__('drive_to_vesc_bridge')

        # ===== 舵機校正參數 =====
        self.servo_left = 0.15
        self.servo_center = 0.50
        try:  # 轉向中位：GUI「② 搖控」拉桿寫入的 calibration/servo_trim.yaml（啟動時讀一次）
            from car_calibration import servo_trim
            self.servo_center = servo_trim.load_center(self.servo_center)
        except ImportError:
            pass
        self.servo_right = 0.85

        # 要和 Pure Pursuit 裡的 max_steering 一致
        self.max_steering = 0.42

        # 如果發現左右相反，改成 True
        self.invert_steering = False

        # ===== 速度轉換參數 =====
        # /drive.speed 是 simulator 中的速度命令
        # /commands/motor/speed 對 VESC driver 通常是 ERPM
        self.speed_to_erpm_gain = 4532.8   
        self.max_erpm = 12000.0           

        # 如果馬達方向相反，改成 -1.0
        self.speed_direction = 1.0

        self.servo_pub = self.create_publisher(
            Float64,
            '/commands/servo/position',
            10
        )

        self.motor_pub = self.create_publisher(
            Float64,
            '/commands/motor/speed',
            10
        )

        self.create_subscription(
            AckermannDriveStamped,
            '/drive',
            self.drive_callback,
            10
        )

        # ===== 看門狗：太久沒收到 /drive 就主動停車 =====
        self.drive_timeout = 0.2      # 秒
        self.stop_repeat = 20         # 逾時後連續送幾次停車（20Hz -> 約 1 秒）
        self.last_drive_time = None
        self.stop_sent = 0
        self.create_timer(0.05, self.watchdog)

        self.get_logger().info(f'drive_to_vesc_bridge started（轉向中位 {self.servo_center:.3f}）')

    def publish_stop(self):
        # 速度模式下 ERPM=0 會讓 VESC 主動把馬達維持在 0 轉（剎車），不是滑行
        self.servo_pub.publish(Float64(data=self.servo_center))
        self.motor_pub.publish(Float64(data=0.0))

    def watchdog(self):
        if self.last_drive_time is None:
            return
        dt = (self.get_clock().now() - self.last_drive_time).nanoseconds * 1e-9
        if dt < self.drive_timeout:
            return
        # 逾時後只送一段時間，避免一直佔住 /commands 而影響搖桿
        if self.stop_sent < self.stop_repeat:
            if self.stop_sent == 0:
                self.get_logger().warn(f'/drive 超過 {self.drive_timeout}s 沒有指令，停車')
            self.publish_stop()
            self.stop_sent += 1

    def steering_to_servo(self, steering):
        if self.invert_steering:
            steering = -steering

        # 限制 steering 在可用範圍內
        steering = max(-self.max_steering, min(self.max_steering, steering))

        if steering >= 0:
            ratio = steering / self.max_steering
            servo = self.servo_center + ratio * (self.servo_right - self.servo_center)
        else:
            ratio = steering / self.max_steering
            servo = self.servo_center + ratio * (self.servo_center - self.servo_left)

        servo = max(self.servo_left, min(self.servo_right, servo))
        return servo

    def speed_to_erpm(self, speed):
        erpm = self.speed_direction * speed * self.speed_to_erpm_gain
        erpm = max(-self.max_erpm, min(self.max_erpm, erpm))
        return erpm

    def drive_callback(self, msg):
        self.last_drive_time = self.get_clock().now()
        self.stop_sent = 0
        steering = msg.drive.steering_angle
        speed = msg.drive.speed

        servo_cmd = self.steering_to_servo(steering)
        erpm_cmd = self.speed_to_erpm(speed)

        servo_msg = Float64()
        servo_msg.data = servo_cmd
        self.servo_pub.publish(servo_msg)

        motor_msg = Float64()
        motor_msg.data = erpm_cmd
        self.motor_pub.publish(motor_msg)

        self.get_logger().info(
            f'/drive: speed={speed:.2f}, steering={steering:.3f} '
            f'-> servo={servo_cmd:.3f}, erpm={erpm_cmd:.1f}',
            throttle_duration_sec=0.5
        )


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # 自己處理 Ctrl+C / kill，確保關閉前還能送出停車指令
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)  # kill 也走同一條停車流程
    node = DriveToVescBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.publish_stop()
        node.get_logger().info('關閉前已送出停車指令')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
