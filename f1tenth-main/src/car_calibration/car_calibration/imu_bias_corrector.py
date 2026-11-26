#!/usr/bin/env python3
"""取代 imu_relay.py：換單位 + 扣陀螺儀 bias + 補 frame_id，發布到 /imu/data_fixed。

  ros2 run car_calibration imu_bias_corrector
  （預設讀 ~/Desktop/20261119_car/calibration/imu_bias.yaml）

- 輸入 /sensors/imu/raw（這台車的 vesc_driver 輸出 g、deg/s）
- 輸出 /imu/data_fixed（m/s^2、rad/s，frame_id=imu），Cartographer launch 已經 remap 到這裡
- 注意：不要同時開 GUI 的 IMU（imu_relay.py），兩個節點會搶著發布同一個 topic
"""
import argparse
import os

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .core import DEG2RAD, G
from .paths import calib_dir


class ImuBiasCorrector(Node):
    def __init__(self, bias, units, in_topic, out_topic, frame_id):
        super().__init__('imu_bias_corrector')
        self.bx, self.by, self.bz = bias
        self.acc_scale = G if units == 'vesc' else 1.0
        self.gyr_scale = DEG2RAD if units == 'vesc' else 1.0
        self.frame_id = frame_id
        self.pub = self.create_publisher(Imu, out_topic, qos_profile_sensor_data)
        self.create_subscription(Imu, in_topic, self.cb, qos_profile_sensor_data)
        self.get_logger().info(
            f'{in_topic} -> {out_topic}, units={units}, '
            f'gyro bias = ({self.bx:+.5f}, {self.by:+.5f}, {self.bz:+.5f}) rad/s')

    def cb(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        a.x *= self.acc_scale
        a.y *= self.acc_scale
        a.z *= self.acc_scale
        w.x = w.x * self.gyr_scale - self.bx
        w.y = w.y * self.gyr_scale - self.by
        w.z = w.z * self.gyr_scale - self.bz
        msg.header.frame_id = self.frame_id
        # VESC 的 orientation 是它自己積分的，不可信；告訴下游「沒有 orientation」
        msg.orientation_covariance[0] = -1.0
        self.pub.publish(msg)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--bias', default=None, help='預設 <calibration>/imu_bias.yaml')
    p.add_argument('--units', choices=['from-yaml', 'vesc', 'si'], default='from-yaml')
    p.add_argument('--in-topic', default='/sensors/imu/raw')
    p.add_argument('--out-topic', default='/imu/data_fixed')
    p.add_argument('--frame-id', default='imu')
    args, ros_args = p.parse_known_args()

    if args.bias is None:
        args.bias = os.path.join(calib_dir(), 'imu_bias.yaml')
    with open(os.path.expanduser(args.bias)) as f:
        cfg = yaml.safe_load(f)
    units = cfg.get('units', 'si') if args.units == 'from-yaml' else args.units

    rclpy.init(args=ros_args)
    node = ImuBiasCorrector(cfg['gyro_bias'], units, args.in_topic, args.out_topic, args.frame_id)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
