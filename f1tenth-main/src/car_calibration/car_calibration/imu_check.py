#!/usr/bin/env python3
"""IMU 校正檢查：量測靜止 bias / 重力軸，或即時觀察旋轉方向。

這台車的 vesc_driver 沒有換單位：/sensors/imu/raw 的加速度是 g、角速度是 deg/s。
預設 --units auto 用重力大小自動判斷，統計前一律換成 SI（m/s^2、rad/s）。

用法：
  靜止量測（車子放平、完全不動）：
    ros2 run car_calibration imu_check static --seconds 10
    （結果自動存到 ~/Desktop/20261119_car/calibration/imu_bias.yaml）
  旋轉方向檢查（原地逆時針轉車）：
    ros2 run car_calibration imu_check rotate
GUI「⑥ 校正」分頁有同樣的功能。
"""
import argparse
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .core import detect_units, imu_stats, to_si, write_bias_yaml
from .paths import calib_dir

MARK = {'ok': '✔', 'warn': '⚠', 'bad': '✘'}


class ImuCheck(Node):
    def __init__(self, args):
        super().__init__('imu_check')
        self.args = args
        self.units = None if args.units == 'auto' else args.units
        self.samples = []
        self.start = None
        self.done = False
        self.create_subscription(Imu, args.topic, self.cb, qos_profile_sensor_data)
        if args.mode == 'static':
            self.get_logger().info(f'靜止量測 {args.seconds:.0f} 秒，請勿碰車...')
        else:
            self.get_logger().info('請原地「逆時針」（從上往下看）轉動車子，Ctrl+C 結束')

    def cb(self, msg):
        a = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        w = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        if self.units is None:
            self.units = detect_units(*a)
            self.get_logger().info(
                '偵測到單位：' + ('VESC 原始 (g, deg/s)，將自動換算成 SI' if self.units == 'vesc'
                                 else 'SI (m/s^2, rad/s)'))
        a, w = to_si(self.units, a, w)
        if self.args.mode == 'rotate':
            print(f'\rgyro x={w[0]:+.3f}  y={w[1]:+.3f}  z={w[2]:+.3f} rad/s   ', end='', flush=True)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            self.start = now
        self.samples.append((*a, *w))
        if now - self.start >= self.args.seconds:
            self.report()
            self.done = True

    def report(self):
        s = imu_stats(self.samples)
        print(f'\n樣本數 {s["n"]}（約 {s["n"] / self.args.seconds:.1f} Hz），以下皆為 SI 單位')
        for name, m, sd in zip(['acc_x', 'acc_y', 'acc_z', 'gyr_x', 'gyr_y', 'gyr_z'], s['mean'], s['std']):
            print(f'  {name}: mean={m:+.5f}  std={sd:.5f}')
        print()
        for lvl, text in s['checks']:
            print(f'  {MARK[lvl]} {text}')
        if self.args.save:
            path = os.path.expanduser(self.args.save)
            write_bias_yaml(path, self.units, s)
            print(f'\n已存到 {path}')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=['static', 'rotate'])
    p.add_argument('--topic', default='/sensors/imu/raw')
    p.add_argument('--units', choices=['auto', 'vesc', 'si'], default='auto')
    p.add_argument('--seconds', type=float, default=10.0)
    p.add_argument('--save', default=None, help='預設 <calibration>/imu_bias.yaml；給空字串不存檔')
    args, _ = p.parse_known_args()
    if args.save is None:
        args.save = os.path.join(calib_dir(), 'imu_bias.yaml')

    rclpy.init()
    node = ImuCheck(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as e:
        print(f'\n✘ {e}')
    finally:
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
