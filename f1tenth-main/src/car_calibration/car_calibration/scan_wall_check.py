#!/usr/bin/env python3
"""LiDAR 外參檢查：車頭正對一面平直的牆，量雷達看到的牆角度與距離。

  ros2 run car_calibration scan_wall_check --fov 20
若車身確實垂直於牆，wall yaw 應接近 0 度；不為 0 時，直接把這個值（換成弧度）
填進 base_link->laser static TF 的 yaw 欄位即可（例：-1.2 度 -> -0.0209）。
距離 + base_link->laser 的 x 偏移 應等於用捲尺量到的 base_link 到牆距離。
GUI「⑥ 校正」分頁有同樣的功能（還能直接寫進 robot.launch.py）。
"""
import argparse
import math
import statistics

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .core import fit_wall


class ScanWallCheck(Node):
    def __init__(self, args):
        super().__init__('scan_wall_check')
        self.args = args
        self.yaws, self.dists = [], []
        self.done = False
        self.create_subscription(LaserScan, args.topic, self.cb, qos_profile_sensor_data)

    def cb(self, scan):
        res = fit_wall(scan.ranges, scan.angle_min, scan.angle_increment,
                       scan.range_min, scan.range_max, self.args.fov)
        if res is None:
            self.get_logger().warn('正前方點太少，靠近牆一點或加大 --fov', throttle_duration_sec=2.0)
            return
        self.yaws.append(res[0])
        self.dists.append(res[1])
        if len(self.yaws) >= self.args.frames:
            yaw = statistics.fmean(self.yaws)
            print(f'{len(self.yaws)} 幀平均：')
            print(f'  wall yaw = {yaw:+.2f} 度 (std {statistics.pstdev(self.yaws):.2f})'
                  f' -> TF yaw = {math.radians(yaw):+.4f} rad')
            print(f'  雷達到牆垂直距離 = {statistics.fmean(self.dists):.3f} m')
            self.done = True


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/scan')
    p.add_argument('--fov', type=float, default=20.0, help='取正前方幾度內的點')
    p.add_argument('--frames', type=int, default=50)
    args, _ = p.parse_known_args()
    rclpy.init()
    node = ScanWallCheck(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
