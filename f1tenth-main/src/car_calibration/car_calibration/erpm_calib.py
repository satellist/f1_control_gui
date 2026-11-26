#!/usr/bin/env python3
"""輪速計 ERPM <-> m/s 校正。

量一段直線距離（例如 5.00 m），用遙控慢慢開過去：
  ros2 run car_calibration erpm_calib --distance 5.0 --direction forward
  ros2 run car_calibration erpm_calib --distance 5.0 --direction backward
  按 Enter 開始記錄 -> 開車 -> 停穩後再按 Enter 結束。可連續跑多次，Ctrl+C 結束。
前進、後退各跑 3 次以上。每次結果附加到 <calibration>/erpm_runs.csv，結束時印出總結。
GUI「⑥ 校正」分頁有同樣的功能（還能直接把結果寫進設定檔）。

原理：速度 v = ERPM / gain，距離 d = ∫v dt = ∫ERPM dt / gain  =>  gain = ∫ERPM dt / d
"""
import argparse
import os
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from vesc_msgs.msg import VescStateStamped

from .core import ErpmRecorder, append_run, make_run, odom_yaml_text, read_runs, summarize_runs
from .paths import calib_dir

MARK = {'ok': '✔', 'warn': '⚠', 'bad': '✘'}


class ErpmNode(Node):
    def __init__(self, topic, recorder):
        super().__init__('erpm_calib')
        self.rec = recorder
        self.create_subscription(VescStateStamped, topic, self.cb, 10)

    def cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.rec.add(t, msg.state.speed, msg.state.displacement)


def print_summary(runs):
    s = summarize_runs(runs)
    print('\n===== 總結（erpm_runs.csv 全部記錄）=====')
    for d, st in s['by_dir'].items():
        print(f'  {"前進" if d == "forward" else "後退"}: {st["n"]} 次，gain 平均 {st["mean"]:.1f}（std {st["std"]:.1f}）')
    for lvl, text in s['checks']:
        print(f'  {MARK[lvl]} {text}')
    if s['gain'] and s['forward_sign']:
        sign = s['forward_sign']
        print(f'\n  建議 gain = {s["gain"]:.1f}，前進時 ERPM 為{"正" if sign > 0 else "負"}')
        print(f'  drive_to_vesc_bridge.py：speed_to_erpm_gain = {s["gain"]:.1f}，speed_direction = {float(sign):.1f}')
        print('  vesc_to_odom 參數檔：')
        print('    ' + odom_yaml_text(s['gain'], sign).replace('\n', '\n    '))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--distance', type=float, required=True, help='實際量到的距離 (m)，正值')
    p.add_argument('--direction', choices=['forward', 'backward'], default='forward')
    p.add_argument('--topic', default='/sensors/core')
    args, _ = p.parse_known_args()
    if args.distance <= 0:
        p.error('--distance 要是正值')
    log_path = os.path.join(calib_dir(), 'erpm_runs.csv')
    print(f'方向：{"前進" if args.direction == "forward" else "後退"}，距離 {args.distance:.2f} m')
    print(f'每次結果會記錄到 {log_path}')

    rec = ErpmRecorder()
    rclpy.init()
    node = ErpmNode(args.topic, rec)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    try:
        while True:
            input('\n車子停在起點，按 Enter 開始記錄...')
            rec.start()
            input('記錄中，開到終點停穩後按 Enter...')
            try:
                run, warns = make_run(rec.stop(), args.distance, args.direction)
            except ValueError as e:
                print(f'  ✘ {e}')
                continue
            append_run(log_path, run)
            print(f'  ∫ERPM dt = {run["erpm_integral"]}，|gain| = {run["gain_abs"]}，'
                  f'tachometer {run["tacho_counts"]} counts，{run["duration_s"]} 秒')
            for w in warns:
                print(f'  ⚠ {w}')
    except (KeyboardInterrupt, EOFError, ExternalShutdownException):
        pass
    finally:
        runs = read_runs(log_path)
        if runs:
            print_summary(runs)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
