"""模擬兩台車沿超車地圖的中心線移動，提供超車系統需要的輸入（不經過無線電）：
TF map->base_link（自車）、/odom、/v2v/opponent（JSON，格式同 v2v_bridge）、/v2v/peer_alive。
同時統計 /overtaking/target_path 的模式與原因、候選路徑、/overtaking/drive。由 run_sim.sh 呼叫。"""
import collections
import os
import json
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from vesc_msgs.msg import VescStateStamped

# 實車預設沒有 /odom，只有 VESC 的 /sensors/core；SPEED_SOURCE=odom 改發 /odom
USE_ODOM = os.environ.get('SPEED_SOURCE', 'core') == 'odom'
from overtaking_msgs.msg import CandidatePaths, RelativeState, TargetPath
from rclpy.node import Node
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

CL = sys.argv[1]
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 25
V_EGO, V_OPP, GAP0, S0 = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0, float(sys.argv[4]) if len(sys.argv) > 4 else 0.4, 1.2, 1.0
MODES = {0: 'STOP', 1: 'CRUISE', 2: 'FOLLOW', 3: 'PASS', 4: 'RETURN', 5: 'PACE'}

d = np.genfromtxt(CL, delimiter=',', names=True)
xs, ys, ss = d['x_m'], d['y_m'], d['s_m']
L = ss[-1] + math.hypot(xs[0] - xs[-1], ys[0] - ys[-1])


def at(s):
    s %= L
    i = int(np.searchsorted(ss, s, side='right') - 1)
    j = (i + 1) % len(xs)
    seg = (ss[j] if j else L) - ss[i]
    t = (s - ss[i]) / seg if seg > 0 else 0
    x = xs[i] + t * (xs[j] - xs[i])
    y = ys[i] + t * (ys[j] - ys[i])
    return x, y, math.atan2(ys[j] - ys[i], xs[j] - xs[i])


class Sim(Node):
    def __init__(self):
        super().__init__('sim_two_cars')
        self.tf = TransformBroadcaster(self)
        self.p_odom = self.create_publisher(Odometry, '/odom', 10)
        self.p_core = self.create_publisher(VescStateStamped, '/sensors/core', 10)
        self.p_opp = self.create_publisher(String, '/v2v/opponent', 10)
        self.p_alive = self.create_publisher(Bool, '/v2v/peer_alive', 10)
        self.create_subscription(TargetPath, '/overtaking/target_path', self.on_target, 1)
        self.create_subscription(CandidatePaths, '/overtaking/candidate_paths', self.on_cand, 1)
        self.t0 = time.monotonic()
        self.modes = collections.Counter()
        self.reasons = collections.Counter()
        self.ncand = 0
        self.valid = collections.Counter()
        self.rel = collections.Counter()
        self.drv = [0, 0]
        self.create_subscription(AckermannDriveStamped, '/overtaking/drive', self.on_drv, 10)
        self.create_subscription(RelativeState, '/overtaking/relative_state', self.on_rel, 1)
        self.create_timer(0.02, self.tick)
        self.create_timer(1 / 30, self.opp)
        self.create_timer(0.1, lambda: self.p_alive.publish(Bool(data=True)))

    def s(self):
        t = time.monotonic() - self.t0
        return S0 + V_EGO * t, S0 + GAP0 + V_OPP * t

    def tick(self):
        se, _ = self.s()
        x, y, yaw = at(se)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tf)
        if USE_ODOM:
            o = Odometry()
            o.header.stamp = tf.header.stamp
            o.twist.twist.linear.x = V_EGO
            self.p_odom.publish(o)
        else:
            c = VescStateStamped()
            c.header.stamp = tf.header.stamp
            c.state.speed = V_EGO * 4532.8        # ERPM，前進為正
            self.p_core.publish(c)

    def opp(self):
        _, so = self.s()
        x, y, yaw = at(so)
        self.p_opp.publish(String(data=json.dumps(dict(
            x=x, y=y, yaw=yaw, v=V_OPP, age_ms=12.0, pose_valid=True, speed_valid=True, track_valid=True))))

    def on_target(self, m):
        if time.monotonic() - self.t0 > 8:     # 前 8 秒給 numba 暖機
            self.modes[MODES.get(m.mode, m.mode)] += 1
            self.reasons[m.reason] += 1

    def on_drv(self, m):
        if time.monotonic() - self.t0 > 8:
            self.drv[0] += 1
            self.drv[1] += int(m.drive.speed > 0)

    def on_rel(self, m):
        if time.monotonic() - self.t0 > 8:
            self.rel[(m.opponent_status, m.rollout_valid, m.reason[:60], round(m.delta_s_local_m, 0))] += 1

    def on_cand(self, m):
        if time.monotonic() - self.t0 > 8:
            self.ncand += 1
            for p in m.paths:
                self.valid[p.candidate_id] += int(p.sampled_valid and p.footprint_sampled_valid)


rclpy.init()
n = Sim()
end = time.monotonic() + DUR
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.01)
se, so = n.s()
print('模式統計（8 秒後）:', dict(n.modes))
print('原因:', dict(n.reasons.most_common(6)))
print('relative_state:', dict(n.rel.most_common(8)))
print(f'Pure Pursuit 輸出 {n.drv[0]} 筆，非零速度 {100 * n.drv[1] / max(1, n.drv[0]):.0f}%')
print(f'候選批次 {n.ncand}，各候選可行次數:', dict(sorted(n.valid.items())))
print(f'結束時 自車 s={se % L:.2f} 對手 s={so % L:.2f}（賽道 {L:.2f} m）')
