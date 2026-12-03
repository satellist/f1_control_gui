"""overtake_supervisor：超車指令的安全仲裁 + 把超車狀態廣播給對方。

指令流：
    overtaking_ros2 的 pure_pursuit -> /overtaking/drive -> [這個節點] -> /drive -> drive_to_vesc_bridge -> VESC

只有「啟用」時才會輸出 /drive：
    - 啟用要靠 /overtake/enable（std_msgs/Bool）持續送 True（GUI 每 0.2 秒送一次）。
      超過 enable_timeout 沒收到 = 自動停用。GUI 當掉、被關掉時車子會停下，不會繼續自走。
    - 啟用中，以下任一情況輸出停車（速度 0、轉向 0）：
        /overtaking/drive 超過 drive_timeout 沒更新、雙車通訊斷線（require_peer=true 時）、決策輸出 STOP
    - 速度另外限制在 max_speed 以內（第二道保險，決策本身也有速度上限）
    - 停用時不發 /drive，搖桿 / 鍵盤 / 一般自走才能接手；剛停用時先連發幾次停車

另外把決策模式轉成雙車通訊的狀態碼（/v2v/ego_state），對方 GUI 就看得到這台車正在做什麼。
"""
import json
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from overtaking_msgs.msg import TargetPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8

MODE_NAMES = {TargetPath.STOP: 'STOP', TargetPath.CRUISE: 'CRUISE', TargetPath.FOLLOW: 'FOLLOW',
              TargetPath.PASS: 'PASS', TargetPath.RETURN: 'RETURN', TargetPath.PACE: 'PACE'}
MODE_ZH = {'STOP': '停止', 'CRUISE': '巡航', 'FOLLOW': '跟車', 'PASS': '超車中',
           'RETURN': '回正', 'PACE': '配速'}
# 決策模式 -> car_v2v 的狀態碼（protocol.STATE_NAMES）
MODE_TO_V2V = {'CRUISE': 0, 'FOLLOW': 1, 'PASS': 3, 'RETURN': 4, 'PACE': 0, 'STOP': 255}


class OvertakeSupervisor(Node):
    def __init__(self):
        super().__init__('overtake_supervisor')
        p = self.declare_parameter
        p('rate_hz', 20.0)
        p('enable_timeout', 0.5)
        p('drive_timeout', 0.15)
        p('require_peer', True)
        p('max_speed', 1.5)
        p('stop_burst', 10)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.enable_timeout, self.drive_timeout = g('enable_timeout'), g('drive_timeout')
        self.require_peer, self.max_speed = g('require_peer'), g('max_speed')
        self.stop_burst = int(g('stop_burst'))

        self.enable_t = None
        self.drive = None            # (msg, monotonic)
        self.target = None           # (mode_name, reason, speed, monotonic)
        self.peer = None             # (bool, monotonic)
        self.enabled = False
        self.stops_left = 0
        self.last_cmd = (0.0, 0.0)
        self.last_why = ''

        self.create_subscription(Bool, '/overtake/enable', self.on_enable, 10)
        self.create_subscription(AckermannDriveStamped, '/overtaking/drive', self.on_drive, 10)
        self.create_subscription(TargetPath, '/overtaking/target_path', self.on_target, 1)
        self.create_subscription(Bool, '/v2v/peer_alive', self.on_peer, 10)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.pub_status = self.create_publisher(String, '/overtake/status', 10)
        self.pub_v2v = self.create_publisher(UInt8, '/v2v/ego_state', 10)
        self.create_timer(1.0 / float(g('rate_hz')), self.tick)
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info('overtake_supervisor 啟動（預設停用，需要 /overtake/enable 持續送 True）')

    def on_enable(self, msg):
        if msg.data:
            self.enable_t = time.monotonic()
        else:
            self.enable_t = None

    def on_drive(self, msg):
        self.drive = (msg, time.monotonic())

    def on_target(self, msg):
        name = MODE_NAMES.get(msg.mode, str(msg.mode))
        self.target = (name, msg.reason, msg.target_speed_mps, time.monotonic())

    def on_peer(self, msg):
        self.peer = (msg.data, time.monotonic())

    def _stop_msg(self):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        return m

    def blocked_reason(self, now):
        """啟用中，為什麼現在不能照決策開（空字串 = 可以）。"""
        if self.require_peer and not (self.peer and self.peer[0] and now - self.peer[1] < 0.5):
            return '雙車通訊斷線'
        if self.drive is None or now - self.drive[1] > self.drive_timeout:
            return '超車控制器沒有輸出'
        # no_timely_plan = 這一輪沒算完，Pure Pursuit 會沿用上一條仍有效的路徑（過期自己輸出零速），不算停車原因
        if self.target is not None and self.target[0] == 'STOP' and self.target[1] != 'no_timely_plan':
            return f'決策 STOP：{self.target[1] or "無原因"}'
        return ''

    def tick(self):
        now = time.monotonic()
        enabled = self.enable_t is not None and now - self.enable_t < self.enable_timeout
        if enabled != self.enabled:
            self.enabled = enabled
            self.get_logger().info('超車控制 啟用' if enabled else '超車控制 停用（交還控制權）')
            if not enabled:
                self.stops_left = self.stop_burst
        if not enabled:
            if self.stops_left > 0:
                self.stops_left -= 1
                self.pub_drive.publish(self._stop_msg())
            self.last_cmd = (0.0, 0.0)
            return

        why = self.blocked_reason(now)
        if why != self.last_why:
            if why:
                self.get_logger().warn(f'停車：{why}')
            self.last_why = why
        out = self._stop_msg()
        if not why:
            src = self.drive[0].drive
            out.drive.steering_angle = src.steering_angle
            out.drive.speed = max(0.0, min(self.max_speed, src.speed))
        self.pub_drive.publish(out)
        self.last_cmd = (out.drive.speed, out.drive.steering_angle)

    def publish_status(self):
        now = time.monotonic()
        mode = self.target[0] if self.target and now - self.target[3] < 0.5 else None
        if mode is not None:
            self.pub_v2v.publish(UInt8(data=MODE_TO_V2V.get(mode, 0)))
        d = {
            'enabled': self.enabled,
            'mode': mode, 'mode_zh': MODE_ZH.get(mode, '無資料') if mode else '無資料',
            'reason': self.target[1] if self.target and mode else '',
            'target_speed': round(self.target[2], 2) if self.target and mode else None,
            'blocked': self.blocked_reason(now) if self.enabled else '',
            'cmd_speed': round(self.last_cmd[0], 2), 'cmd_steer': round(self.last_cmd[1], 3),
            'peer_alive': bool(self.peer and self.peer[0] and now - self.peer[1] < 0.5),
            'drive_fresh': bool(self.drive and now - self.drive[1] <= self.drive_timeout),
        }
        self.pub_status.publish(String(data=json.dumps(d, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = OvertakeSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.enabled:   # 只有正在控制車子時才送停車，不干擾搖桿 / 其他控制器
            for _ in range(5):
                node.pub_drive.publish(node._stop_msg())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
