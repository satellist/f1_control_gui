"""relative_state（自動恢復版）：繼承 overtaking_ros2 的 LiveRelativeState，只改一件事。

原版問題：FrenetTracker 只要拒絕一次（資料過期、間隔 > 0.25 s、定位跳動），就會鎖在
「reinitialization_required」，之後永遠無效，直到重開節點。雙車通訊偶爾斷個 0.3 秒是正常的，
結果車子就一直停著。

這裡的做法：追蹤器回報 reinitialization_required 時自動 reset()，下一筆資料重新初始化；
同時重設兩車的圈數對齊（progress_offset），下次配對時依「兩車相距不到半圈」重新對齊。
恢復前那幾個週期照樣輸出無效狀態，決策照樣停車，安全行為不變。
"""
import rclpy
from rclpy.executors import ExternalShutdownException

from overtaking_ros2.relative_state import LiveRelativeState

NAMES = ('自車', '對手')


class RecoveringRelativeState(LiveRelativeState):
    def __init__(self):
        super().__init__()
        self.resets = [0, 0]

    def project(self, index, message, now):
        state, s_unwrapped, reason = super().project(index, message, now)
        if reason == 'reinitialization_required':
            self.trackers[index].reset()
            self.progress_offset = None
            self.resets[index] += 1
            self.get_logger().warn(
                f'{NAMES[index]}追蹤器自動重設（第 {self.resets[index]} 次），下一筆資料重新初始化',
                throttle_duration_sec=1.0)
            state, s_unwrapped, reason = super().project(index, message, now)
        return state, s_unwrapped, reason


def main():
    rclpy.init()
    node = None
    try:
        node = RecoveringRelativeState()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
