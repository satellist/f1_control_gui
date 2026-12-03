"""overtaking_decision（可調路徑有效期版）：overtaking_ros2 的 OvertakingDecision，只把 MAX_PLAN_AGE 改成參數。

原版寫死 0.25 s：決策選出的路徑在「狀態時間 + 0.25 s」後過期。狀態送到決策時已經 ~40-60 ms 舊，
只要連續一輪沒算完（no_timely_plan），Pure Pursuit 手上的路徑就過期、輸出零速，車子一頓一頓。
每條路徑在選擇時都做過 2 s 的單車模型 rollout 與碰撞檢查，沿用到 0.35 s 仍在驗證過的範圍內。
參數 max_plan_age（秒），launch 預設 0.35；設回 0.25 = 原版行為。
"""
import rclpy
from rclpy.executors import ExternalShutdownException

import overtaking_ros2.overtaking_decision as OD


class TunableDecision(OD.OvertakingDecision):
    def __init__(self):
        super().__init__()
        self.declare_parameter('max_plan_age', OD.MAX_PLAN_AGE)
        age = float(self.get_parameter('max_plan_age').value)
        if not 0.1 <= age <= 0.5:
            raise ValueError('max_plan_age 必須在 0.1 ~ 0.5 秒')
        OD.MAX_PLAN_AGE = age          # select() 在背景執行緒讀這個模組常數
        self.get_logger().info(f'路徑有效期 max_plan_age = {age:.2f} s')


def main():
    rclpy.init()
    node = TunableDecision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
