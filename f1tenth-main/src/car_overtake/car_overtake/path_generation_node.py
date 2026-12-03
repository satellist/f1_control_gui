"""path_generation（加速版）：overtaking_ros2 的 PathGeneration，只換掉候選取樣。

原版每輪 ~185 ms（其中取樣 ~140 ms），超過決策的 100 ms 期限，幾乎每輪都被丟掉。
換成 fast_sampling（查表 + 精確樣條，輸出差 < 1 µm）後，取樣每條 ~0.5 ms。
地圖載入時就先建好查表（~1 s），不會讓第一輪規劃超時。
"""
import rclpy
from rclpy.executors import ExternalShutdownException

import overtaking_ros2.path_generation as PG

from . import fast_sampling

PG.sample_candidate_xy = fast_sampling.sample_candidate_xy


class FastPathGeneration(PG.PathGeneration):
    def receive_map(self, message):
        super().receive_map(message)
        if self.assets is not None:
            fast_sampling.fast_curve(self.assets[0])
            self.get_logger().info('候選取樣查表已建立（加速版 path_generation）')


def main():
    rclpy.init()
    node = FastPathGeneration()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
