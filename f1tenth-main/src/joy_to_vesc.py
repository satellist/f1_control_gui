#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import Joy
import os
import time

import pygame
import sys

try:  # 轉向中位：GUI「② 搖控」拉桿寫入的 calibration/servo_trim.yaml
    from car_calibration import servo_trim
except ImportError:
    servo_trim = None

class JoyToVesc(Node):
    def __init__(self):
        super().__init__('joy_to_vesc')
        pygame.init()
        pygame.joystick.init()
        
        count = pygame.joystick.get_count()
        self.get_logger().info(f"偵測到 {count} 個搖桿裝置")
        
        if count == 0:
            self.get_logger().error("❌ 完全找不到搖桿，請檢查 USB 連線！")
            return
            
        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()
        self.get_logger().info(f"✅ 已鎖定裝置: {self.joy.get_name()}")

        # 建立 Publisher
        self.servo_pub = self.create_publisher(Float64, '/commands/servo/position', 10)
        self.speed_pub = self.create_publisher(Float64, '/commands/motor/speed', 10)
        
        # --- 設定區域 ---
        self.max_rpm = 12000.0  # <--- 如果馬達太慢，可以再調高（VESC 上限 23250）
        self.steer_axis = 0    # 左類比左右
        self.speed_axis = 3    # 右類比上下 (msi GC30 有線模式 0d22:0c3b 實測)
        self.deadzone = 0.1    # 搖桿中間附近的雜訊不送指令

        # 轉向中位（執行中每秒檢查一次檔案，GUI 調整後自動套用）
        self.servo_center = 0.5
        self._trim_mtime = None
        self._trim_check = 0.0
        self._reload_trim(force_log=True)

        # 安全檢查：油門軸靜止時應該在 0 附近；若在 ±1 代表讀到板機（搖桿模式不對），不啟動
        pygame.event.pump()
        rest = self.joy.get_axis(self.speed_axis)
        if abs(rest) > 0.5:
            self.get_logger().error(
                f"❌ 油門軸 axis {self.speed_axis} 靜止值為 {rest:.2f}，應該接近 0。"
                "搖桿模式可能不對（請用 USB 線接、不要按 Home），不送出任何指令。")
            return

        # 設定更新頻率 (20Hz)
        self.create_timer(0.05, self.timer_cb)

    def _reload_trim(self, force_log=False):
        if servo_trim is None:
            if force_log:
                self.get_logger().warn('找不到 car_calibration，轉向中位固定 0.500')
            return
        try:
            mtime = os.path.getmtime(servo_trim.trim_path())
        except OSError:
            mtime = None
        if mtime == self._trim_mtime and not force_log:
            return
        self._trim_mtime = mtime
        new = servo_trim.load_center()
        if force_log or abs(new - self.servo_center) > 1e-4:
            self.get_logger().info(f'轉向中位 = {new:.3f}')
        self.servo_center = new

    def timer_cb(self):
        pygame.event.pump()
        now = time.monotonic()
        if now - self._trim_check > 1.0:
            self._trim_check = now
            self._reload_trim()
        
        # 讀取所有軸數值以供診斷
        num_axes = self.joy.get_numaxes()
        axes_values = [round(self.joy.get_axis(i), 2) for i in range(num_axes)]
        
        # 取得搖桿原始數值 (-1.0 ~ 1.0)
        steer_raw = self.joy.get_axis(self.steer_axis)
        throttle_raw = self.joy.get_axis(self.speed_axis)
        if abs(steer_raw) < self.deadzone:
            steer_raw = 0.0
        if abs(throttle_raw) < self.deadzone:
            throttle_raw = 0.0

        # 1. 計算舵機位置 (範圍 0.0 ~ 1.0)：搖桿置中 = 轉向中位，推到底 = 0 或 1
        c = self.servo_center
        servo_val = c + steer_raw * (c if steer_raw < 0 else 1.0 - c)
        
        # 2. 計算馬達速度 (放大到 ERPM 單位)
        # 注意：如果往前推變後退，就把 throttle_raw 前面的負號拿掉
        speed_val = -throttle_raw * self.max_rpm 
        
        # 發布指令
        self.servo_pub.publish(Float64(data=servo_val))
        self.speed_pub.publish(Float64(data=speed_val))

        # 診斷資訊：當有動作時印出數值
        if abs(throttle_raw) > 0.1 or abs(steer_raw) > 0.1:
            self.get_logger().info(
                f"控制中 -> 舵機: {servo_val:.2f} | 馬達 RPM: {int(speed_val)} | 原始 Axis 數值: {axes_values}"
            )

def main():
    rclpy.init()
    node = JoyToVesc()
    
    try:
        if pygame.joystick.get_count() > 0:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pygame.quit()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
