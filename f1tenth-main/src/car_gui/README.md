# car_gui — F1TENTH 控制台

一個視窗管理整台車，不用再開一堆終端。

```bash
cd f1tenth-main
./start_gui.sh          # 第一次會自動 colcon build car_gui
```

| 分頁 | 功能 | 背後執行的指令 |
|---|---|---|
| ① 硬體 | VESC 底盤、雷達 + TF、IMU relay、RViz2 | `ros2 launch vesc_driver vesc_driver_node.launch.py`、`ros2 launch my_robot_bringup robot.launch.py`、`src/imu_relay.py`、`rviz2` |
| ② 搖控 | 實體搖桿、鍵盤 / 螢幕按鈕搖操 | `src/joy_to_vesc.py`；鍵盤由 GUI 直接發 `/commands/servo/position`、`/commands/motor/speed` |
| ③ 建圖 | Cartographer 建圖、存檔 | `cartographer.launch.py` → `/finish_trajectory` → `/write_state` (.pbstream)，GUI 自己把 `/map` 存成 .pgm/.yaml |
| ④ 路徑 | 地圖 → 中心線、開車錄製路徑 | `generate_centerline`、`waypoint_logger_tf` |
| ⑤ 自走 | 純定位 + Pure Pursuit | `localization.launch.py map:=…`、`drive_to_vesc_bridge`、`pure_pursuit_tf -r /ackermann_cmd:=/drive` |

- 右邊即時顯示 `/map`、車子位置 (TF map→base_link)、雷達點、路徑 CSV。
- 上方狀態：VESC 電壓、雷達 Hz、定位、目前模式。
- **Esc / 紅色按鈕 = 緊急停止**：停自走與搖桿，連續送 servo 置中 + ERPM 0。
- 停止任何程式 = 送 Ctrl+C（節點會先送停車），沒反應才 SIGTERM / SIGKILL。
- 每個程式的輸出都在下方「輸出訊息」，可用下拉選單篩選。
- **開啟時自動清理殘留 ROS 節點**：不是 GUI 開的 `ros2 launch` / `ros2 run`（例如舊終端留下的 vesc_driver、urg_node、cartographer）會先被關掉（送 Ctrl+C），避免互搶序列埠。可在「① 硬體」關閉此功能或手動按「立即清理」。另一個控制台視窗開著時會略過。
- 路徑與參數會記住（~/.config/car_gui/car_gui.conf）。

典型流程：
1. 建圖：① 一鍵啟動底盤 + 雷達 → ③ 開始建圖 → ② 搖操開一圈 → ③ 儲存地圖
2. 中心線：④ 生成中心線（存完地圖會自動帶入路徑）
3. 自走：⑤ 啟動定位 → 確認地圖上車子位置正確 → 開始自走
