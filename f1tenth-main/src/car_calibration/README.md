# car_calibration

F1TENTH 感測器校正工具。**GUI「⑥ 校正」分頁**提供同樣功能（按鈕操作、自動判斷合格與否、可直接寫回設定檔）；
下面是命令列版本。校正結果統一存到 `~/Desktop/20261119_car/calibration/`
（可用環境變數 `CAR_CALIB_DIR` 改位置）。

| 指令 | 用途 | 需要開著 |
| --- | --- | --- |
| `ros2 run car_calibration imu_check static` | 靜止量陀螺儀 bias、重力軸、傾斜角，存成 `imu_bias.yaml` | VESC driver |
| `ros2 run car_calibration imu_check rotate` | 即時顯示角速度，確認逆時針轉 z 為正 | VESC driver |
| `ros2 run car_calibration imu_bias_corrector` | 換單位（g→m/s²、deg/s→rad/s）+ 扣 bias，輸出 `/imu/data_fixed`；取代 `imu_relay.py` | VESC driver |
| `ros2 run car_calibration erpm_calib --distance 5.0 --direction forward` | 量一段距離校正 ERPM↔m/s，結果附加到 `erpm_runs.csv`（後退用 `--direction backward`） | VESC driver + 搖桿 |
| `ros2 run car_calibration scan_wall_check` | 車頭垂直對牆，量雷達 yaw 偏差與距離 | LiDAR |

## 這台車的注意事項

- `vesc_driver` 輸出的 `/sensors/imu/raw` 是 **g 與 deg/s**（沒換成 ROS 標準單位），
  `imu_check` 會自動判斷並換算；`imu_bias_corrector` 輸出才是標準單位。
- `imu_bias_corrector` 與 GUI 的 IMU（`imu_relay.py`）都發布 `/imu/data_fixed`，**只能開一個**。
- Cartographer 目前 `use_imu_data = false`，且 `robot.launch.py` 的 `base_link -> imu` TF 被註解；
  之後要啟用 IMU 時兩者都要打開。
- `vesc_to_odom` 公式是 `v = (-ERPM - offset) / gain`：前進時 ERPM 為正的話，odom 的 gain 要填負值；
  `drive_to_vesc_bridge.py` 的 `speed_to_erpm_gain`（`ERPM = speed * gain`）則填正值。

## 建議流程

1. 用 GUI 開 VESC 和 LiDAR，**不要**開 IMU（imu_relay）。
2. 車放平靜止：`imu_check static`，確認重力約 9.81、在 +z。
3. `imu_check rotate`：從上往下看逆時針轉，z 應為正。
4. 地上量 5.00 m：`erpm_calib --distance 5.0 --direction forward`（及 `backward`），各 3 次。
5. 車頭垂直對牆 1–2 m：`scan_wall_check`，把 `wall yaw`（換弧度）填進
   `robot.launch.py` 的 `base_link -> laser` yaw；距離 + 0.11 應等於捲尺量的 base_link 到牆距離。
   GUI 每次對牆量測都會附加一筆到 `calibration/wall_runs.csv`，「預覽差異並寫入」一律用**最新一筆**（重開 GUI 也一樣）。
6. 時間戳：`ros2 topic echo /scan --field header.stamp --once; date +%s.%N`，相差應在幾十 ms 內。

## 程式結構

- `core.py`：所有計算（不依賴 ROS / Qt），命令列與 GUI 共用
- `paths.py`：校正結果資料夾
- GUI 分頁在 `car_gui/calib_tab.py`
