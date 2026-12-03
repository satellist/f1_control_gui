# car_overtake：超車策略整合

把 `~/Desktop/f1tenth-main` 的超車策略（`overtaking_ros2`、`f1tenth_overtaking_core`、`overtaking_msgs`）接到這台車，主要是接上雙車通訊（`car_v2v`），並修掉幾個讓它在實車上無法運作的問題。

超車演算法本身維持原樣，放在三個複製過來的套件裡；只有一個檔案改過，見下方「對原始程式的修改」。所有整合和優化都在這個套件裡，用**繼承或替換**的方式加上去。

## 資料流

```
雙車通訊 /v2v/opponent ─┐
TF map→base_link ───────┤
/odom（VESC）───────────┼─▶ overtake_inputs ─▶ ego_odom / opponent_odom / steering（同一個時間戳）
/drive（轉向指令歷史）──┘                          │
                                                   ▼
                    relative_state（自動恢復版）─▶ path_generation（加速版）─▶ overtaking_decision（有效期可調）
                                                                                  │ /overtaking/target_path
                                                                                  ▼
                                    car_control pure_pursuit（target_path 模式）─▶ /overtaking/drive
                                                                                  │
                    GUI「⑨ 超車」的啟用開關 ─▶ /overtake/enable ─▶ overtake_supervisor（安全仲裁）─▶ /drive ─▶ VESC
```

## 使用方式

### 1. 建置地圖資產（每張地圖做一次，**要在這台 Jetson 上做**）

```bash
ros2 run car_overtake build_overtake_map \
    --map-yaml "/home/jetson/Desktop/20261126_car /map/map_20261105_1722.yaml" \
    --centerline "/home/jetson/Desktop/20261126_car /map/map_20261105_1722_centerline.csv"
```

輸出到 `<地圖資料夾>/overtake_maps/<地圖名>/v1/`，並產生 `v1.sha256`。整個流程約 12 秒。

- 會自動清理 Cartographer 地圖的雜點。如果遇到太大的障礙，工具會報錯並告訴你位置。
- 中心線會從地圖重新萃取，你的 CSV 只用來決定起點和行駛方向（反方向加 `--reverse`）。
- 資產裡存的是浮點數指紋，換電腦或換 numpy 版本就要重建。

### 2. 啟動

GUI「⑨ 超車」：選地圖資產 → 啟動 → 確認決策正確 → 再按「啟用」。

或者用終端：

```bash
ros2 launch car_overtake overtake.launch.py map_id:=map_20261105_1722 max_speed:=1.0
```

**前提**：定位（TF）、VESC（`/odom` 和 `drive_to_vesc_bridge`）、雙車通訊（`car_v2v`）都要已經在跑。

**預設不會控制車子**：supervisor 必須持續收到 `/overtake/enable=True`。GUI 每 0.2 秒送一次，0.5 秒沒收到就自動停用。

## 這個套件的內容

| 檔案 | 作用 | 解決的問題 |
|---|---|---|
| `inputs_node.py` | 把 TF、`/odom`、`/v2v/opponent`、`/drive` 轉成超車需要的三個輸入 | 原版要求兩車時間差 ≤ 30 ms，但無線電資料常常超過；這裡用同一個時間戳，並把對手位置外插到現在 |
| `steering.py` | 用 `/drive` 指令加上舵機模型（死區 + 一階延遲）估計實際轉角 | 車上沒有轉角感測器，沒有轉向回授時原版一律 STOP |
| `relative_state_node.py` | 追蹤失敗時自動 `reset()` | 原版只要拒絕一次就永久鎖死，無線電斷 0.3 秒就要重開節點 |
| `fast_sampling.py`、`path_generation_node.py` | 候選取樣改成查表 + 精確樣條 | 原版取樣每條約 44 ms，一輪約 185 ms，超過 100 ms 期限，幾乎全是 STOP；改後每條 0.5 ms，輸出差異小於 1 µm |
| `decision_node.py` | 路徑有效期 `max_plan_age` 可調（預設 0.35 s，原版 0.25 s） | 單一輪沒算完時，車子不會一頓一頓 |
| `supervisor_node.py` | 啟用開關、看門狗、速度上限、斷線停車；把決策模式廣播到 `/v2v/ego_state` | 原版沒有底盤仲裁 |
| `tools/run_sim.sh`、`tools/sim_two_cars.py` | 不需要車的模擬測試：兩台假車沿賽道移動，統計決策、候選、輸出 | 改完程式可以快速驗證效果 |
| `build_map_assets.py` | 清理地圖 → 萃取幾何 → 產生資產，一個指令完成 | 原版要手動跑兩步；Cartographer 地圖過不了拓撲檢查；中心線 CSV 的標題列會讓讀檔失敗；畫預覽圖時 matplotlib 和 numpy 2 不相容 |

另外改過 `car_control/pure_pursuit_tf_ackermann.py`：合併了 target_path 模式，原本的停車保護都保留；收到 `no_timely_plan` 時沿用上一條仍有效的路徑。

## 對原始程式的修改（只有一處）

`overtaking_ros2/overtaking_ros2/map_assets.py` 的 `verify_bundle`：原本用 `resolve()` 檢查檔案有沒有跑出 bundle 資料夾。`colcon build --symlink-install` 會把資產裝成指向 `build/` 的符號連結，`resolve()` 後一定在資料夾外，結果一律報 `asset escapes bundle`。改成用字面路徑比對，仍然能擋掉 `../` 和絕對路徑。

## 模擬測試結果（兩車沿賽道，自車 0.6 m/s 跟在對手後 1.2 m）

| | 原版 | 優化後 |
|---|---|---|
| 候選路徑批次（20 秒） | 5 | 188 |
| 決策 | 100% STOP（`no_timely_plan`） | 66% PASS、31% 沒算完（沿用舊路徑）、3% 讓路 |
| Pure Pursuit 非零輸出 | ~0% | 79% |

## 已知限制 / 待實車驗證

- **舵機模型參數是估計值**（`servo_tau=0.06`、`servo_dead_time=0.02`）：請用影片量轉向反應時間後再調。
- **轉角上限**：資產用 0.42 rad 和軸距 0.33 m（曲率上限 1.355 /m）。賽道有些彎的中心線曲率比這個大，這些位置中間那條候選會因為 `smoothness_limit` 被排除。
- **對手被當成不會反應的車**：原演算法預測對手以等速沿中心線行駛。對手在後面時，前車有可能因為「預測會被追撞」而選擇讓路或停車。
- **兩台都跑超車策略時**，沒有協調誰走哪一側。決策模式已經透過 `/v2v/ego_state` 廣播出去（對方 GUI 看得到），但還沒有拿來協調。
- **numba 第一次啟動要編譯約 7 秒**，這段時間會輸出 STOP。快取放在 `~/.cache/numba_overtake`，之後啟動只要約 0.4 秒。
- 決策 + 候選的運算還是常常卡在 100 ms 邊緣（約 30% 的輪次沒算完）。下一步可以優化的是 `make_plan`（約 45 ms）。
