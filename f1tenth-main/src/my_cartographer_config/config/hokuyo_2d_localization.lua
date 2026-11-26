-- 純定位模式：沿用建圖設定，只保留最近幾張 submap，載入的地圖凍結不再修改
include "hokuyo_2d.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}
POSE_GRAPH.optimize_every_n_nodes = 20  -- 定位時較頻繁優化，較快對上舊地圖

-- ===== 全域重定位（沒給初始位置、或位置跑掉時，自己在整張地圖上找）=====
-- 每個「新節點 × 舊地圖 submap」配對有這個機率做一次整張 submap 的全域搜尋（預設 0.003 幾乎等於關掉）。
-- 搜尋很吃 CPU，Jetson 上不要設太大；平常主要靠 GUI「自動找位置 / 指定位置」給初始位置。
POSE_GRAPH.global_sampling_ratio = 0.01
-- 全域配對的分數門檻：太低容易配到長得很像的錯誤位置
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6

-- 車子靜止時也持續產生節點（預設 5 秒才 1 個），放著不動也能修正位置
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 1.0

return options
