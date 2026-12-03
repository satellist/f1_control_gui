#!/bin/bash
# 超車系統模擬測試（不需要車、不需要 ESP32）：在獨立的 ROS domain 74 啟動整套超車系統，
# 讓兩台假車沿超車地圖的中心線移動，統計決策模式、候選路徑、Pure Pursuit 輸出。結束時整組程序關乾淨。
#   用法：./run_sim.sh [秒數=28] [自車速度=0.6] [對手速度=0.6] [map_id=最新的資產]
#   對手從自車前 1.2 m 出發。前 8 秒是 numba 暖機，不算進統計。
DIR="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$DIR/../../.." && pwd)"
cd "$WS"; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 NUMBA_CACHE_DIR=$HOME/.cache/numba_overtake
MAPS="$(dirname "$WS")/map/overtake_maps"
MAP_ID="${4:-$(ls -t "$MAPS" | head -1)}"
CL="$(ls -d "$MAPS/$MAP_ID"/v*/ | tail -1)geometry/centerline.csv"
echo "地圖資產：$MAP_ID（$CL）"
setsid ros2 launch car_overtake overtake.launch.py map_id:=$MAP_ID > /tmp/overtake_sim_stack.log 2>&1 &
LP=$!
# 背景程序在非互動 shell 會忽略 SIGINT，所以用 setsid + 對整個程序群組送 SIGTERM
cleanup() { kill -TERM -$LP 2>/dev/null; sleep 3; kill -KILL -$LP 2>/dev/null; ros2 daemon stop >/dev/null 2>&1; }
trap cleanup EXIT
sleep 2
python3 "$DIR/sim_two_cars.py" "$CL" ${1:-28} ${2:-0.6} ${3:-0.6}
echo "（超車系統 log：/tmp/overtake_sim_stack.log）"
