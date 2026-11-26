#!/bin/bash
# F1TENTH 控制台：一個視窗管理硬體、搖操、建圖、中心線、定位與自走
# 用法：./start_gui.sh   （或在桌面捷徑指向這個檔案）
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 從捷徑（沒有終端）開啟時，把輸出存到 log 方便除錯
if [ ! -t 1 ]; then
    mkdir -p "$HOME/.cache"
    exec >>"$HOME/.cache/car_gui.log" 2>&1
    echo "===== $(date) ====="
fi
# 從捷徑開啟時不會讀 ~/.bashrc，ROS_DOMAIN_ID 等設定會不見（會跟車子不在同一個 ROS 網路）
# 這裡只抓 ~/.bashrc 裡這幾個變數的 export，跟終端保持一致
for var in ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION; do
    if [ -z "${!var}" ] && [ -f "$HOME/.bashrc" ]; then
        val=$(grep -E "^[[:space:]]*export[[:space:]]+$var=" "$HOME/.bashrc" | tail -1 | sed -E "s/^[^=]*=//; s/^[\"']//; s/[\"'][[:space:]]*$//")
        [ -n "$val" ] && export "$var=$val"
    fi
done
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
source /opt/ros/humble/setup.bash
if [ ! -f "$WS/install/car_gui/share/car_gui/package.xml" ]; then
    echo "第一次使用，先建置 car_gui…"
    (cd "$WS" && colcon build --symlink-install --packages-select car_gui) || exit 1
fi
source "$WS/install/setup.bash"
export CAR_WS="$WS"
exec ros2 run car_gui car_gui "$@"
