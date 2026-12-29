#!/bin/bash
# 容器 entrypoint：source ROS overlay。
#
# 容器以「跟主機同 UID/GID 的使用者」執行（見 Dockerfile），寫到 bind mount 的檔案
# 在主機上當下就是你的，不再需要事後 chown。需要 root 的動作（CAN ip link bringup、
# apt/pip）用 sudo，已設 NOPASSWD。
set -e

source "/opt/ros/${ROS_DISTRO}/setup.bash"

# openarm 的 colcon overlay（openarm_teleop / openarm_data / openarm_deploy / openarm_bringup）。
# docker/*/run.sh 把 ros2_ws/ 本身掛成 /workspace（docker/ 在 ros2_ws 裡面），所以
# overlay 在 /workspace/install。舊路徑 /workspace/ros2_ws/install 只在「把 repo 根目錄
# 掛成 /workspace」時才存在 —— 以前這裡只認舊路徑，結果 overlay 從來沒被載入過。
# build 一次即可持久（install/ 在 bind mount 裡）：
#   cd /workspace && colcon build --symlink-install
# 還沒 build 過也不影響直接跑 python 檔（openarm_gui 等都能 python3 直接執行）。
OVERLAY=""
for cand in /workspace/install/setup.bash /workspace/ros2_ws/install/setup.bash; do
    if [ -f "$cand" ]; then OVERLAY="$cand"; break; fi
done
if [ -n "$OVERLAY" ]; then
    source "$OVERLAY"
else
    echo "[entrypoint] 尚未建置 colcon overlay，ros2 run/launch 會找不到 openarm_* 套件。" >&2
    echo "             建一次：cd /workspace && colcon build --symlink-install" >&2
    echo "             （不 build 也能直接 python3 跑 src/openarm_teleop/openarm_teleop/*.py）" >&2
fi

exec "$@"
