#!/bin/bash
# 容器 entrypoint：source ROS overlay。
#
# 容器以「跟主機同 UID/GID 的使用者」執行（見 Dockerfile），寫到 bind mount 的檔案
# 在主機上當下就是你的，不再需要事後 chown。需要 root 的動作（CAN ip link bringup、
# apt/pip）用 sudo，已設 NOPASSWD。
set -e

source "/opt/ros/${ROS_DISTRO}/setup.bash"

# openarm 的 colcon overlay（openarm_teleop / openarm_data / openarm_deploy / openarm_bringup）。
# workspace 是 bind mount 進來的，install/ 由使用者在容器內 build 一次即可持久：
#   cd /workspace/ros2_ws && colcon build --symlink-install
# 還沒 build 過就只是沒有 overlay，不影響直接跑 python 檔。
if [ -f /workspace/ros2_ws/install/setup.bash ]; then
    source /workspace/ros2_ws/install/setup.bash
else
    echo "[entrypoint] 尚未建置 ros2_ws overlay，ros2 run/launch 會找不到 openarm_* 套件。" >&2
    echo "             建一次：cd /workspace/ros2_ws && colcon build --symlink-install" >&2
fi

exec "$@"
