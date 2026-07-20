#!/bin/bash
# 容器 entrypoint：source ROS，並把 bind mount 內的檔案還給主機使用者。
#
# 容器內是 root（CAN ip link bringup、/dev serial 都要），所以錄製資料、__pycache__、
# HF 快取寫到 bind mount 後，在主機上會變成 root:root。run.sh 帶 HOST_UID/HOST_GID
# 進來時，這裡在啟動與結束各 chown 一次：
#   啟動 → 修掉上一輪（或被 kill -9 掉）殘留的 root 檔
#   結束 → 涵蓋這次容器生命週期內（含另開 docker exec）寫出的檔案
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

if [ -n "${HOST_UID:-}" ]; then
    give_back_to_host() {
        chown -R "${HOST_UID}:${HOST_GID:-${HOST_UID}}" \
            /root/follower_raw_episodes \
            /root/follower_lerobot_dataset \
            /root/checkpoints \
            /root/.cache/huggingface \
            /workspace 2>/dev/null || true
    }
    give_back_to_host
    trap give_back_to_host EXIT INT TERM
fi

# 不用 exec：exec 會取代這個 shell，上面的 trap 就不會跑
"$@"
