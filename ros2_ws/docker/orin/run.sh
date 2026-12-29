#!/usr/bin/env bash
# 啟動 OpenArm Jetson Orin 手臂機容器（遙操作 / 收資料 / 部署 client）。
#
# 與 ../thor/run.sh 的唯一實質差別：**絕不加 --runtime nvidia**。
#   Orin 是 JetPack 6，nvidia runtime 存在但驅動版本對不上 CUDA 13 映像的
#   NVIDIA_REQUIRE_CUDA；就算換成本映像（ubuntu:24.04 base，沒有那個烙印），掛 GPU
#   也沒意義——JetPack 6 的 torch wheel 是 cp310/CUDA 12.6，與容器內 python 3.12 對不上。
#   本機推論在 Orin 上不做，改跨機：GPU 機跑 policy server，這裡只跑 client。
#   （thor/run.sh 會依 docker info 自動加 --runtime nvidia，在 Orin 上就是它讓容器秒退。）
#
# 因此也不掛 checkpoints / HF 快取、不帶 HF_TOKEN——那些都只有本機推論才需要。
#
# 掛載：
#   本腳本的「祖父級目錄」（= openarm repo 根目錄）→ /workspace
#   ~/follower_raw_episodes、~/follower_lerobot_dataset → 容器內家目錄同名目錄
#   /dev（相機 /dev/v4l/by-path、U2D2 /dev/ttyUSB*）、X11（GUI）
# 容器內家目錄 = /home/<你的主機帳號>。
#
# 用法：
#   ./run.sh                                            # 進互動 bash
#   ./run.sh ros2 launch openarm_bringup teleop.launch.py
#   ./run.sh env OPENARM_TASK=red_can ros2 run openarm_data collect_gui --local
#   ./run.sh ros2 run openarm_deploy smolvla_client --server <GPU機IP>:5555 --right-only --task "..."
#
# CAN（遙操作）：can0/can1 是網路介面，靠 --network host + --privileged 直通，
# bringup（ip link set ... bitrate 1000000）由 bridge 節點自己做，不用先設。
#
# ROS 隔離：容器用 --network host，若同一個區網有兩台手臂機、又都用 domain 0，
# 兩邊的 ROS topic 會互通 —— A 機的 leader 發的 /arm_command 會被 B 機的 bridge 收到，
# A 機 GUI 的 /estop 也會影響 B 機。所以預設只在本機探索（ROS_AUTOMATIC_DISCOVERY_RANGE
# =LOCALHOST，Jazzy 起支援）。本系統的 ROS 通訊全在同一台機器內；跨機的 policy server
# 走 ZMQ，不受影響。真的需要跨機看 topic 時：
#   ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_DOMAIN_ID=<每台不同> ./run.sh
#
# 檔案權限：容器內以「跟主機同 UID/GID 的使用者」執行（映像 build 時就綁好），
# bind mount 寫出的檔案在主機上直接就是你的，不需 chown。需要 root 的動作
# （CAN bringup、apt/pip）在容器內用 sudo，已設 NOPASSWD。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# docker/orin/ 往上兩層 = ros2_ws/（docker 在 ros2_ws 裡面）→ 容器內 /workspace
WORKSPACE_SRC="$(realpath "${SCRIPT_DIR}/../..")"

IMAGE_TAG="${IMAGE_TAG:-openarm-orin:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-openarm-orin}"
CONTAINER_HOME="/home/$(id -un)"

# 資料目錄（不存在先建，避免 docker 以 root 幫忙建）
RAW_DIR="${HOME}/follower_raw_episodes"
DATASET_DIR="${HOME}/follower_lerobot_dataset"
# 每台主機一份的 hardware_map / udev 規則（identify_hardware、setup_u2d2_udev 寫這裡）
mkdir -p "${WORKSPACE_SRC}/config"
mkdir -p "${RAW_DIR}" "${DATASET_DIR}"

if ! docker image inspect "${IMAGE_TAG}" >/dev/null 2>&1; then
    echo "✗ 找不到映像 ${IMAGE_TAG} —— 先跑 ./build.sh（Orin 專用，ubuntu:24.04 base）。" >&2
    echo "  注意不要拿 Thor 的 openarm-thor:latest 來跑：那顆是 CUDA 13 base，" >&2
    echo "  在 Orin 上掛 nvidia runtime 會直接被 requirements not met: cuda>=13.0 拒絕。" >&2
    exit 1
fi

# GUI：允許本機容器連 X server（tkinter 視窗）
if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    xhost +local: >/dev/null 2>&1 || true
fi

# 容器已在跑就直接 attach 進去，不要重新 docker run
if docker ps --filter "name=^/${CONTAINER_NAME}$" --filter "status=running" --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    if [ "$#" -eq 0 ]; then
        exec docker exec -it "${CONTAINER_NAME}" bash
    else
        exec docker exec -it "${CONTAINER_NAME}" "$@"
    fi
fi

exec docker run -it --rm \
    --name "${CONTAINER_NAME}" \
    --network host \
    --ipc host \
    --privileged \
    -v /dev:/dev \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}" \
    -e OPENARM_CONFIG_DIR=/workspace/config \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v "${WORKSPACE_SRC}":/workspace \
    -v "${RAW_DIR}":"${CONTAINER_HOME}/follower_raw_episodes" \
    -v "${DATASET_DIR}":"${CONTAINER_HOME}/follower_lerobot_dataset" \
    -w /workspace \
    "${IMAGE_TAG}" "$@"
