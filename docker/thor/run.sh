#!/usr/bin/env bash
# 啟動 OpenArm Jetson Thor 錄製/部署容器。
#
# 掛載：
#   本腳本的「祖父級目錄」（= openarm repo 根目錄）→ /workspace
#   ~/follower_raw_episodes、~/follower_lerobot_dataset → 容器內 /root/ 同名目錄
#   /dev（相機 /dev/v4l/by-path、U2D2 /dev/ttyUSB*）、X11（GUI）
#
# 用法：
#   ./run.sh                  # 進互動 bash
#   ./run.sh python3 openarm_control/dual_machine/follower_data_collect_lerobot_gui.py --local
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 祖父級目錄：docker/thor/ 往上兩層 = openarm repo 根目錄
WORKSPACE_SRC="$(realpath "${SCRIPT_DIR}/../..")"

IMAGE_TAG="${IMAGE_TAG:-openarm-thor:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-openarm-thor}"

# 資料目錄（不存在先建，避免 docker 以 root 幫忙建）
RAW_DIR="${HOME}/follower_raw_episodes"
DATASET_DIR="${HOME}/follower_lerobot_dataset"
mkdir -p "${RAW_DIR}" "${DATASET_DIR}"

# Jetson 上有 nvidia runtime 就掛 GPU；沒有（或一般 x86 測試機）就略過
RUNTIME_ARGS=()
if docker info 2>/dev/null | grep -q 'Runtimes:.*nvidia'; then
    RUNTIME_ARGS+=(--runtime nvidia)
fi

# GUI：允許容器內 root 連本機 X server（tkinter 視窗）
if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    xhost +local:root >/dev/null 2>&1 || true
fi

exec docker run -it --rm \
    --name "${CONTAINER_NAME}" \
    "${RUNTIME_ARGS[@]}" \
    --network host \
    --ipc host \
    --privileged \
    -v /dev:/dev \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v "${WORKSPACE_SRC}":/workspace \
    -v "${RAW_DIR}":/root/follower_raw_episodes \
    -v "${DATASET_DIR}":/root/follower_lerobot_dataset \
    -w /workspace \
    "${IMAGE_TAG}" "$@"
