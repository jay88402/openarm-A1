#!/usr/bin/env bash
# 啟動 OpenArm Jetson Thor 錄製/部署容器。
#
# 掛載：
#   本腳本的「祖父級目錄」（= openarm repo 根目錄）→ /workspace
#   ~/follower_raw_episodes、~/follower_lerobot_dataset → 容器內 /root/ 同名目錄
#   ~/checkpoints（可用 CKPT_DIR 覆寫）→ /root/checkpoints（smolvla / pi0.5 模型權重）
#   /dev（相機 /dev/v4l/by-path、U2D2 /dev/ttyUSB*）、X11（GUI）
#
# 用法：
#   ./run.sh                  # 進互動 bash
#   ./run.sh python3 openarm_control/dual_machine/follower_data_collect_lerobot_gui.py --local
#   ./run.sh python3 openarm_control/dual_arm_leader_follower_bridge_fixed.py   # 遙操作
#
# CAN（遙操作）：can0/can1 是網路介面，靠 --network host + --privileged 直通，
# bringup（ip link set ... bitrate 1000000）由 bridge 腳本自己做，不用先設。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 祖父級目錄：docker/thor/ 往上兩層 = openarm repo 根目錄
WORKSPACE_SRC="$(realpath "${SCRIPT_DIR}/../..")"

IMAGE_TAG="${IMAGE_TAG:-openarm-thor:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-openarm-thor}"

# 資料目錄（不存在先建，避免 docker 以 root 幫忙建）
RAW_DIR="${HOME}/follower_raw_episodes"
DATASET_DIR="${HOME}/follower_lerobot_dataset"
# 模型 checkpoint 目錄（smolvla / pi0.5 部署用；容器內見 /root/checkpoints）
CKPT_DIR="${CKPT_DIR:-${HOME}/checkpoints}"
mkdir -p "${RAW_DIR}" "${DATASET_DIR}" "${CKPT_DIR}"

# HF token（pi0.5 部署要 tokenize gated 的 google/paligemma-3b-pt-224）。
# 不寫死在檔案：從 host 環境變數帶進容器。用前先 `export HF_TOKEN=hf_...`（該帳號要已接受
# https://huggingface.co/google/paligemma-3b-pt-224 授權）。錄製/遙操作用不到，可留空。
if [ -z "${HF_TOKEN:-}" ]; then
    echo "[run.sh] 注意：HF_TOKEN 未設。pi0.5 部署會因 gated paligemma 而 401；" >&2
    echo "         需要的話先 export HF_TOKEN=hf_...（錄製/遙操作可忽略此訊息）。" >&2
fi

# Jetson 上有 nvidia runtime 就掛 GPU；沒有（或一般 x86 測試機）就略過
RUNTIME_ARGS=()
if docker info 2>/dev/null | grep -q 'Runtimes:.*nvidia'; then
    RUNTIME_ARGS+=(--runtime nvidia)
fi

# GUI：允許容器內 root 連本機 X server（tkinter 視窗）
if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    xhost +local:root >/dev/null 2>&1 || true
fi

# 容器已在跑就直接 attach 進去，不要重新 docker run
if docker ps --filter "name=^/${CONTAINER_NAME}$" --filter "status=running" --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    if [ "$#" -eq 0 ]; then
        exec docker exec -it -e HF_TOKEN="${HF_TOKEN:-}" "${CONTAINER_NAME}" bash
    else
        exec docker exec -it -e HF_TOKEN="${HF_TOKEN:-}" "${CONTAINER_NAME}" "$@"
    fi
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
    -v "${CKPT_DIR}":/root/checkpoints \
    -w /workspace \
    "${IMAGE_TAG}" "$@"
