#!/usr/bin/env bash
# 啟動 OpenArm 一般電腦容器（筆電 / 桌機）。
#
# 與 orin/run.sh 的差別：
#   - 有 NVIDIA 顯卡且裝了 nvidia-container-toolkit → 自動 --gpus all
#     （含 video capability，hevc_nvenc 硬編可用）。OPENARM_GPU=0 可強制不掛。
#   - 也掛 checkpoints / HF 快取、帶 HF_TOKEN（桌機可能拿來跑 policy server）。
#
# 掛載與共通設定同 orin/run.sh：
#   ros2_ws/ → /workspace、OPENARM_CONFIG_DIR=/workspace/config、ROS 只在本機探索。
#
# Ubuntu 24.04 筆電預設是 Wayland：tkinter 會走 XWayland，DISPLAY 通常已自動設好。
# 視窗開不出來時在主機上確認 `echo $DISPLAY` 有值。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../platform.sh
source "${SCRIPT_DIR}/../platform.sh"
# docker/pc/ 往上兩層 = ros2_ws/ → 容器內 /workspace
WORKSPACE_SRC="$(realpath "${SCRIPT_DIR}/../..")"

IMAGE_TAG="${IMAGE_TAG:-openarm-pc:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-openarm-pc}"
CONTAINER_HOME="/home/$(id -un)"

RAW_DIR="${HOME}/follower_raw_episodes"
DATASET_DIR="${HOME}/follower_lerobot_dataset"
CKPT_DIR="${CKPT_DIR:-${WORKSPACE_SRC}/checkpoints}"
HF_CACHE_DIR="${HF_CACHE_DIR:-${WORKSPACE_SRC}/.cache/huggingface}"
mkdir -p "${WORKSPACE_SRC}/config" "${RAW_DIR}" "${DATASET_DIR}" "${CKPT_DIR}" "${HF_CACHE_DIR}"

if ! docker image inspect "${IMAGE_TAG}" >/dev/null 2>&1; then
    echo "✗ 找不到映像 ${IMAGE_TAG} —— 先跑 ./build.sh（或 docker/build.sh 自動選平台）。" >&2
    exit 1
fi

GPU_ARGS=()
if [ "${OPENARM_GPU:-auto}" != "0" ] && pc_has_nvidia_gpu; then
    GPU_ARGS+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,video)
    echo "[run.sh] 偵測到 NVIDIA 顯卡 → 掛 GPU（OPENARM_GPU=0 可關閉）" >&2
fi

if [ -z "${DISPLAY:-}" ]; then
    echo "[run.sh] 注意：DISPLAY 沒設，GUI 視窗會開不出來（--demo / openarm_gui 需要）。" >&2
elif command -v xhost >/dev/null 2>&1; then
    xhost +local: >/dev/null 2>&1 || true
fi

if docker ps --filter "name=^/${CONTAINER_NAME}$" --filter "status=running" --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    if [ "$#" -eq 0 ]; then
        exec docker exec -it -e HF_TOKEN="${HF_TOKEN:-}" "${CONTAINER_NAME}" bash
    else
        exec docker exec -it -e HF_TOKEN="${HF_TOKEN:-}" "${CONTAINER_NAME}" "$@"
    fi
fi

exec docker run -it --rm \
    --name "${CONTAINER_NAME}" \
    "${GPU_ARGS[@]}" \
    --network host \
    --ipc host \
    --privileged \
    -v /dev:/dev \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}" \
    -e OPENARM_CONFIG_DIR=/workspace/config \
    -e HF_TOKEN="${HF_TOKEN:-}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v "${WORKSPACE_SRC}":/workspace \
    -v "${RAW_DIR}":"${CONTAINER_HOME}/follower_raw_episodes" \
    -v "${DATASET_DIR}":"${CONTAINER_HOME}/follower_lerobot_dataset" \
    -v "${CKPT_DIR}":"${CONTAINER_HOME}/checkpoints" \
    -v "${HF_CACHE_DIR}":"${CONTAINER_HOME}/.cache/huggingface" \
    -w /workspace \
    "${IMAGE_TAG}" "$@"
