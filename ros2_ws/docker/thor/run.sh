#!/usr/bin/env bash
# 啟動 OpenArm Jetson Thor 錄製/部署容器。
#
# 掛載：
#   本腳本的「祖父級目錄」（= openarm repo 根目錄）→ /workspace
#   ~/follower_raw_episodes、~/follower_lerobot_dataset → 容器內家目錄同名目錄
#   <repo>/checkpoints（可用 CKPT_DIR 覆寫）→ ~/checkpoints（smolvla / pi0.5 模型權重）
#   <repo>/.cache/huggingface（可用 HF_CACHE_DIR 覆寫）→ ~/.cache/huggingface（HF 下載快取，持久化）
# 容器內家目錄 = /home/<你的主機帳號>（以前是 /root）。
#   /dev（相機 /dev/v4l/by-path、U2D2 /dev/ttyUSB*）、X11（GUI）
#
# 用法：
#   ./run.sh                  # 進互動 bash
#   ./run.sh ros2 run openarm_data collect_gui --local
#   ./run.sh ros2 run openarm_teleop bridge   # 遙操作
#
# CAN（遙操作）：can0/can1 是網路介面，靠 --network host + --privileged 直通，
# bringup（ip link set ... bitrate 1000000）由 bridge 腳本自己做，不用先設。
#
# 檔案權限：容器內以「跟主機同 UID/GID 的使用者」執行（映像 build 時就綁好，見
# Dockerfile / build.sh），bind mount 寫出的檔案在主機上直接就是你的，不需 chown。
# 需要 root 的動作（CAN bringup、apt/pip）在容器內用 sudo，已設 NOPASSWD。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 祖父級目錄：docker/thor/ 往上兩層 = openarm repo 根目錄
WORKSPACE_SRC="$(realpath "${SCRIPT_DIR}/../..")"

IMAGE_TAG="${IMAGE_TAG:-openarm-thor:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-openarm-thor}"
# 容器內的家目錄：非 root 使用者，資料掛在這底下（以前是 /root/）
CONTAINER_HOME="/home/$(id -un)"

# 資料目錄（不存在先建，避免 docker 以 root 幫忙建）
RAW_DIR="${HOME}/follower_raw_episodes"
DATASET_DIR="${HOME}/follower_lerobot_dataset"
# 模型 checkpoint 目錄（smolvla / pi0.5 部署用；容器內見 /root/checkpoints）
# 預設放在專案工作空間內，跟著 repo 走
CKPT_DIR="${CKPT_DIR:-${WORKSPACE_SRC}/checkpoints}"
# HF 下載快取（paligemma tokenizer 等）也放專案內，容器 --rm 後不會丟
HF_CACHE_DIR="${HF_CACHE_DIR:-${WORKSPACE_SRC}/.cache/huggingface}"
mkdir -p "${RAW_DIR}" "${DATASET_DIR}" "${CKPT_DIR}" "${HF_CACHE_DIR}"

# HF token（pi0.5 部署要 tokenize gated 的 google/paligemma-3b-pt-224）。
# 不寫死在檔案：從 host 環境變數帶進容器。用前先 `export HF_TOKEN=hf_...`（該帳號要已接受
# https://huggingface.co/google/paligemma-3b-pt-224 授權）。錄製/遙操作用不到，可留空。
if [ -z "${HF_TOKEN:-}" ]; then
    echo "[run.sh] 注意：HF_TOKEN 未設。pi0.5 部署會因 gated paligemma 而 401；" >&2
    echo "         需要的話先 export HF_TOKEN=hf_...（錄製/遙操作可忽略此訊息）。" >&2
fi

# Jetson 上有 nvidia runtime 就掛 GPU；沒有（或一般 x86 測試機）就略過。
#
# 光看 docker info 不夠：映像烙了 NVIDIA_REQUIRE_CUDA（本映像的 base 是 CUDA 13），
# host 驅動不滿足時 nvidia-container-runtime 會在建 OCI spec 階段就拒絕，容器根本沒起來
# ——加上 --rm，使用者只看到「閃退」。實測 Orin（JetPack 6，540/570 系驅動）跑這顆
# Thor 映像就是這樣：requirements not met: cuda>=13.0。
# 所以這裡實際起一個容器探測，掛不上就退回無 GPU 模式（遙操作/錄資料本來就不需要 GPU；
# 推論改走跨機：手臂機跑 client，GPU 機跑 policy server）。
#   USE_GPU=0 ./run.sh  強制不掛 GPU（跳過探測）
#   USE_GPU=1 ./run.sh  強制掛（探測失敗也照掛，讓錯誤訊息完整噴出來）
RUNTIME_ARGS=()
if [ "${USE_GPU:-auto}" != "0" ] && docker info 2>/dev/null | grep -q 'Runtimes:.*nvidia'; then
    if [ "${USE_GPU:-auto}" = "1" ] \
       || docker run --rm --runtime nvidia "${IMAGE_TAG}" true >/dev/null 2>&1; then
        RUNTIME_ARGS+=(--runtime nvidia)
    else
        echo "[run.sh] nvidia runtime 掛不上這顆映像（多半是 host 驅動版本不滿足映像的" >&2
        echo "         NVIDIA_REQUIRE_CUDA，例如 Orin/JetPack 6 跑 Thor/CUDA 13 映像）。" >&2
        echo "         → 改以「無 GPU」模式啟動：遙操作與錄資料不受影響；本機推論不可用，" >&2
        echo "           請改跨機（GPU 機跑 policy server，本機只跑 client）。" >&2
        echo "         完整錯誤：USE_GPU=1 ./run.sh" >&2
    fi
fi

# GUI：允許本機容器連 X server（tkinter 視窗）。容器內已是同 UID，通常本來就通，
# 這行只是保險（含日後改回 root 執行的情況）。
if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    xhost +local: >/dev/null 2>&1 || true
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
    -v "${RAW_DIR}":"${CONTAINER_HOME}/follower_raw_episodes" \
    -v "${DATASET_DIR}":"${CONTAINER_HOME}/follower_lerobot_dataset" \
    -v "${CKPT_DIR}":"${CONTAINER_HOME}/checkpoints" \
    -v "${HF_CACHE_DIR}":"${CONTAINER_HOME}/.cache/huggingface" \
    -w /workspace \
    -e HF_TOKEN="${HF_TOKEN:-}" \
    "${IMAGE_TAG}" "$@"
