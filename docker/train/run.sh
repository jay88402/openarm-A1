#!/usr/bin/env bash
# 啟動 OpenArm pi0.5 訓練容器（x86_64 + NVIDIA GPU）。
#
# 掛載：
#   祖父級目錄（預設為指令碼所在目錄的上一層的上一層）→ /workspace
#   HF_CACHE（預設 <專案>/.hf-cache）→ /hf-cache（下載的模型/tokenizer 快取）
#
# 「零污染」設計：cache 預設落在專案目錄內，不碰 host 的 ~/.cache。
#   整包搬到別人的機器上跑完，刪掉專案資料夾就什麼都不留（docker image 除外）。
#   若想在自己機器上重用既有的 1.4GB cache、省下重新下載：
#       HF_CACHE=~/.cache/huggingface ./run.sh
#
# 容器以 host 的 uid:gid 執行（--user），寫出的 checkpoint 直接屬於你、不用再 chown。
# 代價是 /root 不可讀，所以 HF_HOME 與 HOME 都不能放在 /root 底下。
#
# HF token（pi0.5 要 tokenize gated 的 google/paligemma-3b-pt-224）：從環境變數帶入，不寫死。
#   先在 host：export HF_TOKEN=hf_...   （帳號需已接受 https://huggingface.co/google/paligemma-3b-pt-224）
#
# 用法：
#   export HF_TOKEN=hf_...
#   ./run.sh                      # 進 bash，裡面手動跑 lerobot-train
#   ./run.sh lerobot-train ...    # 直接下訓練指令
set -euo pipefail

# 1. 取得 run.sh 所在的目錄
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 2. 取得祖父級目錄 (SCRIPT_DIR 的上一層的上一層)
GRANDPARENT_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"

IMAGE_TAG="${IMAGE_TAG:-openarm-train:latest}"

# 3. 將 WORK_DIR 預設指向祖父級目錄
WORK_DIR="${WORK_DIR:-${GRANDPARENT_DIR}}"
HF_CACHE="${HF_CACHE:-${WORK_DIR}/.hf-cache}"
GPUS="${GPUS:-all}"     # 例如只用第 0 張：GPUS='"device=0"'

mkdir -p "${WORK_DIR}" "${HF_CACHE}"

if [ -z "${HF_TOKEN:-}" ]; then
    echo "[run.sh] 注意：HF_TOKEN 未設 → pi0.5 會因 gated paligemma 而 401。" >&2
    echo "         先 export HF_TOKEN=hf_...（帳號需已接受 paligemma 授權）。" >&2
fi

# 4. 啟動容器，直接將祖父級目錄掛載至 /workspace
exec docker run -it --rm \
    --user "$(id -u):$(id -g)" \
    --gpus "${GPUS}" \
    --ipc host \
    --shm-size 16g \
    -e HF_TOKEN="${HF_TOKEN:-}" \
    -e HOME=/tmp \
    -e HF_HOME=/hf-cache \
    -v "${WORK_DIR}":/workspace \
    -v "${HF_CACHE}":/hf-cache \
    "${IMAGE_TAG}" "$@"
