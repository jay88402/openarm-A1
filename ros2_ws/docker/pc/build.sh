#!/usr/bin/env bash
# 建置 OpenArm 一般電腦映像（筆電 / 桌機，x86_64 或 arm64；主機 Ubuntu 22.04 / 24.04 皆可）。
#
# 共用 ../thor/Dockerfile，base 換成 ubuntu:24.04 —— 跟 Orin 同一套做法：
#   不綁 CUDA 版本（CUDA base 映像會烙 NVIDIA_REQUIRE_CUDA，驅動不夠新容器就起不來）。
#   torch 的 cu130 wheel 自帶 CUDA runtime，有 NVIDIA 顯卡時 run.sh 會用 --gpus all 掛上去，
#   沒有顯卡就是純 CPU，遙操作 / 錄製 / GUI 測試照常。
#
# 用途：筆電測試 GUI、--demo、identify_hardware、帶 USB-CAN 做單臂測試；
#       有顯卡的桌機也可以跑 policy server。
#
# ⚠ 映像很大（含 torch + lerobot，數 GB），第一次 build 要等一陣子。
#
# 用法：
#   ./build.sh
#   ./build.sh --no-cache
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
THOR_DIR="$(realpath "${SCRIPT_DIR}/../thor")"
IMAGE_TAG="${IMAGE_TAG:-openarm-pc:latest}"
BASE_IMAGE="${BASE_IMAGE:-ubuntu:24.04}"

if [ "$(id -u)" -eq 0 ]; then
    echo "✗ 請不要用 sudo / root 執行 build.sh（容器內使用者會變成 root）。" >&2
    echo "  改用：sudo usermod -aG docker \$USER，重新登入後直接 ./build.sh" >&2
    exit 1
fi

if [ ! -f "${THOR_DIR}/Dockerfile" ]; then
    echo "✗ 找不到 ${THOR_DIR}/Dockerfile（本腳本共用 thor 的 Dockerfile）" >&2
    exit 1
fi

echo "==> docker build -t ${IMAGE_TAG}（base=${BASE_IMAGE}，$(uname -m)，容器內使用者 $(id -un) $(id -u):$(id -g)）"
docker build -t "${IMAGE_TAG}" \
    -f "${THOR_DIR}/Dockerfile" \
    --build-arg BASE_IMAGE="${BASE_IMAGE}" \
    --build-arg HOST_UID="$(id -u)" \
    --build-arg HOST_GID="$(id -g)" \
    --build-arg HOST_USER="$(id -un)" \
    "$@" "${THOR_DIR}"

echo "==> 完成：${IMAGE_TAG}（啟動請用 ./run.sh）"
