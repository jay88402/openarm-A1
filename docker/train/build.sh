#!/usr/bin/env bash
# Build OpenArm pi0.5 訓練映像（x86_64 + NVIDIA GPU）。
#
# 一般：  ./build.sh
# 換 CUDA（若 Blackwell/驅動需要 CUDA 13）：base 仍須 ubuntu24.04（lerobot 要 Python >=3.12）
#   ./build.sh --build-arg CUDA_TAG=13.0.0-runtime-ubuntu24.04 \
#              --build-arg TORCH_INDEX_URL=https://download.pytorch.org/whl/cu130
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_TAG="${IMAGE_TAG:-openarm-train:latest}"

exec docker build -t "${IMAGE_TAG}" "$@" "${SCRIPT_DIR}"
