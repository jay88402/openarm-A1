#!/usr/bin/env bash
# 建置 OpenArm Jetson Thor 錄製/部署映像。
# 用法：
#   ./build.sh    # 預設 CUDA 13 devel base（Thor / JetPack 7，可跑本地 GPU 推論）
#   ./build.sh --build-arg BASE_IMAGE=nvcr.io/nvidia/cuda:13.0.0-runtime-ubuntu24.04  # 瘦身
#   ./build.sh --build-arg BASE_IMAGE=ubuntu:24.04                                    # 純錄製免 GPU
# 額外參數會原樣傳給 docker build。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_TAG="${IMAGE_TAG:-openarm-thor:latest}"

echo "==> docker build -t ${IMAGE_TAG} ${SCRIPT_DIR}"
docker build -t "${IMAGE_TAG}" "$@" "${SCRIPT_DIR}"

echo "==> 完成：${IMAGE_TAG}（啟動請用 ./run.sh）"
