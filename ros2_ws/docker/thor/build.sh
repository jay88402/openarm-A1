#!/usr/bin/env bash
# 建置 OpenArm Jetson Thor 錄製/部署映像。
# 用法：
#   ./build.sh    # 預設 CUDA 13 devel base（Thor / JetPack 7，可跑本地 GPU 推論）
#   ./build.sh --build-arg BASE_IMAGE=nvcr.io/nvidia/cuda:13.0.0-runtime-ubuntu24.04  # 瘦身
#   ./build.sh --build-arg BASE_IMAGE=ubuntu:24.04                                    # 純錄製免 GPU
# 額外參數會原樣傳給 docker build。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 不要用 sudo 跑（理由見 orin/build.sh）：容器內使用者會變成 root。
if [ "$(id -u)" -eq 0 ]; then
    echo "✗ 請不要用 sudo / root 執行 build.sh（容器內使用者會變成 root）。" >&2
    echo "  改用：sudo usermod -aG docker \$USER，重新登入後直接 ./build.sh" >&2
    exit 1
fi
IMAGE_TAG="${IMAGE_TAG:-openarm-thor:latest}"

# 容器內使用者建成跟「現在這個主機使用者」同 UID/GID，bind mount 寫出的檔案
# 在主機上才不會變 root:root（詳見 Dockerfile 的 HOST_UID 段）。
echo "==> docker build -t ${IMAGE_TAG} ${SCRIPT_DIR}（容器內使用者 $(id -un) $(id -u):$(id -g)）"
docker build -t "${IMAGE_TAG}" \
    --build-arg HOST_UID="$(id -u)" \
    --build-arg HOST_GID="$(id -g)" \
    --build-arg HOST_USER="$(id -un)" \
    "$@" "${SCRIPT_DIR}"

echo "==> 完成：${IMAGE_TAG}（啟動請用 ./run.sh）"
