#!/usr/bin/env bash
# 建置 OpenArm Jetson Orin 手臂機映像（遙操作 / 收資料 / 部署 client，不含 GPU 推論）。
#
# 與 Thor 的差別只有 base image：共用 ../thor/Dockerfile，這裡把 BASE_IMAGE 換成
# 乾淨的 ubuntu:24.04。原因：
#   - Thor 版 base 是 nvcr.io/nvidia/cuda:13.0.0-*，映像烙了 NVIDIA_REQUIRE_CUDA=cuda>=13.0。
#     Orin 是 JetPack 6（540/570 系驅動），條件不滿足 → nvidia-container-runtime 在建
#     OCI spec 階段就拒絕，容器根本起不來（症狀是 ./run.sh 秒退無訊息）。
#   - 換成 ubuntu:24.04 就沒有那個烙印，容器正常啟動；ROS 2 Jazzy 與 host 的 Ubuntu 22.04
#     無關（容器自帶 userspace），遙操作 / 收資料 / client 全部照常。
#
# GPU 推論在 Orin 上不可行，也不是這顆映像的目標：JetPack 6 的 torch wheel 是
# cp310 / Ubuntu 22.04 / CUDA 12.6，與 24.04（python 3.12）對不上。推論走跨機——
# GPU 機跑 openarm_server 的 policy server，Orin 只跑 openarm_deploy 的 client。
#
# 用法：
#   ./build.sh                 # 預設（ubuntu:24.04 base）
#   ./build.sh --no-cache      # 額外參數原樣傳給 docker build
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Dockerfile 與 build context 共用 thor 那份，不複製第二份
THOR_DIR="$(realpath "${SCRIPT_DIR}/../thor")"
IMAGE_TAG="${IMAGE_TAG:-openarm-orin:latest}"
BASE_IMAGE="${BASE_IMAGE:-ubuntu:24.04}"

# 不要用 sudo 跑：映像會把「執行 build 的使用者」烙成容器內使用者，
# sudo 會變成 root（UID 0）→ 容器寫出的資料在主機上全是 root:root。
# 要免 sudo 用 docker：sudo usermod -aG docker $USER 後重新登入。
if [ "$(id -u)" -eq 0 ]; then
    echo "✗ 請不要用 sudo / root 執行 build.sh（容器內使用者會變成 root）。" >&2
    echo "  改用：sudo usermod -aG docker \$USER，重新登入後直接 ./build.sh" >&2
    exit 1
fi

if [ ! -f "${THOR_DIR}/Dockerfile" ]; then
    echo "✗ 找不到 ${THOR_DIR}/Dockerfile（本腳本共用 thor 的 Dockerfile）" >&2
    exit 1
fi

# 容器內使用者建成跟「現在這個主機使用者」同 UID/GID，bind mount 寫出的檔案
# 在主機上才不會變 root:root（詳見 Dockerfile 的 HOST_UID 段）。
echo "==> docker build -t ${IMAGE_TAG}（base=${BASE_IMAGE}，容器內使用者 $(id -un) $(id -u):$(id -g)）"
docker build -t "${IMAGE_TAG}" \
    -f "${THOR_DIR}/Dockerfile" \
    --build-arg BASE_IMAGE="${BASE_IMAGE}" \
    --build-arg HOST_UID="$(id -u)" \
    --build-arg HOST_GID="$(id -g)" \
    --build-arg HOST_USER="$(id -un)" \
    "$@" "${THOR_DIR}"

echo "==> 完成：${IMAGE_TAG}（啟動請用 ./run.sh）"
