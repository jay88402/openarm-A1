# OpenArm 單機錄製 / 部署環境 — Jetson Thor（arm64, Ubuntu 24.04 / JetPack 7）
#
# 內含：ROS 2 Jazzy + 相機/GUI/ZMQ/gRPC 整套依賴，
# 供 follower_data_collect_lerobot_gui.py --local（單機錄製）與
# openarm_smolvla_deploy/*（部署 client）使用。
#
# 預設 base 為 CUDA 13 devel（Ubuntu 24.04）——Thor 走 SBSA 架構，JetPack 7 起
# NVIDIA 不再出 l4t-jetpack 容器（沒有 r38 tag），改用標準 arm64 CUDA 映像，
# 本地 GPU 推論（torch sbsa wheel）可直接用。替代選項：
#   只要瘦身（不編 CUDA 擴充）：--build-arg BASE_IMAGE=nvcr.io/nvidia/cuda:13.0.0-runtime-ubuntu24.04
#   完全不需要 GPU（純錄製）  ：--build-arg BASE_IMAGE=ubuntu:24.04
#
# 注意：資料集「轉檔」（convert_raw_to_lerobot.py）建議仍在桌機跑——
# Jetson 沒有 NVENC API（硬編走 V4L2 路徑），lerobot 會退回 CPU 軟編。

ARG BASE_IMAGE=nvcr.io/nvidia/cuda:13.0.0-devel-ubuntu24.04
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    ROS_DISTRO=jazzy

# 基礎工具 + locale（ROS 2 需要 UTF-8）
RUN apt-get update && apt-get install -y --no-install-recommends \
        locales curl gnupg ca-certificates software-properties-common \
    && locale-gen en_US en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Jazzy（Ubuntu 24.04 noble 對應版本）
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
        > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-ros-base \
        ros-${ROS_DISTRO}-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*

# 錄製 / 部署腳本的 Python 依賴
#   apt 有的走 apt（跟系統 python 綁定較穩）；沒有的用 pip（24.04 需 --break-system-packages）
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-dev \
        build-essential \
        python3-numpy \
        python3-opencv \
        python3-zmq \
        python3-pil \
        python3-pil.imagetk \
        python3-tk \
        v4l-utils \
        ffmpeg \
        usbutils \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages \
        pynput \
        dynamixel-sdk \
        grpcio \
        protobuf

# 進容器自動 source ROS
RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/%s/setup.bash\nexec "$@"\n' "${ROS_DISTRO}" \
        > /ros_entrypoint.sh \
    && chmod +x /ros_entrypoint.sh \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc

WORKDIR /workspace
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
