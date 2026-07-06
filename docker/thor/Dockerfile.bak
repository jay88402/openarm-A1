# OpenArm 單機錄製 / 遙操作 / 部署環境 — Jetson Thor（arm64, Ubuntu 24.04 / JetPack 7）
#
# 內含：ROS 2 Jazzy + 相機/GUI/ZMQ/gRPC + CAN（socketcan）+ torch/lerobot 整套依賴，供
#   - follower_data_collect_lerobot_gui.py --local（單機錄製）
#   - dual_arm_leader_follower_bridge_fixed.py（遙操作橋接，走 can0/can1 socketcan）
#   - openarm_smolvla_deploy/*（SmolVLA 部署 client / 本地 policy server）
#   - openarm_pi05_deploy/*（pi0.5 VLA 部署 client / 本地 policy server）
# 使用。CAN 介面 bringup 由 bridge 腳本自己跑 ip link（容器需 --privileged
# + --network host，run.sh 已設定；can/mttcan 核心模組由 host 載入）。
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
        iproute2 \
        can-utils \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages \
        pynput \
        dynamixel-sdk \
        grpcio \
        protobuf \
        python-can

# 部署 / 本地推論：torch（CUDA 13 sbsa wheel，支援 Thor sm_110）+ lerobot
#   - torch/torchvision 從 pytorch cu130 index 裝（PyPI 的 aarch64 wheel 對不上 CUDA 13）
#   - lerobot 版本跟桌機（0.4.4）對齊，[smolvla] extra 含 transformers/accelerate 等推論依賴
#   - lerobot 那步帶 extra-index-url，避免 pip 用 PyPI 的 torch 蓋掉 cu130 版
#   - 純錄製（ubuntu:24.04 base）也裝得起來，torch 只是跑不了 CUDA、體積較大
ARG TORCH_INDEX_URL=https://download.pytorch.org/whl/cu130
ARG LEROBOT_VERSION=0.4.4
RUN pip3 install --no-cache-dir --break-system-packages \
        --index-url ${TORCH_INDEX_URL} \
        "torch<2.11" "torchvision<0.26"
# packaging / numpy 是 apt 裝的（無 RECORD，pip 無法解除安裝），先用 --ignore-installed
# 蓋新版到 /usr/local（sys.path 優先），lerobot 那步才不會在 Attempting uninstall 炸掉
RUN pip3 install --no-cache-dir --break-system-packages --ignore-installed \
        "packaging>=24.2,<26" "numpy>=2,<2.3" \
    && pip3 install --no-cache-dir --break-system-packages \
        --extra-index-url ${TORCH_INDEX_URL} \
        "lerobot[smolvla]==${LEROBOT_VERSION}"

# pi0.5（pi05）推論：lerobot 0.4.4 官方 [pi] extra = patched transformers（git 分支
# fix/lerobot_openpi，內含 openpi 需要的 siglip/gemma/paligemma 修改 + check.py；
# PyPI wheel 帶不了 git 依賴，所以 pip install lerobot[pi] 拿不到，必須手動裝這支）。
#   - 分支基於 transformers 4.53.3，會蓋掉 smolvla extra 裝的 4.57.x —— pip 會警告
#     版本衝突，可忽略（smolvla 實際只需 >=4.50，4.53.3 可跑）。
#   - 用 tarball（鎖 commit）而非 git+…：不用裝 git、不抓完整 history，且 reproducible。
#   - scipy 版本跟 lerobot [pi] extra 對齊；sentencepiece 給 PaliGemma tokenizer 保險。
ARG PI_TRANSFORMERS_REF=dcddb970176382c0fcf4521b0c0e6fc15894dfe0
RUN pip3 install --no-cache-dir --break-system-packages \
        "scipy>=1.10.1,<1.15" \
        sentencepiece \
        "transformers @ https://github.com/huggingface/transformers/archive/${PI_TRANSFORMERS_REF}.tar.gz" \
    && python3 -c "from transformers.models.siglip import check; assert check.check_whether_transformers_replace_is_installed_correctly(), 'patched transformers 版本檢查失敗'; print('pi05 patched transformers OK:', __import__('transformers').__version__)"

# 進容器自動 source ROS
RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/%s/setup.bash\nexec "$@"\n' "${ROS_DISTRO}" \
        > /ros_entrypoint.sh \
    && chmod +x /ros_entrypoint.sh \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc

WORKDIR /workspace
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
