# OpenArm 單機錄製 / 遙操作 / 部署環境 — Jetson Thor（arm64, Ubuntu 24.04 / JetPack 7）
#
# 內含：ROS 2 Jazzy + 相機/GUI/ZMQ/gRPC + CAN（socketcan）+ torch/lerobot 整套依賴，供
#   - follower_data_collect_lerobot_gui.py --local（單機錄製）
#   - dual_arm_leader_follower_bridge_fixed.py（遙操作橋接，走 can0/can1 socketcan）
#   - openarm_deploy/*（SmolVLA 與 pi0.5 共用的部署 client）
#   - openarm_server/*（SmolVLA / pi0.5 policy server + pi0.5 就地 LoRA merge）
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
        python3-colcon-common-extensions \
        python3-setuptools \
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
    && python3 -m pip install --no-cache-dir --break-system-packages \
        pynput \
        dynamixel-sdk \
        grpcio \
        protobuf \
        python-can

# 部署 / 本地推論：torch（CUDA 13 sbsa wheel，支援 Thor sm_110）+ lerobot
#   - torch/torchvision 從 pytorch cu130 index 裝（PyPI 的 aarch64 wheel 對不上 CUDA 13）
#   - lerobot 釘 git main 的某個 commit（不是正式 release）：pi05_base 的前處理器用
#     `relative_actions_processor`，這名字只在 main 有；release ≤0.5.1 叫 `delta_actions_processor`，
#     對不上會 KeyError。用 GitHub tarball 釘 SHA：可重現、且不必在映像裡裝 git。
#     跟 Colab 訓練 notebook 用同一個 commit，訓練/部署版本才一致。
#   - [smolvla,pi] extra 帶標準 transformers（main 要求 5.4–5.6）+ accelerate 等推論依賴
#   - lerobot 那步帶 extra-index-url，避免 pip 用 PyPI 的 torch 蓋掉 cu130 版
#   - 純錄製（ubuntu:24.04 base）也裝得起來，torch 只是跑不了 CUDA、體積較大
ARG TORCH_INDEX_URL=https://download.pytorch.org/whl/cu130
# lerobot main HEAD（2026-07-04），第一批含 relative_actions_processor 的 commit
ARG LEROBOT_REF=192a0b92820dab7571602e4d77909d7f931b30f0
RUN python3 -m pip install --no-cache-dir --break-system-packages \
        --index-url ${TORCH_INDEX_URL} \
        "torch<2.11" "torchvision<0.26"
# packaging / numpy 是 apt 裝的（無 RECORD，pip 無法解除安裝），先用 --ignore-installed
# 蓋新版到 /usr/local（sys.path 優先），lerobot 那步才不會在 Attempting uninstall 炸掉
# peft：讓部署機能「就地 merge」LoRA adapter（ros2 run openarm_server pi05_merge_on_device），
# 推論本身不需要 peft。
RUN python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed \
        "packaging>=24.2,<26" "numpy>=2,<2.3" \
    && python3 -m pip install --no-cache-dir --break-system-packages \
        --extra-index-url ${TORCH_INDEX_URL} \
        "lerobot[smolvla,pi,dataset] @ https://github.com/huggingface/lerobot/archive/${LEROBOT_REF}.tar.gz" \
        sentencepiece

# pi0.5（pi05）推論：本 commit 的 [pi] extra = 標準 transformers（main 要求 5.4–5.6；openpi 需要的
# siglip/gemma/paligemma 修改已上游進 transformers 5.x），上面 [smolvla,pi] extra 已自動裝好，
# 不再需要 patched transformers 那一套（0.4.4 時的 fix/lerobot_openpi tarball + check.py 已移除）。
# sentencepiece 併在上面裝，給 PaliGemma slow tokenizer 保險。
# 驗證：關鍵是 relative_actions_processor 這個 registry 名字要在（release 版沒有）。
RUN python3 -c "import lerobot, transformers; import lerobot.processor.relative_action_processor; \
from lerobot.processor.pipeline import ProcessorStepRegistry as R; R.get('relative_actions_processor'); \
print('pi05 deps OK: lerobot', lerobot.__version__, '/ transformers', transformers.__version__, '/ relative_actions_processor registered')"

# 容器內使用者：直接沿用主機的 UID/GID
#   以前容器跑 root，寫到 bind mount 的錄製資料、colcon build/install、__pycache__、
#   HF 快取在主機上都變成 root:root，主機使用者改不動也刪不掉（entrypoint 事後 chown
#   只在啟動/結束各跑一次，容器還開著的期間仍然是 root）。
#   改成建一個 UID/GID 跟主機一致的使用者來跑，檔案「當下」就是主機使用者所有，
#   完全不需要 chown。root 權限（CAN ip link bringup、udev、apt/pip）走 NOPASSWD sudo：
#   容器是 --privileged，sudo 提上去的 root 一樣有完整 capability，
#   而 bridge.py 的 _sudo_prefix() 偵測到非 root 會自動加 sudo，不必改程式。
#   UID/GID 不是 1000 的話：build.sh 會帶 --build-arg 進來。
ARG HOST_UID=1000
ARG HOST_GID=1000
ARG HOST_USER=dev
RUN apt-get update && apt-get install -y --no-install-recommends sudo \
    && rm -rf /var/lib/apt/lists/* \
    # Ubuntu 24.04 base 內建的 ubuntu 使用者就佔著 UID 1000，先讓開
    && if getent passwd "${HOST_UID}" >/dev/null; then \
           userdel -r "$(getent passwd "${HOST_UID}" | cut -d: -f1)" 2>/dev/null || true; \
       fi \
    && if ! getent group "${HOST_GID}" >/dev/null; then \
           groupadd -g "${HOST_GID}" "${HOST_USER}"; \
       fi \
    && useradd -m -u "${HOST_UID}" -g "${HOST_GID}" -s /bin/bash "${HOST_USER}" \
    && echo "${HOST_USER} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${HOST_USER} \
    && chmod 0440 /etc/sudoers.d/${HOST_USER} \
    # /dev 直通進來的 serial（U2D2 /dev/ttyUSB*）、相機、GPIO 都靠 group 判權限
    && for g in dialout plugdev video audio i2c render; do \
           getent group "$g" >/dev/null || groupadd "$g"; \
           usermod -aG "$g" "${HOST_USER}"; \
       done

# 進容器自動 source ROS overlay
#   docker exec 進來的 shell 不會跑 ENTRYPOINT，所以 overlay 也要在 .bashrc source 一次。
#   overlay 路徑：run.sh 把 ros2_ws/ 掛成 /workspace → /workspace/install（新）；
#   舊佈局 /workspace/ros2_ws/install 也照認，兩種都相容。
COPY entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh \
    && for rc in /root/.bashrc "/home/${HOST_USER}/.bashrc"; do \
           echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> "$rc"; \
           echo 'for _ov in /workspace/install/setup.bash /workspace/ros2_ws/install/setup.bash; do [ -f "$_ov" ] && { source "$_ov"; break; }; done' >> "$rc"; \
       done

USER ${HOST_USER}
WORKDIR /workspace
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
