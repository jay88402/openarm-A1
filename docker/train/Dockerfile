# OpenArm pi0.5 LoRA —— x86_64 訓練環境（給借用的訓練機：Intel CPU + RTX PRO 6000 ×2）
#
# 「訓練專用」精簡映像，跟 docker/thor（arm64 部署）完全分開：
#   - 只裝 lerobot(釘 192a0b92) + peft + torch，不含 ROS / 相機 / CAN。
#   - lerobot commit 跟 Thor 部署、Colab 訓練「同一個」，checkpoint 才能在 Thor 載。
#
# 瘦身重點：
#   - base 用 CUDA *runtime*（非 cudnn）：torch 的 cu128 wheel 自帶 cudnn/cublas/cudart
#     （site-packages 裡的 nvidia-*-cu12），base 再放一份 cudnn 是多餘的 ~1.5–2GB，torch 也不會去用。
#     runtime 是 cudnn-runtime 的子集（少的就只有 cudnn），行為一樣、只是變小。
#   - torchao 在「同一層」移除才會真的變小（分開一個 RUN uninstall 只多一層 whiteout、反而更大）。
#
# 硬體/驅動需求（RTX PRO 6000 = Blackwell, sm_120）：需 CUDA 12.8+、驅動 r570+、
#   host 裝 nvidia-container-toolkit。驅動需 CUDA 13 時見 build.sh 的 CUDA_TAG/TORCH_INDEX_URL。
#
# Build:  ./build.sh
# Run:    HF_TOKEN=hf_... ./run.sh

ARG CUDA_TAG=12.8.0-runtime-ubuntu24.04
FROM nvidia/cuda:${CUDA_TAG}

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    HF_HOME=/root/.cache/huggingface \
    PIP_NO_CACHE_DIR=1

ARG TORCH_INDEX_URL=https://download.pytorch.org/whl/cu128
ARG LEROBOT_REF=192a0b92820dab7571602e4d77909d7f931b30f0

# 系統依賴：ffmpeg 給 lerobot 解 dataset 影片；git 給 HF/VCS 相依；
#   build-essential/python3-dev 給少數需從原始碼編的相依（含 torch.compile/triton 執行期編譯）。
#   base 必須是 ubuntu24.04：lerobot(此 SHA) 的 requires-python 是 >=3.12，22.04 只有 3.10 會裝不起來。
#   不升級 pip：24.04 內建 pip 24 已認得 --break-system-packages，而它是 dpkg 裝的、沒有 RECORD，
#   `pip install -U pip` 會因為無法解除安裝自己而失敗。
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-pip python3-dev \
        git ffmpeg build-essential ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# PyTorch（Blackwell / sm_120 需 cu128 以上的 x86_64 wheel）——獨立一層，很少變動、build cache 可重用
RUN python3 -m pip install --break-system-packages \
        --index-url ${TORCH_INDEX_URL} \
        "torch>=2.7,<2.12" torchvision

# lerobot(釘 SHA) + peft(LoRA) + sentencepiece
#   - extra-index-url 避免 pip 用 PyPI 的 torch 蓋掉上面的 cu128 版
#   - torchao：若相依把舊版拉進來，peft 的 torchao dispatcher 對 <0.16 會 ImportError → 同層移掉
#     （{ … || true; } 只讓「沒裝 torchao」不算失敗，lerobot 本身裝失敗仍會讓 build 中止）
RUN python3 -m pip install --break-system-packages \
        --extra-index-url ${TORCH_INDEX_URL} \
        "lerobot[smolvla,pi,dataset] @ https://github.com/huggingface/lerobot/archive/${LEROBOT_REF}.tar.gz" \
        "peft>=0.18.0,<1.0.0" sentencepiece \
    && { python3 -m pip uninstall -y torchao || true; }

# 自檢：版本對（relative_actions_processor 有註冊才是對的 commit）
RUN python3 -c "import lerobot, torch; import lerobot.processor.relative_action_processor; \
from lerobot.processor.pipeline import ProcessorStepRegistry as R; R.get('relative_actions_processor'); \
print('OK: lerobot', lerobot.__version__, '| torch', torch.__version__)"

WORKDIR /workspace
CMD ["bash"]
