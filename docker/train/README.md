# OpenArm pi0.5 LoRA 訓練環境（x86_64 + NVIDIA GPU）

給借用的訓練機用的**訓練專用** Docker（Intel CPU + RTX PRO 6000 ×2 等）。只裝訓練需要的東西
（lerobot + peft + torch），不含 ROS/相機。跟 `../thor/`（arm64 部署）分開。

## 主機需求（給出借者）

- NVIDIA 驅動夠新：**RTX PRO 6000 是 Blackwell，需 CUDA 12.8+ → 驅動約 r570+**。
  用 `nvidia-smi` 看右上角 CUDA Version；若 < 12.8，見下面「換 CUDA 版本」。
- 已裝 `nvidia-container-toolkit`（`docker run --gpus` 能用）。
- 硬碟：base image + torch + lerobot 約需 12–15GB（base 用 CUDA **runtime**，torch 自帶 cudnn，不裝多餘的 cudnn-runtime）。

## 1) Build

```bash
cd docker/train
./build.sh
```

build 尾端會自檢：印出 `OK: lerobot 0.5.x | torch 2.x`（`relative_actions_processor` 有註冊才算版本對）。

### 換 CUDA 版本（若驅動需要 CUDA 13，或 sm_120 報錯）
```bash
./build.sh --build-arg CUDA_TAG=13.0.0-runtime-ubuntu22.04 \
           --build-arg TORCH_INDEX_URL=https://download.pytorch.org/whl/cu130
```

## 2) HF token（必要）

pi0.5 會 tokenize **gated** 的 `google/paligemma-3b-pt-224`，容器要有授權 token：

1. 用的 HF 帳號先到 https://huggingface.co/google/paligemma-3b-pt-224 按同意（秒過）。
2. `export HF_TOKEN=hf_...`（run.sh 會帶進容器，**不寫死在檔案**）。

## 3) 跑訓練

```bash
export HF_TOKEN=hf_...
cd docker/train
./run.sh lerobot-train \
  --policy.type=pi05 \
  --policy.pretrained_path=lerobot/pi05_base \
  --dataset.repo_id=freshpapaa/iclab_openarm_pick_up_greenpipper \
  --peft.method_type=LORA --peft.r=16 \
  --batch_size=32 --steps=30000 \
  --policy.dtype=bfloat16 \
  --policy.gradient_checkpointing=false \
  --policy.device=cuda \
  --output_dir=/workspace/outputs/pi05_greenpepper \
  --job_name=pi05_lora_openarm --save_freq=2000 \
  --policy.push_to_hub=false --wandb.enable=false \
  --policy.scheduler_decay_steps=30000
```

checkpoint 會存到 host 的 `~/openarm_train_out/pi05_greenpepper/`（`OUTPUT_DIR` 可覆寫）。

### RTX PRO 6000 有 96GB，別客氣
- Colab A100 40GB 只能 batch 8；這裡 **batch 32–64、關 gradient_checkpointing** 輕鬆跑，快很多。
- 只用一張卡：`GPUS='"device=0"' ./run.sh ...`。兩張卡的分散式訓練 lerobot 需另接 accelerate，
  單卡對 pi0.5 LoRA 已綽綽有餘，建議先單卡。

## 4) 之後：merge + 部署

訓完的是 LoRA adapter，要 merge 成一般 checkpoint 才能在 Thor 部署（部署容器沒 peft）：
見 `../../openarm_pi05_deploy/merge_lora.py` 與 `部署指南.md`。

## 版本備忘

- lerobot：git main `192a0b92`（**跟 Thor 部署、Colab 同一個 commit**，checkpoint 才通用）
- torch：cu128（Blackwell sm_120）；transformers 由 `[pi]` extra 自動帶（5.4–5.6）
