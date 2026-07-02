#!/usr/bin/env bash
# OpenArm 雙臂 — 純 LeRobot SmolVLA finetune（從 smolvla_base 起手）。
# 跑在 lerobot310 env。需先裝 smolvla 依賴：
#   conda activate lerobot310
#   pip install "transformers>=4.50" accelerate num2words
# 注意：--policy.pretrained_path 會從 HuggingFace 下載 smolvla_base + SmolVLM2 權重（需網路）。
set -e

DATASET_ROOT="${1:-$HOME/follower_lerobot_dataset}"
OUT_DIR="${2:-$HOME/ckpt/openarm_smolvla}"
REPO_ID="openarm/follower_dual"   # 對齊 collector Config.REPO_ID

lerobot-train \
  --policy.type=smolvla \
  --policy.pretrained_path=lerobot/smolvla_base \
  --policy.device=cuda \
  --dataset.repo_id="${REPO_ID}" \
  --dataset.root="${DATASET_ROOT}" \
  --batch_size=64 \
  --steps=20000 \
  --save_freq=5000 \
  --output_dir="${OUT_DIR}" \
  --job_name=openarm_smolvla \
  --wandb.enable=false

echo "完成 → ${OUT_DIR}/checkpoints/last/pretrained_model"
