#!/usr/bin/env bash
# 方案 C — 官方 LeRobot async 推論伺服器（gRPC, robot-agnostic）。
# 模型由「client 的 RemotePolicyConfig」指定並載入（pretrained 路徑從 client 傳來），
# 所以這支不帶 --ckpt：它只是個通用 policy server。
#
# 依賴：需 grpcio（本機未裝）：
#   conda activate lerobot310 && pip install grpcio
set -e
HOST="${1:-0.0.0.0}"
PORT="${2:-8080}"
FPS="${3:-30}"

python -m lerobot.async_inference.policy_server \
  --host="${HOST}" \
  --port="${PORT}" \
  --fps="${FPS}" \
  --inference_latency=0.033 \
  --obs_queue_timeout=2
