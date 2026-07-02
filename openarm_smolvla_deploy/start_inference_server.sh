#!/usr/bin/env bash
# 啟動「推論伺服端」smolvla_policy_server.py（ZMQ REP，ckpt 在本機、GPU 推論）。
#
# 環境：lerobot（0.5.2）—— 實測只有這個 env 能跑 smolvla 推論
#        （lerobot310 缺 transformers，會 import 失敗）。
# 搭配：ROS2 那台跑 openarm_zmq_ros2_client.py --server <本機IP>:5555。
#
# 用法：
#   ./start_inference_server.sh                         # 全用預設
#   ./start_inference_server.sh <ckpt> <host> <port> <device>
#   CKPT=/path ./start_inference_server.sh              # 用環境變數覆寫
set -euo pipefail

# ---- 可覆寫參數（位置參數 > 環境變數 > 預設）----
CONDA_ENV="${CONDA_ENV:-lerobot}"
CKPT="${1:-${CKPT:-/home/hungyu/openarm/checkpoint/018000/pretrained_model}}"
HOST="${2:-${HOST:-0.0.0.0}}"
PORT="${3:-${PORT:-5555}}"
DEVICE="${4:-${DEVICE:-cuda}}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---- 啟動 conda 環境 ----
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "$CONDA_ENV"

# ROS2 若被 source 過會污染這個 python 的模組路徑，推論端不需要 ROS2 → 清掉保險
unset PYTHONPATH AMENT_PREFIX_PATH PYTHONHOME 2>/dev/null || true

# ---- 前置檢查 ----
if [[ ! -e "$CKPT/model.safetensors" ]]; then
  echo "✗ 找不到權重：$CKPT/model.safetensors"
  echo "  已知完整 checkpoint：/home/hungyu/openarm/checkpoint/018000/pretrained_model"
  exit 1
fi

echo "======================================================================"
echo "  推論伺服端 smolvla_policy_server（env=$CONDA_ENV）"
echo "  ckpt   = $CKPT"
echo "  listen = tcp://$HOST:$PORT   device=$DEVICE"
echo "======================================================================"

exec python "$SCRIPT_DIR/smolvla_policy_server.py" \
  --ckpt "$CKPT" \
  --host "$HOST" \
  --port "$PORT" \
  --device "$DEVICE"
