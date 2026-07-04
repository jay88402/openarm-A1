#!/usr/bin/env bash
# 啟動「推論伺服端」pi05_policy_server.py（ZMQ REP，ckpt 在本機、GPU 推論）。
# 對照 openarm_smolvla_deploy/start_inference_server.sh，差異：
#   - policy = pi0.5（PI05Policy），預設 port 5556（跟 smolvla 5555 可同機並存）
#   - conda 改為「有設 CONDA_ENV 才啟動」：docker/thor 容器內用系統 python3，不需 conda
#
# 用法：
#   ./start_inference_server.sh                         # 全用預設
#   ./start_inference_server.sh <ckpt> <host> <port> <device>
#   CKPT=/path ./start_inference_server.sh              # 用環境變數覆寫
#   CONDA_ENV=lerobot ./start_inference_server.sh       # 裸機 GPU 桌機（conda env）
set -euo pipefail

# ---- 可覆寫參數（位置參數 > 環境變數 > 預設）----
CONDA_ENV="${CONDA_ENV:-}"
CKPT="${1:-${CKPT:-/root/checkpoints/pi05/pretrained_model}}"
HOST="${2:-${HOST:-0.0.0.0}}"
PORT="${3:-${PORT:-5556}}"
DEVICE="${4:-${DEVICE:-cuda}}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---- conda（僅裸機需要；docker 容器內 CONDA_ENV 留空即可）----
if [[ -n "$CONDA_ENV" ]]; then
  source "$HOME/miniconda3/etc/profile.d/conda.sh"
  conda activate "$CONDA_ENV"
fi

# ROS2 若被 source 過會污染這個 python 的模組路徑，推論端不需要 ROS2 → 清掉保險
unset PYTHONPATH AMENT_PREFIX_PATH PYTHONHOME 2>/dev/null || true

# ---- 前置檢查 ----
if [[ ! -e "$CKPT/model.safetensors" ]]; then
  echo "✗ 找不到權重：$CKPT/model.safetensors"
  echo "  docker/thor：把 checkpoint 放到主機 ~/checkpoints/（容器內 /root/checkpoints/）"
  echo "  或：CKPT=/path/to/pretrained_model $0"
  exit 1
fi
# pi05 需要 patched transformers（4.53.3, fix/lerobot_openpi），一般 PyPI 版會炸
python3 - <<'EOF'
try:
    from transformers.models.siglip import check
    assert check.check_whether_transformers_replace_is_installed_correctly()
except Exception:
    raise SystemExit(
        "✗ transformers 不是 pi05 用的 patched 版（需 git 分支 fix/lerobot_openpi, 4.53.3）。\n"
        "  docker/thor 映像請重新 build；裸機請：pip install "
        '"transformers @ git+https://github.com/huggingface/transformers.git@fix/lerobot_openpi"')
EOF

echo "======================================================================"
echo "  推論伺服端 pi05_policy_server（CONDA_ENV=${CONDA_ENV:-系統python}）"
echo "  ckpt   = $CKPT"
echo "  listen = tcp://$HOST:$PORT   device=$DEVICE"
echo "======================================================================"

exec python3 -u "$SCRIPT_DIR/pi05_policy_server.py" \
  --ckpt "$CKPT" \
  --host "$HOST" \
  --port "$PORT" \
  --device "$DEVICE"
