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
# <ckpt> 可為本地目錄（含 model.safetensors）或 HF hub repo id（org/name，
# 自動下載到 /root/.cache/huggingface 快取；run.sh 已掛載到主機持久化）。
set -euo pipefail

# ---- 可覆寫參數（位置參數 > 環境變數 > 預設）----
CONDA_ENV="${CONDA_ENV:-}"
CKPT="${1:-${CKPT:-freshpapaa/pi05_lora_openarm_greenpepper}}"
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

# Thor 容器：base 映像的 LD_LIBRARY_PATH 把系統 CUDA 的 libcublas（13.0）排在前面，
# 蓋掉 torch cu130 wheel 依賴的 pip 版 cuBLAS（nvidia/cu13/lib, 13.1）→ 推論第一個
# matmul 就炸 CUBLAS_STATUS_NOT_INITIALIZED / INVALID_VALUE。把 pip 版排到最前面。
NV_PIP_LIB="$(python3 - <<'EOF'
import glob, os
try:
    import nvidia
    # 鎖定「真的含 libcublasLt」的目錄（cu13/lib）；cu* 會誤中 cusparselt 等其他套件
    hits = sorted(sum((glob.glob(os.path.join(p, "cu*", "lib", "libcublasLt.so*"))
                       for p in nvidia.__path__), []))
    if hits:
        print(os.path.dirname(hits[0]))
except ImportError:
    pass
EOF
)"
if [[ -n "$NV_PIP_LIB" ]]; then
  export LD_LIBRARY_PATH="${NV_PIP_LIB}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
fi

# ---- 前置檢查 ----
# 本地路徑（/ 或 ./ 開頭、或已存在的目錄）→ 檢查 model.safetensors；其餘視為 HF hub repo id
if [[ "$CKPT" == /* || "$CKPT" == ./* || -d "$CKPT" ]]; then
  if [[ ! -e "$CKPT/model.safetensors" ]]; then
    echo "✗ 找不到權重：$CKPT/model.safetensors"
    echo "  docker/thor：把 checkpoint 放到 repo 內 checkpoints/（容器內 /root/checkpoints/）"
    echo "  或給 HF hub repo id：$0 org/model_name"
    exit 1
  fi
else
  echo "→ CKPT 非本地路徑，視為 HF hub repo id：$CKPT（用快取或自動下載）"
fi
# pi05 需要 lerobot main（relative_actions_processor 只在 main 有；release ≤0.5.1 會 KeyError）
# + 標準 transformers 5.x（舊 patched 4.53.3 方案已淘汰，見 docker/thor/Dockerfile）
python3 - <<'EOF'
try:
    import lerobot.processor.relative_action_processor  # noqa: F401
    from lerobot.processor.pipeline import ProcessorStepRegistry as R
    R.get("relative_actions_processor")
except Exception as e:
    raise SystemExit(
        "✗ lerobot 缺 relative_actions_processor（pi05 前處理需要 lerobot main，"
        f"release ≤0.5.1 沒有）：{e!r}\n  docker/thor 映像請重新 build。")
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
