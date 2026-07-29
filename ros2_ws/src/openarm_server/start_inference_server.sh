#!/usr/bin/env bash
# 啟動「推論伺服端」policy_server.py（ZMQ REP，ckpt 在本機、GPU 推論）。
# SmolVLA / pi0.5 共用——policy 類型由 ckpt 的 config 決定，這支腳本不用改。
#
# 環境：lerobot（0.5.2）—— 實測只有這個 env 能跑 smolvla 推論
#        （lerobot310 缺 transformers，會 import 失敗）。
#        pi0.5 另需 patched transformers 4.53.3（fix/lerobot_openpi 分支）。
# 搭配：手臂機跑 ros2 run openarm_deploy smolvla_client --server <本機IP>:5555。
#
# 用法：
#   ./start_inference_server.sh                         # 全用預設
#   ./start_inference_server.sh <ckpt> <host> <port> <device>
#   CKPT=/path ./start_inference_server.sh              # 用環境變數覆寫
#   ./start_inference_server.sh <pi05_ckpt> 0.0.0.0 5556   # pi0.5 慣例用 5556
set -euo pipefail

# ---- 可覆寫參數（位置參數 > 環境變數 > 預設）----
CONDA_ENV="${CONDA_ENV:-lerobot}"
CKPT="${1:-${CKPT:-./ckpt/020000/pretrained_model}}"
HOST="${2:-${HOST:-0.0.0.0}}"
PORT="${3:-${PORT:-5555}}"
DEVICE="${4:-${DEVICE:-cuda}}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---- 啟動 conda 環境（桌機用；docker/thor 容器內沒有 conda → 自動略過）----
if [[ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]]; then
  source "$HOME/miniconda3/etc/profile.d/conda.sh"
  conda activate "$CONDA_ENV"
else
  echo "[env] 找不到 conda（容器內？），用系統 python3"
fi

# ROS2 若被 source 過會污染這個 python 的模組路徑，推論端不需要 ROS2 → 清掉保險
#   （容器內兩邊都是系統 python3，其實無害；這行是為裸機 conda env 的情境）
unset PYTHONPATH AMENT_PREFIX_PATH PYTHONHOME 2>/dev/null || true

# policy_server 是 openarm_server 套件的模組（from openarm_server.norm_guard import ...）。
# 這條路徑不吃 colcon overlay（上面剛把 PYTHONPATH 清掉），所以自己把套件根目錄補回去。
export PYTHONPATH="$SCRIPT_DIR"

# Thor 容器：base 映像的 LD_LIBRARY_PATH 把系統 CUDA 的 libcublas（13.0）排在前面，
# 蓋掉 torch cu130 wheel 依賴的 pip 版 cuBLAS（nvidia/cu13/lib, 13.1）→ 推論第一個
# matmul 就炸 CUBLAS_STATUS_NOT_INITIALIZED / INVALID_VALUE。把 pip 版排到最前面。
# （鎖定「真的含 libcublasLt」的目錄；cu* 會誤中 cusparselt —— 與 pi05 版腳本同款修正）
NV_PIP_LIB="$(python3 - <<'EOF'
import glob, os
try:
    import nvidia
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
if [[ ! -e "$CKPT/model.safetensors" ]]; then
  echo "✗ 找不到權重：$CKPT/model.safetensors"
  exit 1
fi

echo "======================================================================"
echo "  推論伺服端 policy_server（env=$CONDA_ENV）"
echo "  ckpt   = $CKPT"
echo "  listen = tcp://$HOST:$PORT   device=$DEVICE"
echo "======================================================================"

exec python3 -m openarm_server.policy_server \
  --ckpt "$CKPT" \
  --host "$HOST" \
  --port "$PORT" \
  --device "$DEVICE"
