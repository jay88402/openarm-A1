#!/usr/bin/env bash
# 啟動「錄製伺服端」openarm_data/writer_server.py（ZMQ REP，桌機 GPU 編碼寫 LeRobotDataset）。
#
# 環境：lerobot310（lerobot 0.4.4）—— 已端到端驗證的寫入環境。
# 搭配：手臂機跑 ros2 run openarm_data collect_gui --server <本機IP>:5556。
#
# 用法：
#   ./start_writer_server.sh                              # 全用預設（bind 0.0.0.0:5556）
#   ./start_writer_server.sh <bind> <root> <repo_id>
#   BIND=127.0.0.1:5556 ./start_writer_server.sh          # 本機自測
set -euo pipefail

# ---- 可覆寫參數（位置參數 > 環境變數 > 預設）----
CONDA_ENV="${CONDA_ENV:-lerobot310}"
BIND="${1:-${BIND:-0.0.0.0:5556}}"
ROOT="${2:-${ROOT:-$HOME/follower_lerobot_dataset}}"
REPO_ID="${3:-${REPO_ID:-openarm/follower_dual}}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---- 啟動 conda 環境 ----
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "$CONDA_ENV"

# 桌機端不需要 ROS2；若環境被 source 過，清掉避免污染 python 模組路徑
unset PYTHONPATH AMENT_PREFIX_PATH PYTHONHOME 2>/dev/null || true

# writer_server 是 openarm_data 套件的一個模組（會 from openarm_data.common import ...）。
# 桌機端沒有 colcon overlay，所以把套件根目錄放上 PYTHONPATH，並以 -m 執行。
export PYTHONPATH="$SCRIPT_DIR"

echo "======================================================================"
echo "  錄製伺服端 openarm_data.writer_server（env=$CONDA_ENV，GPU 編碼）"
echo "  bind    = tcp://$BIND"
echo "  root    = $ROOT"
echo "  repo_id = $REPO_ID"
echo "  （同一 root 會自動續錄；Ctrl-C 會等佇列排空後 finalize）"
echo "======================================================================"

exec python -m openarm_data.writer_server \
  --bind "$BIND" \
  --root "$ROOT" \
  --repo-id "$REPO_ID"
