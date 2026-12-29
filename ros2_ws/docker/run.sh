#!/usr/bin/env bash
# 啟動 OpenArm 容器 —— 自動判斷平台（Thor / Orin / 一般電腦）。
#
#   ./run.sh                                  # 進互動 bash；已在跑就 attach
#   ./run.sh python3 src/openarm_teleop/openarm_teleop/openarm_gui.py --demo
#   PLATFORM=pc ./run.sh                      # 強制指定（thor / orin / pc）
#
# 實際工作由 docker/<平台>/run.sh 完成。三個平台共通的設定：
#   /workspace                = 主機上的 ros2_ws/
#   OPENARM_CONFIG_DIR        = /workspace/config（每台主機一份 hardware_map、udev 規則）
#   ROS 只在本機探索           = 同一個區網的多台手臂機不會互相收到 topic
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=platform.sh
source "${SCRIPT_DIR}/platform.sh"

P="$(detect_platform)"
echo "==> 平台：${P}（不對的話用 PLATFORM=thor|orin|pc 覆寫）" >&2
exec "${SCRIPT_DIR}/${P}/run.sh" "$@"
