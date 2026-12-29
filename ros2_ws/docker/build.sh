#!/usr/bin/env bash
# 建置 OpenArm 容器映像 —— 自動判斷平台（Thor / Orin / 一般電腦）。
#
#   ./build.sh                    # 自動偵測
#   PLATFORM=pc ./build.sh        # 強制指定（thor / orin / pc）
#   ./build.sh --no-cache         # 其餘參數原樣傳給 docker build
#
# 實際工作由 docker/<平台>/build.sh 完成，這裡只負責選對的那一個。
# 映像名稱依平台區分（openarm-thor / openarm-orin / openarm-pc），
# 同一台機器上切換平台不會互相覆蓋。
#
# ⚠ 映像要在「要跑它的那台機器上」build：Jetson 是 arm64、筆電通常是 amd64，
#   而且映像會烙入 build 者的帳號 UID/GID，不能隨便拷到別台。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=platform.sh
source "${SCRIPT_DIR}/platform.sh"

P="$(detect_platform)"
echo "==> 平台：${P}（不對的話用 PLATFORM=thor|orin|pc 覆寫）"
exec "${SCRIPT_DIR}/${P}/build.sh" "$@"
