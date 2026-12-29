# 版本紀錄

每一版在 `main` 上有一個對應的 tag（`A1-v1`、`A1-v2` …）。
切到某一版：`git checkout A1-v1`；回到最新版：`git checkout main`。

## A1-v2（進行中，`v2` 分支）

### 新增
- **主控 GUI**（`openarm_gui`）：第一頁依序連線硬體
  （leader 連線 → 零點檢查 → CAN 啟動 → CAN 連線），前一步沒通過，下一步不能按；
  全部正常才能進第二頁錄製。錄製頁有軟體急停、手臂與夾爪溫度、夾爪力矩。
- **bridge 除錯 GUI**（`bridge --gui`）：即時顯示溫度、錯誤碼、
  follower 與 leader 各關節角度（度）。
- **硬體辨識**（`identify_hardware`）：相機用遮鏡頭、CAN 用拔線來對應，
  存成每台機器自己的 `hardware_map.<主機名稱>.json`，解決 CAN 編號和相機順序會跳的問題。
- **多平台**：`docker/build.sh`、`docker/run.sh` 會自動判斷 Orin / Thor / 一般電腦（pc），
  也可以用 `PLATFORM=` 指定。筆電不用 Docker 也能跑 `--demo`。
- **部署文件**：`DEPLOY.md`、`ros2_ws/config/README.md`。

### 安全
- 軟體急停：手臂與夾爪停在原地，leader 停止發布；要現場按實體 E-STOP 斷電再復歸。
- 復歸時會先檢查 leader 和 follower 位置是否接近，避免手臂高速衝回原位置。
- 偵測到馬達突然失去動力時，進入保持狀態，要人工確認才能繼續。
- 指令逾時只鎖定一次目標，加上速度限制，避免跳動。
- leader 沒上電時，零點檢查不會再誤判為通過。
- 修正「復歸手臂」按鈕會順便解除急停的問題。

### 修正
- 夾爪超過約 70° 會不穩或讓 bridge 卡住：夾爪改用 PWM Limit（位址 36）與 Present Load（位址 126）。
- 手臂偶爾卡頓：控制迴圈改用即時優先權，並記錄週期時間。
- 切到錄製頁會 segfault、demo 模式 leader 沒數字。
- `openarm_data.common` 匯入失敗。
- Jetson 容器沒有 NVENC：影片編碼自動退回 h264 / libsvtav1，也可用 `OPENARM_VCODEC` 指定。
- Thor 容器 overlay 路徑錯誤（`/workspace/ros2_ws/install` 不存在）。

## A1-v1（2026-08-03，`main` 的 `e6ee0c8`）

第一版。ROS 2 套件結構、遙操作（leader / bridge / 夾爪）、
資料收集 GUI、SmolVLA / pi0.5 部署、Orin / Thor 容器。
