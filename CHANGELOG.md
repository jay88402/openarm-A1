# 版本紀錄

每一版在 `main` 上有一個對應的 tag（`A1-v1`、`A1-v2` …）。
切到某一版：`git checkout A1-v1`；回到最新版：`git checkout main`。

## A1-v3（進行中，`v3` 分支）

### 新增
- **GUI 第三頁「設定 / 硬體」**：隨時可以進，要密碼。離開這一頁或 5 分鐘沒操作自動上鎖，
  連續輸錯 5 次暫停 30 秒。有節點在執行時只能看不能改。
  - Bypass：只用左臂或右臂、不用夾爪、相機可缺。
  - 安全參數：零位容差、對位容差、指令逾時、速度上限、接合速度上限。
  - 夾爪參數：PWM 上限、負載門檻、過載凍結開關。
  - 裝置對應：直接選左右臂 CAN 和三支相機，寫入 `hardware_map.<主機名稱>.json`。
  - 硬體狀態：節點、leader、手臂各關節（狀態碼、角度、溫度）、夾爪、CAN、相機、U2D2。
- 設定存在 `config/gui_settings.<主機名稱>.json`，啟動節點時用環境變數帶入。
- 有 bypass 或參數不是預設值時，視窗上方一直顯示警示列；錄製頁也有 bypass 警示。
- **bridge 單臂模式**：`OPENARM_ARMS=left|right`，只開那一側的 CAN。
  新增環境變數 `OPENARM_MATCH_TOL`、`OPENARM_MAX_SPEED`、`OPENARM_ENGAGE_SPEED`、
  `OPENARM_CAN_LEFT`、`OPENARM_CAN_RIGHT`。沒設時行為跟 v2 一樣。

### 修改
- 「把目前姿態設為零點」按鈕加大、改成黃色，leader 連上但零位還沒通過時會閃爍。
- 錄製頁的 R / S / D 快捷鍵在輸入框裡打字時不會觸發。
- bypass 時錄製不會因為少一側資料而整幀丟掉：略過的手臂和夾爪補 0，沒接的相機存黑畫面，
  資料集欄位跟雙臂時一樣。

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
