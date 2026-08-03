# OpenArm ROS2 — 遙操作、資料蒐集與 VLA 部署端

[OpenArm](https://github.com/enactic/openarm)（Enactic 開源雙臂機械臂）在**手臂機**上跑的整套
ROS2 堆疊：leader-follower 遙操作、LeRobot 資料蒐集、VLA 推論 client，以及跑這些東西的容器。

```
Leader 雙臂（Dynamixel）
        │  /arm_command(14) + /gripper_command(2)
        ▼
Follower 雙臂 + 夾爪（bridge 驅動）+ USB 相機
        ├──► 收資料 GUI ──► raw episodes ──► LeRobot 資料集
        └──◄ VLA client ◄── SmolVLA policy server（ZMQ，同機或 GPU 機）
                                RTC chunk-blending @20Hz
```

本 repo 自帶 **SmolVLA 與 pi0.5** 的 policy server（`openarm_server` 套件）以及 pi0.5 的
部署機就地 LoRA merge，所以單機部署（server 與手臂同一台）不必依賴其他 repo。訓練、
資料集離線工具與訓練端的 LoRA merge／開環評估留在 `old_main` 分支。

## 套件

| 套件 | 內容 |
|---|---|
| `openarm_teleop` | leader 發布器、leader→follower CAN bridge、夾爪節點、馬達監看、U2D2 udev 設定、夾爪零點校正 |
| `openarm_data` | 收資料 GUI（單機／雙機／pick-place 拆段）、任務登記表 `TASKS`、raw→LeRobot 轉檔 |
| `openarm_deploy` | 部署端 ZMQ client（SmolVLA 與 pi0.5 共用），共用 `arm_io.py` |
| `openarm_bringup` | launch 檔集中地（`teleop.launch.py`、`deploy_smolvla.launch.py`），本身無節點 |
| `openarm_server` | SmolVLA / pi0.5 推論 server（ZMQ 5555 / 5556）+ `norm_guard` + pi0.5 就地 LoRA merge。**非 ROS 節點**，只借 `ros2 run` 當啟動器 |

`openarm_server` 是唯一**不含 rclpy** 的套件：它不開 node、不收發 topic，純 ZMQ。
收進 colcon 只是為了能用 `ros2 run` 啟動，省得記路徑。

`openarm_deploy` 依賴 `openarm_data`：pickplace client 從 `TASKS` 讀語言指令，
確保部署字串與訓練資料一字不差。

## 容器（Jetson，arm64）

```bash
cd docker/thor && ./build.sh     # build（內含 ROS2 Jazzy + 相機 + CAN + colcon + lerobot 推論）
./run.sh                         # 進互動 bash；已在跑就自動 attach，開幾個終端都行
./run.sh <指令>                  # 直接在容器內跑一個指令
```

**Jetson Orin 用 `docker/orin/`**（共用 thor 的 Dockerfile，只換 base image）：

```bash
cd docker/orin && ./build.sh && ./run.sh
```

Thor 那顆映像的 base 是 CUDA 13，烙了 `NVIDIA_REQUIRE_CUDA=cuda>=13.0`；Orin 是
JetPack 6（540/570 系驅動）不滿足，`--runtime nvidia` 會在建 OCI spec 階段直接被拒，
症狀是 `./run.sh` 秒退無訊息。orin 版 base 換成 `ubuntu:24.04`（沒有那個烙印）、
且**絕不加 `--runtime nvidia`**。ROS 2 Jazzy 與 host 的 Ubuntu 22.04 無關，遙操作／
收資料／client 全部照常；**本機 GPU 推論在 Orin 上不支援**（JetPack 6 的 torch wheel 是
cp310/CUDA 12.6，對不上 24.04 的 python 3.12），推論改走跨機：GPU 機跑 policy server，
Orin 只跑 client。

- 掛載：repo → `/workspace`；另掛 `~/follower_raw_episodes`、`~/follower_lerobot_dataset`、
  `<repo>/checkpoints` → 容器內家目錄同名目錄。
- **檔案權限**：容器內的使用者跟主機同 UID/GID（`build.sh` build 時綁定），所以容器寫出的
  檔案（錄製資料、`colcon build` 產物、HF 快取）在主機上直接就是你的，可以直接編輯／刪除。
  容器內要 root 就用 `sudo`（已設 NOPASSWD）。**換一台主機或換帳號要重新 `./build.sh`。**
- CAN（`can0`/`can1`）靠 `--network host --privileged` 直通；bringup 由 bridge 節點自己做。
- **HF_TOKEN**：pi0.5 需要（gated paligemma），進容器前先 `export HF_TOKEN=hf_...`。
  SmolVLA 與純錄資料用不到。**token 一律走環境變數，不要寫進任何檔案。**

## 建置 overlay（容器內，只需做一次）

`ros2_ws/` 是 bind mount 進來的，build 一次之後 `install/` 留在主機上，重開容器不用再 build。

```bash
cd /workspace/ros2_ws && colcon build --symlink-install
source install/setup.bash        # 新開的終端由 .bashrc 自動 source
```

`--symlink-install` 讓 python 檔改完**免重 build**（改 `setup.py`／新增檔案才要重跑）。
沒 build 過的話 `ros2 run` 會找不到 `openarm_*`，entrypoint 會提醒。

## 遙操作

```bash
# 終端 1：leader（互動選單 → 選 7 開始發布。因為要 stdin，不進 launch）
./run.sh ros2 run openarm_teleop leader_publisher

# 終端 2：follower 側 bridge（自帶 CAN bringup）+ 夾爪
./run.sh ros2 launch openarm_bringup teleop.launch.py
```

想分開跑：`ros2 run openarm_teleop bridge`、`ros2 run openarm_teleop gripper_node`。

首次上機的硬體設定：`ros2 run openarm_teleop setup_u2d2_udev`（產生 `/dev/u2d2_leader`、
`/dev/u2d2_gripper` 固定 symlink）、`ros2 run openarm_teleop gripper_set_zero`（夾爪零點）。

## 收資料

任務導向：`OPENARM_TASK` 從 `openarm_data/common.py` 的 `TASKS` 登記表選任務（決定
raw/資料集路徑、repo_id、語言指令），**沒設就直接拒跑**。要用 `env` 前綴——`run.sh`
不轉發主機環境變數。

```bash
# 一般收資料（raw 落地本機，零編碼零網路）
./run.sh env OPENARM_TASK=red_can ros2 run openarm_data collect_gui --local

# pick/place 拆段版：一段連續實演自動切成兩個 episode
./run.sh env OPENARM_TASK=banana ros2 run openarm_data collect_pickplace_gui

# 轉檔成 LeRobot 資料集
./run.sh env OPENARM_TASK=red_can ros2 run openarm_data convert_raw_to_lerobot --right-only
```

拆段版操作（動作全程不中斷）：`S` 開始 → **抓穩的瞬間按一次 `SPACE`** 標 pick→place 邊界 →
`S` 停止 → `E` 存／`D` 丟棄。沒標 `SPACE` 的話 `E` 會拒存。

新任務直接在 `common.py` 的 `TASKS` 加一筆（現有：`yarn` / `red_can` / `greenpepper` / `banana`）。

### 雙機收資料（手臂機算力不夠時）

GUI 把 episode 以 JPEG 壓縮經 ZMQ 送到桌機，由桌機 GPU（NVENC）編碼寫入。桌機端
**不需要 ROS**，用 `ros2_ws/src/openarm_data/requirements-lerobot310.txt` 建 conda env：

```bash
# 桌機
./ros2_ws/src/openarm_data/start_writer_server.sh
# 手臂機
./run.sh env OPENARM_TASK=red_can ros2 run openarm_data collect_gui --server <桌機IP>:5556
```

兩種模式的相機處理與資料語義完全一致，產出的資料集等價。

## VLA 部署

server 不是 ROS 節點，但一樣用 `ros2 run` 起，跟其他東西一致：

```bash
# 單機（server 與手臂同在 thor 容器），終端 1：
./run.sh ros2 run openarm_server smolvla_policy_server \
  --ckpt ~/checkpoints/20000/pretrained_model --port 5555 --device cuda

# pi0.5 ckpt（同一支 server，預設 port 5556）：
./run.sh ros2 run openarm_server pi05_policy_server \
  --ckpt ~/checkpoints/pi05/030000_merged --port 5556 --device cuda
```

policy 類型由 ckpt 的 config 決定，兩個 entry point 只差預設 port；維度也跟著 ckpt 走
（雙臂 16 / 右臂-only 8），啟動時會印 `state 維度 = ? ，action 維度 = ?`，對不上就是 ckpt 拿錯。

pi0.5 的 ckpt 若是 LoRA adapter 要**先 merge**（`PI05Policy.from_pretrained` 不吃 adapter）。
訓練端只上傳 adapter 的話，在部署機就地 merge（映像已含 peft，需 `HF_TOKEN` 與 ~14GB base）：

```bash
./run.sh ros2 run openarm_server pi05_merge_on_device \
  --adapter freshpapaa/pi05_openarm_adapter --out ~/checkpoints/pi05_greenpepper
```

訓練端 merge 完整包上傳的做法（`merge_lora.py`）留在 `old_main` 分支。
**pi0.5 完整部署流程、gated paligemma、版本釘選與踩雷：`ros2_ws/src/openarm_server/PI05_DEPLOY.md`。**

容器內 lerobot 裝在系統 python3、與 ROS 同一個 python，所以 source 過 ROS 不影響推論。

**裸機 GPU 機**（conda env，不該 source ROS）沒有 colcon overlay，改用腳本——
它會先把 ROS 環境變數清乾淨，並處理 Thor 的 cuBLAS 版本衝突：

```bash
./ros2_ws/src/openarm_server/start_inference_server.sh <ckpt>
```

終端 2 —— bridge + 夾爪 + client 一次起（leader 發布器「不要」跑）：

```bash
./run.sh ros2 launch openarm_bringup deploy_smolvla.launch.py \
  server:=127.0.0.1:5555 \
  task:="pick up the green pepper and place it in the box"
# dry-run 確認 θ 合理後加 execute:=true
```

launch 參數：`server:=` `task:=` `execute:=`（預設 false，只推論不送命令）
`right_only:=`（預設 true）`pickplace:=`（兩段式互動 client）`monitor:=`（相機預覽）
`arms:=false`（bridge／夾爪已在別的終端跑）。

只要 client：

```bash
./run.sh ros2 run openarm_deploy smolvla_client \
  --server 127.0.0.1:5555 --right-only --task "..."
```

pi0.5 走同一支 client，只是換 port（5556）；`--right-only` 要與 server 載入的 ckpt 維度一致，
不一致時 server 會直接回錯（不會靜靜地送錯指令給馬達）。

### pick/place 分段互動版

`pickplace:=true` — 任務由選單選（讀 `TASKS`），夾取完成後 **hold 住等使用者決定何時放置**。
流程：`選單 →(選任務) PICK →(偵測夾取完成) HOLD →(按 p) PLACE →(放完) 選單`；
HOLD 時 `p` 放置 / `r` 重夾 / `q` 回選單，PICK 時 `h` 手動強制 HOLD。

## 資料語義（關鍵約束）

- canonical 16 維 = `[左7臂, 左夾(7), 右7臂, 右夾(15)]`；**右臂-only 8 維 = canonical [8:16]**。
- `observation.state` = follower 關節**實測** position（`/follower_*_state`）。
- `action` = leader 的**原始關節指令**（`/arm_command` + `/gripper_command`，真實關節角 rad）。
  ⚠️ 不要用 bridge 的 `/follower_*_command`（含馬達 scale 的內部編碼值）當 action。
- **fps = 20**（`CONTROL_HZ` = 收資料 `TARGET_FPS`，兩邊必須一致——action 是絕對關節角，
  不一致等於把動作放快/放慢）。
- task 字串部署時要與資料集**一字不差**。兩段式：`pick up the {...}` ／ `place the {...} in the box`；
  一段式舊 ckpt：`pick up the {...} and place it in the box`。兩種措辭**不可混用**。
- ⚠️ **夾爪號誌反直覺**：`0 rad = 全合、-1.047 rad = 全開`（越負越開，見 `gripper_node.py`
  的 `RIGHT_GRIPPER_RANGE_DEG = (0, -60)`）。夾著物件時停在 -0.16 ~ -0.43，空夾/靜止才是 0.00 ~ -0.06。

## 相機

- USB 相機統一 **640×480、MJPG**（必須 MJPG，YUYV 會超出 USB 2.0 頻寬）。
- **side 相機**以原生 1920×1080 擷取後 letterbox 成 640×480 並旋轉 180°（直接要 4:3 或 720p
  都會被韌體裁掉視野）。收資料端與部署端（`openarm_deploy/arm_io.py`）處理完全一致。
- 裝置路徑走 v4l by-path，設定在 `Cfg.USB_CAMERAS`；Jetson Thor 上 side 必須插 root port 2
  （同 hub 三台會餓死第三台）。

## 踩雷索引

| 症狀 | 原因 | 解法 |
|---|---|---|
| Orin 上 `./run.sh` 秒退無訊息 | 拿 thor 映像（CUDA 13 base）配 `--runtime nvidia`，驅動不滿足 `cuda>=13.0` | 改用 `docker/orin/`（ubuntu:24.04 base、不掛 GPU） |
| `ros2 run` 找不到 `openarm_*` | overlay 沒 build | `cd /workspace/ros2_ws && colcon build --symlink-install` |
| 相機抓不到 | Jetson 的 `/dev/v4l/by-path` 與開發機不同 | 改 `openarm_deploy/arm_io.py` 的 `Cfg.USB_CAMERAS` |
| client 連不上 / timeout | 防火牆沒放 5555/5556、IP 錯、server 未起 | 開 port、確認 GPU 機 IP、先確認 server 已 listening |
| 收資料直接拒跑 | 沒設 `OPENARM_TASK`（刻意設計） | `env OPENARM_TASK=<任務>` 前綴，或到 `TASKS` 新增任務 |
| `pad_token_id ... got 128002` 警告 | transformers 5.x 與 SmolVLM tokenizer 小衝突 | 可忽略（能跑） |
| pi0.5 載入 processor `KeyError` | release ≤0.5.1 註冊名叫 `delta_` | 訓練與部署都釘 lerobot commit `192a0b92`（Dockerfile 已釘並自檢） |
