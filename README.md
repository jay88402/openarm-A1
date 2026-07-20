# OpenArm 雙臂 VLA — 遙操作、資料蒐集與 VLA 部署（SmolVLA / pi0.5）

在 [OpenArm](https://github.com/enactic/openarm)（Enactic 開源雙臂機械臂）上，以 leader-follower 遙操作蒐集
LeRobot 資料集，finetune VLA（**SmolVLA** / **pi0.5**），並部署回實體手臂。

```
Leader 雙臂（Dynamixel）遙操作
        │  /arm_command(14) + /gripper_command(2)
        ▼
Follower 雙臂 + 夾爪（bridge 驅動）+ USB 相機 ×3
        │  收資料 GUI（raw episodes）→ convert_raw_to_lerobot
        ▼
LeRobot 資料集
  主線：右臂-only 8 維、pick/place 兩段式 6 task
        （openarm_3task_right_2phase，1096 集 = 舊集拆分 596 + 0715 新收 500，
          相機 right_gripper + side，fps 20）
  舊線：一段式 3 task（openarm_3task_right）、雙臂 16 維（相機 ×3）
        │  docker/train（lerobot-train）或 Colab
        ▼
VLA checkpoint（SmolVLA / pi0.5）
        │  policy server（GPU，無 ROS）× ROS2 client（手臂機），ZMQ 或 openpi websocket
        ▼
實機推論（RTC chunk-blending @20Hz）
```

## Repo 結構

手臂機上跑的東西（遙操作／收資料／部署 client）都是 **ROS2 套件**，放在 `ros2_ws/src/`，
用 `ros2 run` / `ros2 launch` 啟動。GPU 機上跑的 policy server 與離線工具**刻意不進 colcon**
（訓練機沒有 ROS），維持純 python 腳本。

| 路徑 | 內容 |
|---|---|
| [`ros2_ws/src/openarm_teleop/`](ros2_ws/src/openarm_teleop/) | **ROS2 套件**：leader 發布器、leader→follower CAN bridge、夾爪節點、馬達監看（[README](ros2_ws/src/openarm_teleop/README.md)） |
| [`ros2_ws/src/openarm_data/`](ros2_ws/src/openarm_data/) | **ROS2 套件**：收資料 GUI（單機／雙機／pick-place 拆段）、任務登記表 `TASKS`、raw→LeRobot 轉檔（[HOWTO](ros2_ws/src/openarm_data/HOWTO_雙機收資料.md)） |
| [`ros2_ws/src/openarm_deploy/`](ros2_ws/src/openarm_deploy/) | **ROS2 套件**：部署端 client（SmolVLA / pi0.5 / openpi 三種傳輸層），共用 `arm_io.py`（[smolvla 指南](ros2_ws/src/openarm_deploy/部署指南_smolvla.md)／[pi05 指南](ros2_ws/src/openarm_deploy/部署指南_pi05.md)） |
| [`ros2_ws/src/openarm_bringup/`](ros2_ws/src/openarm_bringup/) | **ROS2 套件**：launch 檔集中地（`teleop.launch.py`、`deploy_smolvla.launch.py`），本身無節點 |
| [`servers/`](servers/) | policy server（跑 GPU 機，**無 ROS**）：[`smolvla/`](servers/smolvla/)（ZMQ 5555 + norm_guard）、[`pi05/`](servers/pi05/)（ZMQ 5556 + LoRA merge）、[`openpi/`](servers/openpi/)（websocket 8000） |
| [`scripts/`](scripts/) | 離線資料工具：`merge_datasets.py`（合併資料集）、`split_pickplace.py`（一段式→兩段式）、`eval_openloop_smolvla.py`（開環評估）、`fix_static_arm_dims.py`（舊 16 維左臂修補） |
| [`training/`](training/) | 訓練啟動腳本（`train_smolvla.sh`）；主要訓練指令見下方與 `docker/train/README.md` |
| [`docker/thor/`](docker/thor/) | **手臂機容器**（Jetson Thor，arm64）：ROS2 + 相機 + CAN + colcon |
| [`docker/train/`](docker/train/) | **訓練容器**（x86_64 + NVIDIA GPU）：lerobot + peft，無 ROS（[README](docker/train/README.md)） |
| [`docs/`](docs/) | [VLA 專案交接文件](docs/openarm_vla_project_handoff.md)、[進度記錄](docs/PROGRESS.md)、[A100 提速筆記](docs/smolvla_A100_提速.md) |
| [`notebooks/`](notebooks/) | Colab 訓練 notebook（smolvla / pi0.5 openpi） |
| [`logs/`](logs/) · [`legacy/`](legacy/) | 訓練 log 存檔／已被取代但保留的舊腳本 |

模型 checkpoint 與資料集不進 repo（見 `.gitignore`）。

## Docker（兩個映像，各司其職）

| | `openarm-thor`（手臂機） | `openarm-train`（訓練機） |
|---|---|---|
| 平台 | Jetson Thor（arm64，JetPack 7） | x86_64 + NVIDIA GPU |
| 內容 | ROS2 + 相機 + CAN + colcon + lerobot 推論 | lerobot + peft + torch（無 ROS） |
| Build | `cd docker/thor && ./build.sh` | `cd docker/train && ./build.sh` |
| 進入 | `./run.sh`（已在跑就自動 attach，開幾個終端都行） | `./run.sh`（進 bash）或 `./run.sh <指令>` |

- 掛載：repo → `/workspace`；thor 另掛 `~/follower_raw_episodes`、`~/follower_lerobot_dataset`、
  `<repo>/checkpoints` → `/root/` 同名目錄。
- **HF_TOKEN**：pi0.5 需要（gated paligemma），進容器前先 `export HF_TOKEN=hf_...`
  （帳號需已接受 [paligemma-3b-pt-224](https://huggingface.co/google/paligemma-3b-pt-224) 授權）。
  SmolVLA 與純錄資料用不到。**token 一律走環境變數，不要寫進任何檔案。**

## 建置 ROS2 overlay（thor 容器內，只需做一次）

`ros2_ws/` 是 bind mount 進來的，build 一次之後 `install/` 就留在主機上，重開容器不用再 build。

```bash
cd docker/thor && ./run.sh bash
cd /workspace/ros2_ws && colcon build --symlink-install
source install/setup.bash        # 新開的終端由 .bashrc 自動 source，不用手動
```

`--symlink-install` 讓 python 檔改完**免重 build**（改 `setup.py`／新增檔案才要重跑）。
沒 build 過的話 `ros2 run` 會找不到 `openarm_*`，entrypoint 會提醒。

## 最短啟動指令（docker 啟動後）

以下皆假設已 `cd docker/thor`（手臂機）或 `cd docker/train`（訓練機）。
`./run.sh <指令>` 每叫一次就是容器內一個終端。

### 遙操作（thor 容器）

```bash
# 終端 1：leader 讀取發布（互動選單 → 選 7 開始發布，所以不進 launch）
./run.sh ros2 run openarm_teleop leader_publisher

# 終端 2：follower 側 bridge（自帶 CAN bringup）+ 夾爪，一次起兩個
./run.sh ros2 launch openarm_bringup teleop.launch.py
```

想分開跑就用 `ros2 run openarm_teleop bridge` 與 `ros2 run openarm_teleop gripper_node`。

### 收資料（thor 容器，遙操作跑著，再開一個終端）

收資料是**任務導向**的：`OPENARM_TASK` 從 `openarm_data/common.py` 的 `TASKS`
登記表選任務（決定 raw/資料集路徑、repo_id、語言指令），**沒設就直接拒跑**。
新任務先在登記表加一筆。注意要用 `env` 前綴——`run.sh` 不轉發主機環境變數：

```bash
./run.sh env OPENARM_TASK=red_can ros2 run openarm_data collect_gui --local
# raw 落地 /root/follower_raw_episodes/<task>/（= 主機同名目錄），零編碼零網路
```

`OPENARM_TASK` 可換為 `greenpepper` / `yarn` / `banana`，或到
`ros2_ws/src/openarm_data/openarm_data/common.py` 的 `TASKS` 新增一筆。

#### 收資料（pick / place 拆段版）

同一段連續實演，**自動切成 pick + place 兩個 episode**（各帶自己的語言指令：
`TASKS` 登記表的 `pick` / `place` 兩句）。只支援單機落地（`--local`），之後照舊轉檔
（逐段讀 `meta.task`，兩段各自進資料集）。

```bash
./run.sh env OPENARM_TASK=yarn ros2 run openarm_data collect_pickplace_gui
```

操作（動作全程不中斷）：`S` 開始 → **抓穩的瞬間按一次 `SPACE`** 標 pick→place 邊界 →
`S` 停止 → `E` 存（切成兩段落地）／`D` 丟棄。
沒標 `SPACE` 邊界的話 `E` 會拒存（紅字提示，按 `S` 重錄）。

#### 轉檔

收完批次轉檔（右臂-only 主線；語言指令自動帶登記表那句，`--task` 只在要覆寫舊
佔位字串時才需要）：

```bash
./run.sh env OPENARM_TASK=red_can ros2 run openarm_data convert_raw_to_lerobot --right-only
```

### 資料集合併／拆分（GPU 機主機側，lerobot 0.5.2 env）

這兩支是離線資料工具，不需要 ROS，直接用 python 跑：

```bash
PY=~/miniconda3/envs/lerobot/bin/python

# 合併多個資料集（來源可為本地路徑或 HF Hub repo id 混用；先 --report-only 看相容性）
$PY scripts/merge_datasets.py <本地路徑或user/repo> <...> \
  --repo-id freshpapaa/<輸出名> --out ~/follower_lerobot_dataset/<輸出名> [--push]

# 一段式抓放資料集 → 實體拆成 pick/place 兩段（切點語義從 0715 資料集校準）
$PY scripts/split_pickplace.py --src <一段式資料集根> --dst <輸出根>
```

- 合併要求 fps / robot_type / features **完全一致**，含影片編碼——舊 hevc 資料集要先
  轉 av1（`ffmpeg -c:v libsvtav1 -preset 12 -crf 30 -g 2`，參數對齊新收資料）才能合。
- 拆分只動 metadata＋parquet（影片 hardlink 零重編碼），異常集（失敗示範）自動剔除。
- 主線資料集 `openarm_3task_right_2phase` 就是：舊 3task 轉 av1 → 拆分 → 與 0715 三任務合併。

### 訓練 SmolVLA（train 容器，x86 GPU 機）

```bash
cd docker/train
WORK_DIR=$HOME ./run.sh lerobot-train \
  --policy.type=smolvla \
  --policy.pretrained_path=lerobot/smolvla_base \
  --dataset.repo_id=freshpapaa/openarm_3task_right_2phase \
  --dataset.root=/workspace/follower_lerobot_dataset/openarm_3task_right_2phase \
  --batch_size=32 --num_workers=8 --steps=20000 --save_freq=2000 \
  --output_dir=/workspace/openarm/content/smolvla_output_3task_right_2phase \
  --job_name=smolvla_3task_right_2phase \
  --policy.device=cuda --policy.push_to_hub=false --wandb.enable=false
```

（`WORK_DIR=$HOME` 把家目錄掛成 `/workspace`，容器內才看得到 `~/follower_lerobot_dataset`。

pi0.5 LoRA 訓練指令見 [`docker/train/README.md`](docker/train/README.md)。）

### 部署 SmolVLA（thor 容器單機，2 個終端）

```bash
# 終端 1：推論 server（無 ROS；ckpt 放主機 <repo>/checkpoints/，容器內見 /root/checkpoints）
./run.sh bash
./servers/smolvla/start_inference_server.sh ./checkpoints/20000/pretrained_model

# 終端 2：bridge + 夾爪 + client 一次起（leader 發布器「不要」跑）
./run.sh ros2 launch openarm_bringup deploy_smolvla.launch.py \
  server:=127.0.0.1:5555 \
  task:="pick up the green pepper and place it in the box"
# dry-run 確認 θ 合理後加 execute:=true
```

launch 參數：`server:=` `task:=` `execute:=`（預設 false，只推論不送命令）
`right_only:=`（預設 true）`pickplace:=`（改用兩段式 client）`monitor:=`（相機預覽）
`arms:=false`（bridge／夾爪已在別的終端跑）。

只要 client 的話：

```bash
./run.sh ros2 run openarm_deploy smolvla_client \
  --server 127.0.0.1:5555 --right-only --task "pick up the green pepper and place it in the box"
```

- **`--right-only`**（launch 的 `right_only:=true`）= 8 維右臂 ckpt 專用（目前主線）：
  state/action 只走右臂、相機只開 right_gripper + side、左臂鎖啟動姿勢。16 維舊 ckpt
  拿掉此旗標即可，旗標與 ckpt 對不上時 client 會直接報錯。
- 跨機（GPU 機跑 server、手臂機跑 client）：server 改在 GPU 機 `conda activate lerobot` 起，
  client `server:=<GPU機IP>:5555`，防火牆放行 5555。完整流程與故障排除見
  [部署指南](ros2_ws/src/openarm_deploy/部署指南_smolvla.md)。

#### pick/place 分段互動版（搭配拆段 ckpt）

`smolvla_pickplace_client` — 任務不再是啟動參數而是選單選項，夾取完成後
**hold 住等使用者決定何時放置**，放完自動回選單。server 端同一支不用改。

```bash
./run.sh ros2 launch openarm_bringup deploy_smolvla.launch.py \
  server:=127.0.0.1:5555 pickplace:=true
```

流程：`選單 →(選任務) PICK →(自動偵測夾取完成) HOLD →(按 p) PLACE →(放完) 選單`；
HOLD 時 `p` 放置 / `r` 重夾 / `q` 回選單，PICK 時 `h` 可手動強制 HOLD。
語言指令直接讀 `openarm_data.common` 的 `TASKS`（pick/place 兩句，跨套件 import），
部署字串不可能與資料集漂移。階段完成判定（閾值由 250 組 pick/place episode 量出來、
逐格重播驗證，細節見檔頭）：

- **夾取完成** = 夾爪夾住物件 + **j4** 抬升 ≥ 0.4 rad → 進 HOLD。
- **放置完成** = 夾爪張開放掉物件 **+ 手臂收回接近打直的 home**（七關節距 0 的 L2 ≤ 0.5）。
  只看夾爪會在 episode 的 63~76% 就結束、把回正動作剪斷，手臂僵在箱子上方。

⚠️ **夾爪號誌反直覺**：`0 rad = 全合、-1.047 rad = 全開`（越負越開，見
`openarm_teleop/gripper_node.py` 的 `RIGHT_GRIPPER_RANGE_DEG = (0, -60)`）。夾著物件時停在
-0.16 ~ -0.43（物件擋住合不攏），空夾/靜止才是 0.00 ~ -0.06。

### 部署 pi0.5

- **lerobot 版**（ZMQ，port 5556，LoRA 需先 merge）：
  ```bash
  ./run.sh bash
  ./servers/pi05/start_inference_server.sh /root/checkpoints/pi05/pretrained_model
  ./run.sh ros2 run openarm_deploy smolvla_client --server 127.0.0.1:5556 --task "..."
  ```
  詳見 [`部署指南_pi05.md`](ros2_ws/src/openarm_deploy/部署指南_pi05.md)。
- **openpi 版**（websocket，port 8000，LoRA 免 merge）：server 見
  [`servers/openpi/README.md`](servers/openpi/README.md)，client 是
  `ros2 run openarm_deploy pi05_openpi_client`。

## 資料語義（關鍵約束）

- canonical 16 維 = `[左7臂, 左夾(7), 右7臂, 右夾(15)]`；**右臂-only 8 維 = canonical [8:16]**。
- `observation.state` = follower 關節**實測** position（`/follower_*_state`）。
- `action` = leader 的**原始關節指令**（`/arm_command` + `/gripper_command`，真實關節角 rad）。
  ⚠️ 不要用 bridge 的 `/follower_*_command`（含馬達 scale 的內部編碼值）當 action。
- **fps = 20**（`CONTROL_HZ` = 收資料 `TARGET_FPS`，兩邊必須一致——action 是絕對關節角，
  不一致等於把動作放快/放慢）。
- task 字串部署時要與資料集**一字不差**。兩段式主線（2phase / 0715 系列 ckpt）：
  `pick up the {green pepper|red can|yarn ball}` ／ `place the {...} in the box`；
  一段式舊 ckpt：`pick up the {...} and place it in the box`。兩種措辭**不可混用**
  （模型沒看過的措辭 MAE 惡化 5–15 倍，開環實測）。
- 兩段式的相位語義：pick 集結尾含 ~1–2s 持物搬運（所以 pick prompt 下抓完會**繼續朝籃子
  移動後懸停**，屬正常）；開夾 100% 受 prompt 閘控（prompt-swap 開環驗證 0/30 誤開），
  放置時機由部署端切 place prompt 決定（`smolvla_pickplace_client.py` 的 HOLD 機制）。

## 相機設定重點

- 三台 USB 相機統一 **640×480、MJPG**（必須 MJPG，YUYV 會超出 USB 2.0 頻寬）。
- **side 相機**以原生 1920×1080 擷取後 letterbox 成 640×480 並旋轉 180°（直接要 4:3 或 720p
  都會被韌體裁掉視野）。收資料端與部署端（`openarm_deploy/arm_io.py`）處理完全一致。
- Jetson Thor：side 必須插 root port 2（同 hub 三台會餓死第三台）。

## 踩雷索引

| 症狀 | 去哪看 |
|---|---|
| `ros2 run` 找不到 `openarm_*` | overlay 沒 build：`cd /workspace/ros2_ws && colcon build --symlink-install` |
| 16 維舊資料集：左臂靜止 → MEAN_STD 正規化炸右臂 | `scripts/fix_static_arm_dims.py`、`servers/smolvla/norm_guard.py`（8 維主線已根治） |
| 合併資料集被拒：features 不一致（影片 codec hevc vs av1） | 舊集先轉 av1 再合，見「資料集合併／拆分」一節 |
| pick prompt 下抓完繼續往籃子移動 | 正常：pick 訓練資料尾巴含搬運段；不會誤開夾（見「資料語義」） |
| ckpt 載入 `pretrained_revision not valid` | 訓練/推論 lerobot 版本落差，[部署指南 §5](ros2_ws/src/openarm_deploy/部署指南_smolvla.md) |
| pi0.5 lerobot processor `KeyError` | 版本反覆改名，改走 openpi：`servers/openpi/` |
| 更多設計決策 | [`docs/openarm_vla_project_handoff.md`](docs/openarm_vla_project_handoff.md) |
