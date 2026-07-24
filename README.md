## 最短啟動指令（docker 啟動後）

以下皆假設已 `cd docker/thor`（手臂機）或 `cd docker/train`（訓練機）。
`./run.sh  `

### 遙操作（thor 容器，3 個終端）

```bash
python3 openarm_control/leader_dual_arm_ros2_publisher.py        # leader 讀取發布
python3 openarm_control/dual_arm_leader_follower_bridge_fixed.py # bridge（自帶 CAN bringup）
python3 openarm_control/follower_gripper_node.py                 # 夾爪
```

### 收資料（thor 容器，遙操作跑著，再開一個終端）

收資料是**任務導向**的：`OPENARM_TASK` 從 `follower_lerobot_common.py` 的 `TASKS`
登記表選任務（決定 raw/資料集路徑、repo_id、語言指令），**沒設就直接拒跑**。
新任務先在登記表加一筆。注意要用 `env` 前綴——`run.sh` 不轉發主機環境變數：

```bash
  env OPENARM_TASK=red_can \
  python3 openarm_control/dual_machine/follower_data_collect_lerobot_gui.py --local
```
**env OPENARM_TASK=red_can 可換為 greenpepper,yarn,banana或是去follower_lerobot_common新增任務**

#### 收資料（pick / place 拆段版）

同一段連續實演，**自動切成 pick + place 兩個 episode**（各帶自己的語言指令：
`TASKS` 登記表的 `pick` / `place` 兩句）。只支援單機落地（`--local`），之後照舊
`convert_raw_to_lerobot.py` 轉檔（逐段讀 `meta.task`，兩段各自進資料集）。

```bash
  env OPENARM_TASK=banana \
  python3 openarm_control/dual_machine/follower_data_collect_pickplace_gui.py
```

操作（動作全程不中斷）：`S` 開始 → **抓穩的瞬間按一次 `SPACE`** 標 pick→place 邊界 →
`S` 停止 → `E` 存（切成兩段落地）／`D` 丟棄。
沒標 `SPACE` 邊界的話 `E` 會拒存（紅字提示，按 `S` 重錄）。


# OpenArm 雙臂 VLA — 遙操作、資料蒐集與 VLA 部署（SmolVLA / pi0.5）

在 [OpenArm](https://github.com/enactic/openarm)（Enactic 開源雙臂機械臂）上，以 leader-follower 遙操作蒐集
LeRobot 資料集，finetune VLA（**SmolVLA** / **pi0.5**），並部署回實體手臂。

```
Leader 雙臂（Dynamixel）遙操作
        │  /arm_command(14) + /gripper_command(2)
        ▼
Follower 雙臂 + 夾爪（bridge 驅動）+ USB 相機 ×3
        │  收資料 GUI（raw episodes）→ convert_raw_to_lerobot.py
        ▼
LeRobot 資料集
  主線：右臂-only 8 維、pick/place 兩段式 6 task
        （openarm_3task_right_2phase，1096 集 = 舊集拆分 596 + 0715 新收 500，
          相機 right_gripper + side，fps 20）
  舊線：一段式 3 task（openarm_3task_right）、雙臂 16 維（相機 ×3）
        │  docker/train（lerobot-train）或 Colab
        ▼
VLA checkpoint（SmolVLA / pi0.5）
        │  policy server（GPU）× ROS2 client（手臂機），ZMQ 或 openpi websocket
        ▼
實機推論（RTC chunk-blending @20Hz）
```

## Repo 結構

| 路徑 | 內容 |
|---|---|
| [`openarm_control/`](openarm_control/) | 遙操作與資料蒐集：leader 發布、leader→follower bridge、夾爪節點、收資料 GUI、raw→LeRobot 轉檔（[HOWTO](openarm_control/dual_machine/HOWTO_雙機收資料.md)） |
| [`openarm_smolvla_deploy/`](openarm_smolvla_deploy/) | SmolVLA 訓練與部署：ZMQ server/client、`--right-only` 8 維模式、norm_guard（[部署指南](openarm_smolvla_deploy/部署指南.md)） |
| [`openarm_pi05_deploy/`](openarm_pi05_deploy/) | pi0.5（lerobot 版）部署：LoRA merge、ZMQ server（port **5556**）；client 共用 smolvla 那支 |
| [`openarm_pi05_openpi_deploy/`](openarm_pi05_openpi_deploy/) | pi0.5（**openpi 官方架構**）訓練與部署：websocket server/client，LoRA 免 merge |
| [`docker/thor/`](docker/thor/) | **手臂機容器**（Jetson Thor，arm64）：ROS2 + 相機 + CAN，錄資料與部署都在裡面跑 |
| [`docker/train/`](docker/train/) | **訓練容器**（x86_64 + NVIDIA GPU）：lerobot + peft，無 ROS（[README](docker/train/README.md)） |
| [`scripts/`](scripts/) | `merge_datasets.py`（合併多個資料集，本地/Hub 混用）、`split_pickplace.py`（一段式資料集實體拆成 pick/place 兩段）、`eval_openloop_smolvla.py`（開環評估，維度自適應）、`fix_static_arm_dims.py`（舊 16 維資料集左臂修補） |
| [`docs/`](docs/) | [VLA 專案交接文件](docs/openarm_vla_project_handoff.md)、[進度記錄](docs/PROGRESS.md)、[A100 提速筆記](docs/smolvla_A100_提速.md) |
| [`notebooks/`](notebooks/) | Colab 訓練 notebook（smolvla / pi0.5 openpi） |

模型 checkpoint 與資料集不進 repo（見 `.gitignore`）。

## Docker（兩個映像，各司其職）

| | `openarm-thor`（手臂機） | `openarm-train`（訓練機） |
|---|---|---|
| 平台 | Jetson Thor（arm64，JetPack 7） | x86_64 + NVIDIA GPU |
| 內容 | ROS2 + 相機 + CAN + lerobot 推論 | lerobot + peft + torch（無 ROS） |
| Build | `cd docker/thor && ./build.sh` | `cd docker/train && ./build.sh` |
| 進入 | `./run.sh`（已在跑就自動 attach，開幾個終端都行） | `./run.sh`（進 bash）或 `./run.sh <指令>` |

- 掛載：repo → `/workspace`；thor 另掛 `~/follower_raw_episodes`、`~/follower_lerobot_dataset`、
  `<repo>/checkpoints` → `/root/` 同名目錄。
- **HF_TOKEN**：pi0.5 需要（gated paligemma），進容器前先 `export HF_TOKEN=hf_...`
  （帳號需已接受 [paligemma-3b-pt-224](https://huggingface.co/google/paligemma-3b-pt-224) 授權）。
  SmolVLA 與純錄資料用不到。**token 一律走環境變數，不要寫進任何檔案。**

## 最短啟動指令（docker 啟動後）

以下皆假設已 `cd docker/thor`（手臂機）或 `cd docker/train`（訓練機）。
`./run.sh <指令>` 每叫一次就是容器內一個終端。

### 遙操作（thor 容器，3 個終端）

```bash
./run.sh python3 openarm_control/leader_dual_arm_ros2_publisher.py        # leader 讀取發布
./run.sh python3 openarm_control/dual_arm_leader_follower_bridge_fixed.py # bridge（自帶 CAN bringup）
./run.sh python3 openarm_control/follower_gripper_node.py                 # 夾爪
```

### 收資料（thor 容器，遙操作跑著，再開一個終端）

收資料是**任務導向**的：`OPENARM_TASK` 從 `follower_lerobot_common.py` 的 `TASKS`
登記表選任務（決定 raw/資料集路徑、repo_id、語言指令），**沒設就直接拒跑**。
新任務先在登記表加一筆。注意要用 `env` 前綴——`run.sh` 不轉發主機環境變數：

```bash
./run.sh env OPENARM_TASK=red_can \
  python3 openarm_control/dual_machine/follower_data_collect_lerobot_gui.py --local
# raw 落地 /root/follower_raw_episodes/<task>/（= 主機同名目錄），零編碼零網路
```

收完批次轉檔（右臂-only 主線；語言指令自動帶登記表那句，`--task` 只在要覆寫舊
佔位字串時才需要）：

```bash
./run.sh env OPENARM_TASK=red_can \
  python3 openarm_control/dual_machine/convert_raw_to_lerobot.py --right-only
```

### 資料集合併／拆分（GPU 機主機側，lerobot 0.5.2 env）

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
# 終端 1：推論 server（ckpt 放主機 <repo>/checkpoints/，容器內見 /root/checkpoints）
./run.sh bash
./openarm_smolvla_deploy/start_inference_server.sh ./checkpoints/20000/pretrained_model

# 終端 2：client（遙操作的 bridge + 夾爪節點要跑著；leader 發布器「不要」跑）
./run.sh python3 openarm_smolvla_deploy/openarm_zmq_ros2_client.py \
  --server 127.0.0.1:5555 --right-only \
  --task "pick up the green pepper and place it in the box"
# dry-run 確認 θ 合理後加 --execute
```

- **`--right-only`** = 8 維右臂 ckpt 專用（目前主線）：state/action 只走右臂、相機只開
  right_gripper + side、左臂鎖啟動姿勢。16 維舊 ckpt 拿掉此旗標即可，旗標與 ckpt
  對不上時 client 會直接報錯。
- 跨機（GPU 機跑 server、手臂機跑 client）：server 改在 GPU 機 `conda activate lerobot` 起，
  client `--server <GPU機IP>:5555`，防火牆放行 5555。完整流程與故障排除見
  [部署指南](openarm_smolvla_deploy/部署指南.md)。

#### pick/place 分段互動版（搭配拆段 ckpt）

`openarm_smolvla_pickplace_client.py` — 任務不再是啟動參數而是選單選項，夾取完成後
**hold 住等使用者決定何時放置**，放完自動回選單。server 端同一支不用改。

```bash
# 終端 2 換成這支（其餘同上；--task / --right-only 都不用給）
./run.sh python3 openarm_smolvla_deploy/openarm_smolvla_pickplace_client.py \
  --server 127.0.0.1:5555
```

流程：`選單 →(選任務) PICK →(自動偵測夾取完成) HOLD →(按 p) PLACE →(放完) 選單`；
HOLD 時 `p` 放置 / `r` 重夾 / `q` 回選單，PICK 時 `h` 可手動強制 HOLD。
語言指令直接讀 `follower_lerobot_common.py` 的 `TASKS`（pick/place 兩句），部署字串
不可能與資料集漂移。階段完成判定（閾值由 250 組 pick/place episode 量出來、逐格重播
驗證，細節見檔頭）：

- **夾取完成** = 夾爪夾住物件 + **j4** 抬升 ≥ 0.4 rad → 進 HOLD。
- **放置完成** = 夾爪張開放掉物件 **+ 手臂收回接近打直的 home**（七關節距 0 的 L2 ≤ 0.5）。
  只看夾爪會在 episode 的 63~76% 就結束、把回正動作剪斷，手臂僵在箱子上方。

⚠️ **夾爪號誌反直覺**：`0 rad = 全合、-1.047 rad = 全開`（越負越開，見
`follower_gripper_node.py` 的 `RIGHT_GRIPPER_RANGE_DEG = (0, -60)`）。夾著物件時停在
-0.16 ~ -0.43（物件擋住合不攏），空夾/靜止才是 0.00 ~ -0.06。

### 部署 pi0.5

- **lerobot 版**（ZMQ，port 5556，LoRA 需先 merge）：
  ```bash
  ./run.sh bash
  ./openarm_pi05_deploy/start_inference_server.sh /root/checkpoints/pi05/pretrained_model
  ./run.sh python3 openarm_smolvla_deploy/openarm_zmq_ros2_client.py --server 127.0.0.1:5556 --task "..."
  ```
  詳見 [`openarm_pi05_deploy/部署指南.md`](openarm_pi05_deploy/部署指南.md)。
- **openpi 版**（websocket，port 8000，LoRA 免 merge）：見
  [`openarm_pi05_openpi_deploy/README.md`](openarm_pi05_openpi_deploy/README.md)。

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
  放置時機由部署端切 place prompt 決定（`openarm_smolvla_pickplace_client.py` 的 HOLD 機制）。

## 相機設定重點

- 三台 USB 相機統一 **640×480、MJPG**（必須 MJPG，YUYV 會超出 USB 2.0 頻寬）。
- **side 相機**以原生 1920×1080 擷取後 letterbox 成 640×480 並旋轉 180°（直接要 4:3 或 720p
  都會被韌體裁掉視野）。收資料端與部署端（`openarm_io.py`）處理完全一致。
- Jetson Thor：side 必須插 root port 2（同 hub 三台會餓死第三台）。

## 踩雷索引

| 症狀 | 去哪看 |
|---|---|
| 16 維舊資料集：左臂靜止 → MEAN_STD 正規化炸右臂 | `scripts/fix_static_arm_dims.py`、`openarm_smolvla_deploy/norm_guard.py`（8 維主線已根治） |
| 合併資料集被拒：features 不一致（影片 codec hevc vs av1） | 舊集先轉 av1 再合，見「資料集合併／拆分」一節 |
| pick prompt 下抓完繼續往籃子移動 | 正常：pick 訓練資料尾巴含搬運段；不會誤開夾（見「資料語義」） |
| ckpt 載入 `pretrained_revision not valid` | 訓練/推論 lerobot 版本落差，[部署指南 §5](openarm_smolvla_deploy/部署指南.md) |
| pi0.5 lerobot processor `KeyError` | 版本反覆改名，改走 openpi：`openarm_pi05_openpi_deploy/` |
| 更多設計決策 | [`docs/openarm_vla_project_handoff.md`](docs/openarm_vla_project_handoff.md) |
