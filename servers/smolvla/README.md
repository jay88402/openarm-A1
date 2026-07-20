# OpenArm 雙臂 — 純 LeRobot SmolVLA 部署

本資料夾是獨立的，不動 Isaac-GR00T repo。用的是 **LeRobot 原生 `SmolVLAPolicy`**，
不是 Isaac-GR00T 那顆 `GR00T_N1_5_SmolVLA`（後者要用 GR00T 的 ZMQ service，與此完全無關）。

好處：你的資料集 (`follower_data_collect_lerobot_gui.py` 產出) **本來就是 LeRobot 原生格式**
（`observation.state` 16維 / `action` 16維 / `observation.images.{left_gripper,right_gripper,side}`），
SmolVLA 直接吃，不需要 GR00T 的 `modality.json` / data_config。

## 環境
- env：`lerobot310`（py3.10, lerobot 0.4.4），已含 `lerobot.policies.smolvla`。
- 缺 smolvla 依賴，先裝一次：
  ```bash
  conda activate lerobot310
  pip install "transformers>=4.50" accelerate num2words
  ```
- 推論在 ROS2 Humble + lerobot310 **同一個 py3.10 進程**跑（rclpy + torch 同進程，可行），
  不需要像資料蒐集那樣拆兩個 env。

## 1) 訓練（finetune from smolvla_base）
```bash
conda activate lerobot310
bash train_smolvla.sh ~/follower_lerobot_dataset ~/ckpt/openarm_smolvla
```
- SmolVLA 內部把 16 維 state/action pad 到 32，輸出再裁回 16；正規化統計由資料集 `meta/stats.json` 自動帶。
- chunk_size=50、n_action_steps=50 → 每 50 個控制步推論一次（佇列空才重算）。
- 3 台相機在 SmolVLA 支援範圍內。

## 2) 部署：跨機 server/client（設計原則）

**原則：server 與 client 是同網域的不同電腦。實體手臂、相機、ROS2、bridge 都在 client 那台；
模型（torch + SmolVLM2 + GPU）在 server 那台。** client 端不需 torch/GPU。

```
┌─ 機器人電腦 (client) ─────────────┐   LAN    ┌─ GPU 電腦 (server) ─────────┐
│ 實體雙臂 + USB 相機 ×3            │  TCP     │ SmolVLA 模型 + torch + GPU   │
│ ROS2 + bridge + openarm_*client  │ ───────► │ (B) HTTP :8080 / (C) gRPC    │
│ 讀 state、發 /arm+/gripper_command│ ◄─────── │ ckpt 放在「這台」              │
└──────────────────────────────────┘  action  └──────────────────────────────┘
```

重點：
- **ckpt 永遠在 server 那台**（B：`smolvla_policy_server.py --ckpt`；C：client 傳路徑字串，但檔案在 server 的檔案系統上）。
- server bind `0.0.0.0` 對外；client 用 `--server <server的LAN_IP>:port` 連（B:5555 / C:8080）。確認防火牆放行該 port。
- **Jetson client 建議用 (B) ZMQ**：①pyzmq 在 ARM 好裝（gRPC 在 ARM 編譯麻煩）②影像 JPEG 壓縮 + RTC 不每拍送圖 → 省頻寬
  ③**client 不需 torch**（server 回 numpy chunk）。(C) 官方 gRPC 送原始未壓縮影像（≈2.7MB/幀、需 gigabit）且 client 需 torch+grpcio。
- **B 與 C 控制策略完全相同**（同一套 RTC），差別只在傳輸層與 client 依賴量。
- **(A) 只適合單機測試**（模型與手臂同一台），不符本原則；正式跨機（Jetson）請用 (B)。
- 時鐘：跨機若要 latency log 準確可對 NTP；**不對時也能正常運作**（RTC 用 timestep 不是 timestamp）。

### (A) 本地 in-process（單機測試用，不符跨機原則）
policy 直接 load 在 ROS2 client 進程內（手臂與模型同一台）。
```bash
source /opt/ros/humble/setup.bash
conda activate lerobot310
# 先 dry-run：只印 θ，不發 /arm_command + /gripper_command
python openarm_smolvla_client.py \
  --ckpt ~/ckpt/openarm_smolvla/checkpoints/last/pretrained_model \
  --task "stack the red cube on the blue cube"
# 確認數值/方向 OK 後，真的接馬達：
python openarm_smolvla_client.py --ckpt <...> --task "..." --execute
```

### (B) ZMQ server / client ★跨機推薦（Jetson）
重型 model（torch + SmolVLM2）在 server；**client 端超輕**——server 回傳的 chunk 已是 numpy，
**Jetson client 不需 torch/lerobot/transformers**，只要 `pyzmq + numpy + cv2 + rclpy`。
- 傳輸：**ZMQ REQ/REP**（pyzmq，Jetson/ARM wheel 好裝、持久 socket），影像 **cv2 JPEG 壓縮**。
- 控制策略：**與方案 C 完全一致的 RTC chunk-blending**（client 端佇列、全域 timestep、
  只在佇列剩餘 ≤ 門檻才送觀測 → **不每拍送圖**、重疊 timestep 用 `weighted_average` 融合）。
- server 回完整 chunk（`predict_action_chunk` + 逐步 postprocess，同官方）。

依賴：server `pip install pyzmq "transformers>=4.50" accelerate num2words`；client `pip install pyzmq`。
```bash
# GPU 機：起 ZMQ 推論伺服器
conda activate lerobot310
python smolvla_policy_server.py \
  --ckpt ~/ckpt/openarm_smolvla/checkpoints/last/pretrained_model \
  --host 0.0.0.0 --port 5555 --device cuda

# Jetson（手臂端）：ZMQ client（先 dry-run）
source /opt/ros/humble/setup.bash
python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 \
  --task "stack the red cube on the blue cube"
# 接馬達：加 --execute
# RTC 旋鈕：--actions-per-chunk 50 --chunk-threshold 0.5 --aggregate-fn weighted_average
```
- client 啟動時自動送一次 `reset`（清 server policy 內部狀態）。
- 同機也能跑：`--server 127.0.0.1:5555`。
- **B 與 C 控制邏輯完全相同**（同一套 RTC：佇列/門檻/blending/全域 timestep），只差傳輸（ZMQ vs gRPC）。

### (C) 官方 gRPC 推論伺服器 + raw client（不走 Robot 抽象）
**transport 走官方 gRPC、控制介面用 ROS2 bridge 直接實作。** 伺服器用 LeRobot 原生
`lerobot.async_inference.policy_server`（robot-agnostic，模型由 client 指定載入）；client 自己
直接講官方 gRPC 協定、解讀回傳的 action chunk，再用 rclpy 接 `/arm_command` + `/gripper_command`——**不**經 LeRobot
`Robot`/相機抽象。

依賴（兩端都要）：`conda activate lerobot310 && pip install grpcio`
```bash
# (1) GPU 機：起官方推論伺服器（通用，不帶 ckpt）
bash run_policy_server.sh 0.0.0.0 8080 30

# (2) 機器人端：raw gRPC × ROS2 client（先 dry-run）
source /opt/ros/humble/setup.bash
python openarm_grpc_ros2_client.py --server <GPU機IP>:8080 \
  --ckpt ~/ckpt/openarm_smolvla/checkpoints/last/pretrained_model \
  --task "stack the red cube on the blue cube"
# 接馬達：加 --execute
```

協定流程（已對著官方原始碼實作）：
1. `Ready()` → `SendPolicyInstructions(RemotePolicyConfig(policy_type="smolvla", pretrained_name_or_path=ckpt, lerobot_features, actions_per_chunk, device))`
   —— **server 端據此載入模型**，故 `--ckpt` 必須是「伺服器那台」看得到的路徑。
2. client 串流 `SendObservations(TimedObservation)`（raw obs = 16個 state float[canonical] + 3 台 bare 相機鍵 + task）。
3. 輪詢 `GetActions()` → `list[TimedAction]`，每個 `.get_action()` 是 16 維 θ tensor。
4. **嚴格 RTC chunk-blending**（忠實移植官方 `robot_client._aggregate_action_queues`）：
   - 全域 timestep：`obs.timestep = max(latest_executed, 0)`，server 據此錨定 chunk 的 timestep。
   - 新 chunk 進來時**整段重建佇列**：與舊佇列重疊的 timestep 用 `aggregate_fn` 融合、`<= latest` 的丟棄。
   - `--aggregate-fn`（預設 `weighted_average` = `0.3·舊 + 0.7·新`；另有 latest_only/average/conservative）。
   - `--chunk-threshold`（預設 0.5）：佇列剩餘比例 ≤ 此值才送新觀測；`must_go` 在佇列空時強制推論。
   - 推論執行緒與控制迴圈分離：控制迴圈每 tick 取「最小 timestep」動作、拆成 `/arm_command`(14) + `/gripper_command`(2)。
- `lerobot_features` 由官方 `hw_to_dataset_features` 產生（已驗證 = `observation.state(16)` + 3 影像鍵）；
  正規化/反正規化/語言 tokenize 全在 **server 端** processor pipeline。
- 相機鍵 `left_gripper/right_gripper/side` 必須與訓練資料一致（policy 用鍵名查 image_features）。
- ⚠️ **跨機頻寬**：官方協定送**原始未壓縮影像**（pickle numpy，3×640×480 ≈ 2.7MB/幀），LAN 要 gigabit 才順；
  在意頻寬就用 (B)（JPEG 壓縮）。不能在 (C) 自行壓縮——server 是官方未改版，只吃原始陣列。
- 與官方 `robot_client` 的唯一差別：送觀測與輪詢 GetActions 合在同一推論執行緒（耦合但 timestep 語義一致），
  且控制介面是 ROS2 而非 LeRobot `Robot` 抽象。融合演算法/門檻/must_go/全域 timestep 與官方逐行對齊。

### 資料流（對齊 2026-06-29 控制介面更新）
```
/follower_left_state + /follower_right_state (各7臂) ─┐
/follower_gripper_state (2夾爪) ─────────────────────┤
USB 相機 ×3 (left_gripper/right_gripper/side) ───────┼─► predict_action(SmolVLA)
                                                     │     │ 內建 50 步 action queue
                                                     │     ▼ 16 維 θ (rad)
        /arm_command(14臂) + /gripper_command(2夾爪) ◄┘ ─► bridge ×scale ─► 馬達到 θ
```
- 控制介面/相機/canonical 對映**統一在 `openarm_io.py`**（所有 client 共用，改介面只改這一處）。
- `/arm_command`（交錯 L1,R1,...,L7,R7）+ `/gripper_command`（openarm_left/right_finger_joint1）名稱與順序與
  `leader_dual_arm_ros2_publisher.py` 的 `publish_arm_states`/`publish_gripper_states` 完全一致 → 對下游 bridge 無痛替身。
- state：手臂取 `/follower_*_state` 前 7 軸、夾爪取 `/follower_gripper_state`（left/right_gripper）→ canonical `[左7臂,左夾,右7臂,右夾]`。
- 相機：USB `cv2.VideoCapture`（與 collector 同裝置路徑，side 轉 180°、BGR→RGB），非 RealSense。

## 安全（client 內建）
- 預設 **dry-run**（不加 `--execute` 不會動馬達）。
- `--max-step-rad`（預設 0.15 rad）：限制每筆指令相對上一筆的步長，避免第一筆跳變/抽搐。
  起始 `last_cmd` = 當下實測 state，所以第一筆從現況平滑 ramp。
- ⚠️ 夾爪方向：左夾爪實測 −53°~−2°、右夾爪 +26°~+85°（符號相反）。dry-run 時務必確認
  policy 輸出的夾爪維度（canonical idx 7 / 15）數值落在各自合理區間。

## 待你拍板/調整
1. **控制頻率**：預設 30Hz（對齊蒐集）。SmolVLM forward 在佇列空那一步會稍微卡頓 ——
   若 GPU 慢到掉拍，之後可改成背景執行緒非同步推論（v2）。
2. **n_action_steps**：預設 50（= 開環跑 50 步才看一次新觀測）。要更閉環可在訓練 config
   調小（如 25），代價是推論更頻繁。
3. **task 字串**：要跟訓練資料的 `task` 完全一致。
4. **finetune vs from scratch**：腳本預設從 `lerobot/smolvla_base` finetune（樣本效率高、需下載）。
   要從零訓：拿掉 `--policy.pretrained_path`。

## 檔案
- `openarm_io.py` — **共用控制介面**（ROS2 bridge：讀 state、發 `/arm_command`+`/gripper_command`）+ USB 相機 + canonical 16 維對映。所有 client 共用。
- **方案 B（★Jetson 跨機推薦）**
  - `smolvla_policy_server.py` — ZMQ 推論伺服器（回 action chunk；GPU 機）。
  - `openarm_zmq_ros2_client.py` — ZMQ × ROS2 client（RTC 控制，超輕量、Jetson 不需 torch）。
- **方案 C（官方 gRPC，備選）**
  - `run_policy_server.sh` — 官方 `lerobot.async_inference.policy_server` 啟動腳本（需 grpcio）。
  - `openarm_grpc_ros2_client.py` — raw gRPC × ROS2 client（RTC，不走 Robot 抽象）。
- **方案 A（單機測試）**
  - `openarm_smolvla_client.py` — in-process（模型與手臂同一台，`--ckpt`）。
- `train_smolvla.sh` — finetune 指令。
- 所有 API（`SmolVLAPolicy.from_pretrained` / `make_pre_post_processors` / `predict_action`）
  均取自 lerobot310 本機實裝原始碼，非臆測。
