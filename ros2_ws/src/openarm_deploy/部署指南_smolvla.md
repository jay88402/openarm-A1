# OpenArm 雙臂 SmolVLA 部署指南（方案 B：ZMQ 跨機）

實機部署手冊。架構＝**GPU 機跑模型（server）＋ Jetson 接手臂（client），同網域**。
控制邏輯＝RTC chunk-blending（與官方 robot_client 對齊）。
※ 此文聚焦實際採用的方案 B；三方案總覽見 `README.md`。

---

## 0. 架構

```
┌─ Jetson（手臂端 / client）──────────────┐   LAN   ┌─ GPU 機（server）───────────────┐
│ 實體雙臂 + USB 相機 ×3                   │  ZMQ    │ SmolVLA + torch + GPU            │
│ ROS2 Humble + bridge + 夾爪節點         │ :5555   │ smolvla_policy_server.py        │
│ openarm_zmq_ros2_client.py（只需 pyzmq）│ ◄─────► │ ckpt 在「這台」                  │
│ 讀 state → 送觀測；收 chunk → 發指令    │ 影像JPEG│ 回 50×16 action chunk            │
└─────────────────────────────────────────┘         └──────────────────────────────────┘
```

- **client 超輕**：server 回 numpy，Jetson **不需 torch/lerobot/transformers**，只要 `pyzmq + numpy + cv2 + rclpy`。
- **控制介面 = ROS2 bridge**：policy = leader 的 drop-in，下游控制堆疊不動。

---

## 1. Server 端（GPU 機）

### 1.1 環境（一次性）
- conda env：**`lerobot`**（py3.12 / lerobot 0.5.2 / torch 2.11+cu130，支援 RTX 5070 Ti sm_120）。
  **必須跟訓練用的 lerobot 版本對齊**（見 §5 版本落差）。
- 依賴（已裝；換機器才需重裝）：
  ```bash
  conda activate lerobot
  pip install pyzmq transformers num2words
  ```

### 1.2 Checkpoint
- 用 **`/home/hungyu/openarm/checkpoint/018000/pretrained_model`**（完整：1.2G 權重 + 16 維 config + 原生相機鍵）。
- 確認 config 正確（應 state=[16]、相機 left_gripper/right_gripper/side）：
  ```bash
  python -c "import json;c=json.load(open('/home/hungyu/openarm/checkpoint/018000/pretrained_model/config.json'));print(c['input_features']['observation.state']['shape'], sorted(k for k in c['input_features'] if 'images' in k))"
  ```
  預期：`[16] ['observation.images.left_gripper', 'observation.images.right_gripper', 'observation.images.side']`

### 1.3 啟動 server
```bash
conda activate lerobot
cd ~/openarm/servers/smolvla
python smolvla_policy_server.py \
  --ckpt ./ckpt/020000/pretrained_model \
  --host 0.0.0.0 --port 5555 --device cuda
```
- 看到 `[server] ZMQ REP listening on tcp://0.0.0.0:5555` 就 ready（載入約 10s）。
- `--host 0.0.0.0` 對外；防火牆放行 **5555**。查本機 LAN IP：`hostname -I | awk '{print $1}'`。

### 1.4 靜止維守門員（norm_guard，預設開啟）
訓練資料裡左臂全程沒動，MEAN_STD 正規化的分母（std）小到荒謬——`left_joint3`
std=8.8e-5，部署時左臂 state 只要偏 **0.001 rad（0.06°）**，右臂 chunk MAE 實測
就從 0.025 劣化到 0.100（4x）；偏 0.01 rad → 0.176，右臂等同報廢。這就是「右臂
效果時好時壞」的主因：取決於左臂那天停在哪。

server 內建 `norm_guard.py` 自動處理（啟動時印 `[norm_guard] 凍結 8/16 維…`）：
- 進模型前：左臂 state 覆寫成訓練 mean（正規化後恰為 0，永遠 in-distribution）
- 出模型後：左臂 action 固定為訓練 q50 → **左臂/夾爪不再抖動**（chunk 內擺動 = 0）
- 實測：左臂偏 0.01 rad 時右臂 MAE 0.176 → **0.059**，且對偏移量免疫

注意：guard 開著時左臂會被命令到訓練停放姿勢（L1..L7≈0、L夾=-0.19 閉合）——上機
前確認左臂從當下停放位置滑到該姿勢的路徑淨空。`--no-static-guard` 可關閉（僅供
對照）。用修復後資料集（`scripts/fix_static_arm_dims.py`）重訓的 checkpoint 會
自動偵測為 no-op，同一個 server 指令不用改。

---

## 2. Client 端（Jetson）

### 2.1 環境（一次性）
```bash
pip install pyzmq        # client 只需這個（torch/lerobot 都不用）
# ROS2 Humble、pyrealsense 不需要；相機走 USB cv2.VideoCapture
```
把這 2 個檔複製到 Jetson：`arm_io.py`、`openarm_zmq_ros2_client.py`。

### 2.2 起 follower 控制堆疊（你既有的）
確認下列 ROS2 topic 正常（用 leader 動一動、follower 會跟）：
- 讀：`/follower_left_state`、`/follower_right_state`（各 7 臂）、`/follower_gripper_state`（2 夾爪）
- 寫：`/arm_command`（14 臂交錯）、`/gripper_command`（2 夾爪）
- **不要跑 leader publisher**——部署時由 client 取代 leader 發指令。

### 2.3 相機
USB cv2 三路，裝置路徑寫在 `arm_io.py` 的 `Cfg.USB_CAMERAS`（與收資料腳本同；side 自動轉 180°）。
若 Jetson 上的 `/dev/v4l/by-path/...` 不同，改 `Cfg.USB_CAMERAS` 那三行即可。

---

## 3. 跑起來

### 3.1 先 dry-run（不動馬達，只印 θ）
```bash
source /opt/ros/humble/setup.bash
python openarm_zmq_ros2_client.py \
  --server <GPU機IP>:5555 \
  --task "stack the red cube on the blue cube"
```
- `--task` 字串要跟訓練資料一致。
- 會等 `/follower_*_state` + `/follower_gripper_state` + 3 相機都就緒才開跑。
- 觀察印出的 16 維 θ 是否合理、**夾爪維度（idx 7 / 15）方向對不對**（見 §4）。

### 3.2 確認沒問題 → 接馬達
```bash
python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 --task "..." --execute
```

### 3.3 右臂-only（8 維 ckpt，openarm_3task_right 訓的）
client 加 `--right-only` 即可，**server 指令完全不變**（action 維度自動跟 ckpt 走，
啟動時印 `[server] action 維度 = 8`；NormGuard 對 8 維 ckpt 自動 no-op）：
```bash
python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 --right-only \
  --task "pick up the green pepper and place it in the box"       # 確認後加 --execute
```
- state/action 只走右臂 canonical [8:16]（R1..R7 + R夾）；相機只開 `right_gripper` + `side`
  （left_gripper 沒插也能跑）。
- **左臂 + 左夾爪全程鎖在啟動當下的實測姿勢**（每拍重發同一組值）——上機前把左臂
  停到不擋工作區的位置。
- 旗標與 ckpt 沒對上時 client 會直接報錯（`server 回傳 action 8 維，client 期望 16 維…`），
  不會默默拿錯維度去動馬達。
- 8 維 ckpt 的 task 字串（= tasks.parquet 原文，一字不差）：
  `pick up the {green pepper|red can|yarn ball} and place it in the box`。

### 3.4 RTC 旋鈕（預設值已驗證可用）
| 參數 | 預設 | 說明 |
|---|---|---|
| `--actions-per-chunk` | 50 | server 回多少步；調小=更閉環、推論更頻繁 |
| `--chunk-threshold` | 0.5 | 佇列剩餘 ≤ 此比例才送新觀測（省頻寬） |
| `--aggregate-fn` | weighted_average | 重疊 timestep 融合（0.3舊+0.7新）；另 latest_only/average/conservative |
| `--max-step-rad` | 0.15 | 安全：單步每關節相對上筆指令最大變化（rad），超過則 clip |

---

## 4. 安全檢查清單（上機前必看）

- [ ] **先 dry-run**，確認 θ 數值落在關節 limit 內。
- [ ] **夾爪方向**：左夾爪實測 **−53°~−2°**、右夾爪 **+26°~+85°**（符號相反）。dry-run 時確認 policy 輸出的
      canonical idx **7（左夾）/ 15（右夾）** 落在各自合理區間、開合方向正確。
- [ ] `--max-step-rad` 起作用：第一筆從當下實測平滑 ramp，不會跳變。
- [ ] 急停/人員就位再 `--execute`。
- [ ] 跨機網路斷線時 client 會 hold（不崩）；server 重啟後 client 重連會自動 `reset`。

---

## 5. 疑難排解（本專案實際踩過）

| 症狀 | 原因 | 解法 |
|---|---|---|
| `DecodingError: pretrained_revision not valid` | 訓練(Colab 最新 main lerobot) vs serve(0.5.2) 版本落差，config 多了新欄位 | 刪掉 checkpoint `config.json` 的 `pretrained_revision`（無害，已備份 .bak）；長久解＝serve 端 lerobot 對齊訓練版本 |
| 載入找不到權重 / from_pretrained 失敗 | 該 checkpoint **缺 `model.safetensors`**（如 `020000`，從 Drive 搬時大檔沒跟來） | 改用 `018000`（完整），或從 Drive 補 ~1.2G 的 model.safetensors |
| server 像卡住、`listening` 一直不出現 | **stdout block-buffer**（重導向到檔案時）；server 其實已就緒 | 用 `python -u`；或直接用 client 重試連線判斷就緒（非看 log） |
| `pad_token_id ... got 128002` 警告 | transformers 5.x 與 SmolVLM tokenizer 小衝突 | **可忽略**（能跑）；若出怪事把 transformers 降到 4.x |
| client 連不上 / timeout | 防火牆沒放 5555、IP 錯、server 未起 | 開 5555、確認 `<GPU機IP>`、先確認 server 印了 listening |
| 相機抓不到 | Jetson 的 `/dev/v4l/by-path` 不同 | 改 `arm_io.py` 的 `Cfg.USB_CAMERAS` 三行 |
| state 維度錯（6 而非 16） | 訓練用了 `--policy.path` 繼承 base 的 6 維 | 重訓改 `--policy.type=smolvla --policy.pretrained_path=...` 且不加 `--rename_map`（見 Colab notebook 修正） |

---

## 6. 效能參考（RTX 5070 Ti，實測）
- server 載入 ~10s；chunk 推論 + JPEG + 傳輸 **冷啟 676ms → 穩態 ~276ms/chunk**。
- RTC：chunk 50 步 @30Hz = 1.67s；門檻 0.5 → 剩 ~25 步(0.83s) 才 refill；refill 0.28s ≪ 0.83s
  → **推論延遲被佇列藏住，30Hz 即時控制 OK**。

---

## 7. 一頁速查（server 已就緒後）
```bash
# GPU 機
conda activate lerobot
python ~/openarm/servers/smolvla/policy_server.py \
  --ckpt /home/hungyu/openarm/checkpoint/018000/pretrained_model --host 0.0.0.0 --port 5555 --device cuda

# Jetson（dry-run → execute）
source /opt/ros/humble/setup.bash
python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 --task "<與訓練一致的指令>"
python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 --task "..." --execute

# 右臂-only 8 維 ckpt（server 換 ckpt 路徑即可，其餘不變；client 加 --right-only）
python smolvla_policy_server.py \
  --ckpt ~/openarm/content/smolvla_output_3task_right/checkpoints/020000/pretrained_model \
  --host 0.0.0.0 --port 5555 --device cuda
python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 --right-only \
  --task "pick up the green pepper and place it in the box" [--execute]
```
