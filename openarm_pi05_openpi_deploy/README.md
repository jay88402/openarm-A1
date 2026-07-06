# openarm_pi05_openpi_deploy

OpenArm 雙臂 pi0.5 —— **改用 Physical Intelligence [openpi](https://github.com/Physical-Intelligence/openpi) 官方架構**做訓練與部署，**不走 lerobot**。

## 為什麼

lerobot 的 pi05 前處理器註冊名（`relative_actions_processor` / `delta_actions_processor`）在 release 與 git main 之間反覆改名，跟 Hub 上的 `lerobot/pi05_base` 對不上，訓練/部署一直撞 `KeyError`。openpi 是 pi0.5 的官方參考實作，走自己的 transform pipeline，不吃 lerobot 的 processor registry，直接避開整個問題。代價是部署端從 lerobot 的 ZMQ server 換成 openpi 的 websocket server/client —— 這個資料夾就是那套改造版。

## 檔案

| 檔案 | 用途 | 放哪 / 在哪跑 |
|---|---|---|
| `openarm_policy.py` | openpi 的 openarm Inputs/Outputs transforms（16 維、3 相機對映） | 複製進 openpi `src/openpi/policies/`（patcher 會做） |
| `apply_openarm_config.py` | 把 transforms + `pi05_openarm_lora` 設定注入一份 openpi checkout（idempotent） | 訓練 Colab、部署機各跑一次 |
| `openarm_config_entry.py` | 給人看的：注入了什麼、手動注入步驟 | 參考用，不執行 |
| `openpi_openarm_server.py` | openpi WebsocketPolicyServer（改自官方 `serve_policy.py`） | GPU 機 / Thor 本機 |
| `openarm_openpi_ros2_client.py` | ROS2 + RTC client，傳輸換成 openpi websocket | Jetson |
| （訓練）`../notebooks/pi05_openarm_openpi_colab.ipynb` | openpi JAX LoRA 訓練 | Colab A100 |

## 對映（寫死在 transforms，與 `openarm_smolvla_deploy/openarm_io.py` 一致）

- **相機**：`side → cam_high`（第三人稱 base）、`left_gripper → 左腕`、`right_gripper → 右腕`
- **state/action 16 維**：`[左7臂, 左夾, 右7臂, 右夾]`
- **動作表示**：手臂 delta、夾爪絕對（openpi `DeltaActions`/`AbsoluteActions`，mask `(7,-1,7,-1)`）。
  資料集存絕對關節角；訓練轉 delta，推論時 server 端用當下 state 自動加回絕對角。

## 流程

### 1) 訓練（Colab）
跑 `notebooks/pi05_openarm_openpi_colab.ipynb`：clone openpi → `uv sync` → 注入設定 →
`compute_norm_stats.py --config-name pi05_openarm_lora` → `train.py pi05_openarm_lora`。
checkpoint 存 Drive。LoRA **不需 merge**。

### 2) 部署 server（GPU 機 / Thor）
```bash
# 先讓這台的 openpi 認得設定
python apply_openarm_config.py --openpi /path/to/openpi
# 起 server（在 openpi 專案根目錄）
uv run python openpi_openarm_server.py \
    --checkpoint /path/to/checkpoints/pi05_openarm_lora/<exp>/30000 \
    --port 8000 --device cuda
```

### 3) 部署 client（Jetson）
```bash
pip install openpi-client            # openpi/packages/openpi-client（輕量）
source /opt/ros/humble/setup.bash
python openarm_openpi_ros2_client.py \
    --server <GPU機IP>:8000 \
    --task "pick up the green pepper and place it in the black basket"
# 確認 dry-run 動作合理後，加 --execute 接馬達
```

## 與舊 lerobot 部署（`../openarm_pi05_deploy/`）的差異

| | 舊：lerobot | 新：openpi |
|---|---|---|
| 傳輸 | 自寫 ZMQ + pickle | openpi websocket（msgpack-numpy）|
| server | `pi05_policy_server.py`（`PI05Policy`）| `openpi_openarm_server.py`（`create_trained_policy`）|
| checkpoint | 需把 LoRA merge 成一般權重 | LoRA **不需 merge**，同設定重建直接載 |
| 正規化/delta | lerobot processor pipeline（版本敏感）| openpi transforms（設定內固定）|
| client 控制 | RTC chunk-blending | **相同**（openarm_io + RTC 未改，只換傳輸層）|

## 注意

- **lerobot 版本相容性**：openpi 內建自己的 lerobot 依賴。若你的資料集（LeRobot v3.0）跟 openpi
  的 lerobot 版本讀不合，`compute_norm_stats` 會報錯——那是版本落差，不是資料問題。
- **記憶體**：pi0.5 LoRA 需 >22.5GB；A100 40GB 從 `batch_size=16` 起步，OOM 就在
  `config.py` 的 `pi05_openarm_lora` 往下調（16→8→4）。80GB 可到 32+。
- **delta vs 絕對**：若部署時動作明顯不對，可能是動作表示假設錯。到 `LeRobotOpenarmDataConfig`
  把 `use_delta_joint_actions=False`（改用資料集原生絕對角、且不做 AbsoluteActions 還原），重訓比較。
