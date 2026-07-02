# OpenArm 雙臂 VLA — 遙操作、資料蒐集與 SmolVLA 部署

在 [OpenArm](https://github.com/enactic/openarm)(Enactic 開源雙臂機械臂)上,以 leader-follower 遙操作蒐集
LeRobot v2 資料集,finetune **SmolVLA**(LeRobot 原生 `SmolVLAPolicy`),並跨機部署到實體手臂。

```
Leader 雙臂(Dynamixel)遙操作
        │  /arm_command(14) + /gripper_command(2)
        ▼
Follower 雙臂 + 夾爪(bridge 驅動)+ USB 相機 ×3
        │  follower_data_collect_lerobot_gui.py
        ▼
LeRobot v2 資料集(observation.state 16 維 / action 16 維 /
                   observation.images.{left_gripper, right_gripper, side})
        │  train_smolvla.sh 或 Colab notebook
        ▼
SmolVLA checkpoint
        │  smolvla_policy_server.py(GPU 機)× openarm_zmq_ros2_client.py(手臂機)
        ▼
實機推論(ZMQ 跨機,RTC chunk-blending @30Hz)
```

## Repo 結構

| 路徑 | 內容 |
|---|---|
| [`openarm_control/`](openarm_control/) | 遙操作與資料蒐集:leader 讀取發布、leader→follower bridge、夾爪節點、LeRobot 資料集蒐集 GUI、udev 設定;`dual_machine/` 為雙機蒐集(筆電 GUI → 桌機 GPU 編碼寫入,見 [HOWTO](openarm_control/dual_machine/HOWTO_雙機收資料.md)) |
| [`openarm_smolvla_deploy/`](openarm_smolvla_deploy/) | 訓練與部署:finetune 腳本、ZMQ / gRPC / in-process 三種推論方案(詳見其 [README](openarm_smolvla_deploy/README.md) 與[部署指南](openarm_smolvla_deploy/部署指南.md)) |
| [`docs/`](docs/) | 專案文件:[VLA 專案交接文件](docs/openarm_vla_project_handoff.md)(目標、架構、關鍵設計約束)、[資料蒐集進度記錄](docs/PROGRESS.md)、[A100 訓練提速筆記](docs/smolvla_A100_提速.md) |
| [`notebooks/`](notebooks/) | `smolvla_finetune_colab_fixed.ipynb` — Colab finetune 流程 |
| [`scripts/`](scripts/) | `start.sh` — conda 環境啟動(activate lerobot + 清除 ROS/Isaac 衝突的環境變數,請用 `source` 執行) |

模型 checkpoint 與資料集不進 repo(見 `.gitignore`)。

## 系統需求

- **手臂機(client)**:ROS2 Humble、Python 3.10、Dynamixel SDK、OpenCV;三台 USB 相機(左右夾爪 + side)
- **GPU 機(server)**:conda env `lerobot`(lerobot ≥0.4.4、torch、CUDA);推論只需 `pyzmq`,client 端不需 torch
- 兩機同網域,ZMQ port 5555

## 快速開始

### 1. 遙操作 + 收資料(手臂機)

```bash
# 一次性:設定 U2D2 udev symlink(/dev/u2d2_leader、/dev/u2d2_gripper)
python openarm_control/setup_u2d2_udev.py

# 分別啟動:leader 發布、bridge、夾爪節點
python openarm_control/leader_dual_arm_ros2_publisher.py
python openarm_control/dual_arm_leader_follower_bridge_fixed.py
python openarm_control/follower_gripper_node.py

# 收資料 GUI(直接寫 LeRobot v2 資料集到 ~/follower_lerobot_dataset)
python openarm_control/follower_data_collect_lerobot_gui.py
```

雙機蒐集(筆電收、桌機 GPU 編碼寫入)見 [`openarm_control/dual_machine/HOWTO_雙機收資料.md`](openarm_control/dual_machine/HOWTO_雙機收資料.md)。

### 2. 訓練(GPU 機)

```bash
conda activate lerobot
bash openarm_smolvla_deploy/train_smolvla.sh ~/follower_lerobot_dataset ~/ckpt/openarm_smolvla
```

或用 `notebooks/smolvla_finetune_colab_fixed.ipynb` 在 Colab 訓練(提速技巧見 `docs/smolvla_A100_提速.md`)。

### 3. 部署(ZMQ 跨機,方案 B)

```bash
# GPU 機
python openarm_smolvla_deploy/smolvla_policy_server.py --ckpt <ckpt路徑> --host 0.0.0.0 --port 5555

# 手臂機(先 dry-run,確認後加 --execute)
python openarm_smolvla_deploy/openarm_zmq_ros2_client.py --server <GPU機IP>:5555 --task "<與訓練一致的task>"
```

完整步驟與故障排除見 [`openarm_smolvla_deploy/部署指南.md`](openarm_smolvla_deploy/部署指南.md)。

## 相機設定重點

- 三台 USB 相機統一 **640×480 @30fps、MJPG**(必須 MJPG,YUYV 會超出 USB 2.0 頻寬)。
- **side 相機**感光元件原生 1920×1080(16:9),直接要求 4:3 會被韌體裁掉左右視野,
  故以 1920×1080 擷取後 **letterbox**(等比縮放 + 上下補黑邊)成 640×480,並旋轉 180°。
  收資料端與部署端(`openarm_io.py`)處理完全一致——訓練與推論的影像幾何必須相同。

## 資料語義(關鍵約束)

- `observation.state` = follower 關節**實測** position(`/follower_*_state`,16 維 canonical:左 7 臂 + 左夾 + 右 7 臂 + 右夾)
- `action` = leader 的**原始關節指令**(`/arm_command` + `/gripper_command`,同 16 維 canonical、真實關節角 rad)
- ⚠️ 不要用 bridge 的 `/follower_*_command`(含馬達 scale 的內部編碼值)當 action

更多設計決策與踩雷點見 [`docs/openarm_vla_project_handoff.md`](docs/openarm_vla_project_handoff.md)。
