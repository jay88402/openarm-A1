# openarm_control — 遙操作與資料蒐集

Leader-follower 遙操作控制堆疊,以及 LeRobot v2 資料集蒐集。

蒐集有兩種模式:
- **單機版**(本目錄 `follower_data_collect_lerobot_gui.py`):GUI 直接在本機寫 LeRobotDataset,一台機器搞定。
- **雙機版**(`dual_machine/`):筆電跑 GUI(ROS2 + 相機),episode 以 JPEG 壓縮經 ZMQ 送到桌機,由
  `follower_dataset_writer_server.py` 用 GPU(NVENC)編碼寫入——適合筆電算力不足時。操作見
  [`dual_machine/HOWTO_雙機收資料.md`](dual_machine/HOWTO_雙機收資料.md)。

兩種模式的相機處理(side 1920×1080 擷取 → 旋轉 180° → letterbox 640×480)與資料語義完全一致,產出的資料集等價。

## 節點與資料流

```
leader_dual_arm_ros2_publisher.py(讀 leader 16 顆 Dynamixel)
        │  /arm_command(14 臂,左右交錯)+ /gripper_command(2 夾爪)
        ├──────────────────────────────┬─────────────────────────────┐
        ▼                              ▼                             ▼
dual_arm_leader_follower_bridge   follower_gripper_node    follower_data_collect
(驅動 follower 雙臂馬達)          (驅動 XL430 夾爪)         _lerobot_gui(錄資料)
        │ /follower_left_state         │ /follower_gripper_state     │
        │ /follower_right_state        │                             ▼
        └──────────────┴───────────────┴──────►  ~/follower_lerobot_dataset
```

## 檔案

| 檔案 | 用途 |
|---|---|
| `leader_dual_arm_ros2_publisher.py` | 讀取 leader 雙臂 16 顆馬達(Protocol 1.0 @1Mbps),發布 `/arm_command`(14 臂關節,左右交錯)與 `/gripper_command`(2 夾爪) |
| `dual_arm_leader_follower_bridge_fixed.py` | Leader→Follower bridge:訂閱 `/arm_command`,以 PD 控制驅動 follower 雙臂,發布 `/follower_left_state`、`/follower_right_state`(實測關節角) |
| `follower_gripper_node.py` | 獨立夾爪節點(XL430-W250-T,Protocol 2.0):訂閱 `/gripper_command`、映射角度驅動夾爪、發布 `/follower_gripper_state` |
| `follower_data_collect_lerobot_gui.py` | 資料蒐集 GUI(單機版):訂閱上述 state/command topic + 三台 USB 相機,錄製時**直接**寫 LeRobot v2 資料集(不經中間格式) |
| `setup_u2d2_udev.py` | 一次性 udev 設定:自動辨識 leader / 夾爪的 U2D2,產生 `/dev/u2d2_leader`、`/dev/u2d2_gripper` 固定 symlink |
| `dual_machine/follower_data_collect_lerobot_gui.py` | 資料蒐集 GUI(雙機版,筆電端):收資料後經 ZMQ 送到桌機,不需 lerobot |
| `dual_machine/follower_dataset_writer_server.py` | 資料集寫入伺服器(桌機端,port 5556):佇列 + 背景 worker 解 JPEG、NVENC 硬編寫入 LeRobotDataset,不需 ROS2 |
| `dual_machine/follower_lerobot_common.py` | 雙機版共用模組:Config、LeRobotWriter、JPEG 編解碼、ZMQ 傳輸 |
| `dual_machine/start_writer_server.sh` | 桌機 writer 一鍵啟動(conda lerobot310 + 清 ROS 環境變數) |
| `dual_machine/requirements-lerobot310.txt` | 已驗證的 lerobot310 環境完整套件版本 |

## 資料蒐集重點

- **資料集輸出**:`~/follower_lerobot_dataset`(LeRobot v2:parquet + mp4 + meta)
- **state** = follower 實測(16 維 canonical:左 7 臂 + 左夾 + 右 7 臂 + 右夾);**action** = leader 原始指令(同 16 維)
- **相機**:三台 USB(`left_gripper` / `right_gripper` / `side`),以 v4l by-path 綁定裝置(見 `Config.USB_CAMERAS`),統一 MJPG
  - side 相機以原生 1920×1080 擷取 → 旋轉 180° → letterbox 成 640×480(避免韌體 4:3 裁切視野)
  - 收到第一筆 leader 指令前不會開始錄(避免全零 action)
- **切換相機**:改 `Config.USB_CAMERAS`(填 by-path 路徑或裝置索引;`None` 停用該路)
