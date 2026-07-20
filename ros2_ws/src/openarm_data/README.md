# openarm_data — 資料蒐集 ROS2 套件

遙操作實演 → raw episodes → LeRobot v2 資料集。任務登記表 `TASKS`（`common.py`）是
**語言指令的唯一真實來源**，部署端（`openarm_deploy`）也從這裡讀，確保部署字串與資料集一字不差。

蒐集有兩種模式：

- **單機版**（`collect_gui --local`）：raw episodes 直接落地本機磁碟（零編碼、零網路），
  之後用 `convert_raw_to_lerobot` 批次轉檔。**目前主線用法**。
- **雙機版**（`collect_gui --server <桌機IP>:5556`）：筆電跑 GUI（ROS2 + 相機），episode 以
  JPEG 壓縮經 ZMQ 送到桌機，由 `writer_server` 用 GPU（NVENC）編碼寫入——適合筆電算力不足時。
  操作見 [`HOWTO_雙機收資料.md`](HOWTO_雙機收資料.md)。

兩種模式的相機處理（side 1920×1080 擷取 → 旋轉 180° → letterbox 640×480）與資料語義完全一致，
產出的資料集等價。

## 執行檔（`ros2 run openarm_data <名稱>`）

| 執行檔 | 模組 | 用途 |
|---|---|---|
| `collect_gui` | `collect_gui.py` | 收資料 GUI：訂閱 state/command topic + USB 相機。`--local` 落地本機、`--server` 送桌機 |
| `collect_pickplace_gui` | `collect_pickplace_gui.py` | pick/place 拆段版：一段連續實演自動切成兩個 episode（各帶 `TASKS` 的 `pick`／`place` 語句）。只支援 `--local` |
| `writer_server` | `writer_server.py` | 桌機端資料集寫入伺服器（port 5556）：佇列 + 背景 worker 解 JPEG、NVENC 硬編寫入 LeRobotDataset。**不需 ROS2** |
| `convert_raw_to_lerobot` | `convert_raw_to_lerobot.py` | raw episodes → LeRobot 資料集（逐段讀 `meta.task`，兩段式各自進資料集）|

`common.py`（`TASKS` 登記表、`Config`、`LeRobotWriter`、JPEG 編解碼、ZMQ 傳輸）與
`local_episode_sink.py`（單機落地 sink）是函式庫模組，不註冊執行檔。

## 啟動

收資料是**任務導向**的：`OPENARM_TASK` 沒設就直接拒跑。

```bash
env OPENARM_TASK=red_can ros2 run openarm_data collect_gui --local
env OPENARM_TASK=yarn    ros2 run openarm_data collect_pickplace_gui
env OPENARM_TASK=red_can ros2 run openarm_data convert_raw_to_lerobot --right-only
```

容器內要用 `env` 前綴——`docker/thor/run.sh` 不轉發主機環境變數。
新任務直接在 `common.py` 的 `TASKS` 加一筆（目前：`yarn` / `red_can` / `greenpepper` / `banana`）。

## 資料蒐集重點

- **raw 輸出**：`~/follower_raw_episodes/<task>/`；**資料集輸出**：`~/follower_lerobot_dataset`
  （LeRobot v2：parquet + mp4 + meta）
- **state** = follower 實測（16 維 canonical：左 7 臂 + 左夾 + 右 7 臂 + 右夾）；
  **action** = leader 原始指令（同 16 維）。右臂-only 8 維 = canonical `[8:16]`
- **fps = 20**（`TARGET_FPS`），必須與部署端 `CONTROL_HZ` 一致
- **相機**：USB（`left_gripper` / `right_gripper` / `side`），以 v4l by-path 綁定裝置
  （見 `Config.USB_CAMERAS`），統一 MJPG。填 by-path 路徑或裝置索引，`None` 停用該路
- 收到第一筆 leader 指令前不會開始錄（避免全零 action）
