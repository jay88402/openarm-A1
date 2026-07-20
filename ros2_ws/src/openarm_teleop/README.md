# openarm_teleop — 遙操作 ROS2 套件

Leader-follower 遙操作控制堆疊：leader 讀取發布、leader→follower CAN bridge、夾爪節點。
資料蒐集已獨立成 [`openarm_data`](../openarm_data/) 套件。

## 節點與資料流

```
leader_publisher（讀 leader 16 顆 Dynamixel）
        │  /arm_command(14 臂,左右交錯) + /gripper_command(2 夾爪)
        ├──────────────────────┬────────────────────────┐
        ▼                      ▼                        ▼
      bridge             gripper_node        openarm_data collect_gui
（驅動 follower 雙臂馬達） （驅動 XL430 夾爪）        （錄資料）
        │ /follower_left_state  │ /follower_gripper_state │
        │ /follower_right_state │                         ▼
        └──────────┴────────────┴──────►  ~/follower_lerobot_dataset
```

## 執行檔（`ros2 run openarm_teleop <名稱>`）

| 執行檔 | 模組 | 用途 |
|---|---|---|
| `leader_publisher` | `leader_publisher.py` | 讀取 leader 雙臂 16 顆馬達（Protocol 1.0 @1Mbps），發布 `/arm_command`（14 臂關節，左右交錯）與 `/gripper_command`（2 夾爪）。**互動選單**，選 7 才開始發布 |
| `bridge` | `bridge.py` | Leader→Follower bridge：訂閱 `/arm_command`，以 PD 控制驅動 follower 雙臂，發布 `/follower_left_state`、`/follower_right_state`（實測關節角）。自帶 CAN bringup |
| `gripper_node` | `gripper_node.py` | 獨立夾爪節點（XL430-W250-T，Protocol 2.0）：訂閱 `/gripper_command`、映射角度驅動夾爪、發布 `/follower_gripper_state` |
| `motor_monitor` | `motor_monitor.py` | Leader 馬達即時監看（沿用 `leader_publisher` 的馬達表與埠設定） |
| `gripper_set_zero` | `gripper_set_zero.py` | 夾爪零點校正 |
| `setup_u2d2_udev` | `setup_u2d2_udev.py` | 一次性 udev 設定：自動辨識 leader / 夾爪的 U2D2，產生 `/dev/u2d2_leader`、`/dev/u2d2_gripper` 固定 symlink |

## 啟動

```bash
# leader（互動選單，需要自己的終端，不能進 launch）
ros2 run openarm_teleop leader_publisher

# follower 側 bridge + 夾爪一次起
ros2 launch openarm_bringup teleop.launch.py
ros2 launch openarm_bringup teleop.launch.py gripper:=false   # 只要 bridge
```

## 注意

- `leader_publisher` 的 `main()` 是 **blocking 互動選單**（`input()`），launch 起不來，
  必須用 `ros2 run` 在自己的終端跑。
- ⚠️ **夾爪號誌反直覺**：`0 rad = 全合、-1.047 rad = 全開`（越負越開，見 `gripper_node.py`
  的 `RIGHT_GRIPPER_RANGE_DEG = (0, -60)`）。
- CAN bringup（`ip link set ... bitrate 1000000`）由 `bridge` 自己做，不用事先設；
  容器需 `--privileged --network host`（`docker/thor/run.sh` 已帶）。
