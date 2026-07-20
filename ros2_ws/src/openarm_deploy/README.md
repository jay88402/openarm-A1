# openarm_deploy — VLA 部署端 ROS2 套件

跑在**手臂機**上的推論 client。policy server **不在這個套件裡**——它跑在 GPU 機、沒有 ROS，
見 repo 的 [`servers/`](../../../servers/)。

```
GPU 機（無 ROS）                     手臂機（本套件）
servers/smolvla/policy_server.py  ──ZMQ 5555──►  smolvla_client
servers/pi05/policy_server.py     ──ZMQ 5556──►  smolvla_client（同一支，換 port）
servers/openpi/server.py          ──ws 8000──►   pi05_openpi_client
                                                      │ /arm_command + /gripper_command
                                                      ▼
                                            openarm_teleop bridge + gripper_node
```

## 執行檔（`ros2 run openarm_deploy <名稱>`）

| 執行檔 | 傳輸層 | 用途 |
|---|---|---|
| `smolvla_client` | ZMQ | **主線**。SmolVLA / pi0.5(lerobot) 共用；`--right-only` 走 8 維右臂 |
| `smolvla_pickplace_client` | ZMQ | pick/place 兩段式互動版：選單選任務，夾取完成後 HOLD 等使用者決定放置時機 |
| `smolvla_grpc_client` | gRPC | 舊 gRPC 傳輸層 |
| `smolvla_inproc_client` | 無（in-process） | 單機測試：policy 直接載進 client 行程 |
| `pi05_inproc_client` | 無（in-process） | pi0.5 單機測試 |
| `pi05_openpi_client` | websocket | openpi 官方架構（LoRA 免 merge） |

`arm_io.py` 是共用控制介面（`/arm_command` + `/gripper_command` + USB 相機 + canonical 16 維），
所有 client 都從它拿 IO，不註冊執行檔。

## 啟動

```bash
# 連同 bridge + 夾爪一起（推薦）
ros2 launch openarm_bringup deploy_smolvla.launch.py \
  server:=127.0.0.1:5555 task:="pick up the green pepper and place it in the box"

# 只要 client
ros2 run openarm_deploy smolvla_client \
  --server 127.0.0.1:5555 --right-only --task "..."
```

launch 參數：`server:=` `task:=` `execute:=`（預設 false，只推論不送命令）`right_only:=`（預設 true）
`pickplace:=` `monitor:=` `arms:=`（false = bridge／夾爪已另外跑）。

**先 dry-run**（`execute:=false`）確認關節角合理，再開 `execute:=true`。

## 注意

- `--right-only` 與 ckpt 維度對不上時 client 會直接報錯，不會默默跑錯。
- `smolvla_pickplace_client` 從 `openarm_data.common` 的 `TASKS` 讀語言指令（跨套件依賴，
  已寫進 `package.xml`），所以部署字串不可能與資料集漂移。
- task 字串要與訓練資料**一字不差**；兩段式與一段式措辭不可混用（詳見根 README「資料語義」）。

詳細流程與故障排除：[部署指南_smolvla.md](部署指南_smolvla.md)、[部署指南_pi05.md](部署指南_pi05.md)。
