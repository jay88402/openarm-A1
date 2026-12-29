# OpenArm 部署清單（新機器 / 換平台）

適用：把遙操作 / 錄製系統裝到一台新電腦上 —— Jetson Thor、Jetson Orin，或一般筆電 / 桌機
（主機 Ubuntu 22.04 或 24.04 都可以）。
指令標了 **[主機]** 或 **[容器]**：udev、Docker、CAN 驅動是主機的事，程式全部在容器裡跑。

---

## 0. 先分清楚

| 情境 | 要做的 |
|---|---|
| 同一組手臂，換一台電腦（或換平台） | 第 1～6 節 |
| 整套新手臂（新 leader / follower / 夾爪） | 第 1～6 節 **＋ 第 7 節校正**，校正完之前不要讓手臂接合 |
| 筆電只想看畫面 | 不用 Docker：`sudo apt install python3-tk python3-numpy`，然後在 repo 根目錄 `python3 ros2_ws/src/openarm_teleop/openarm_teleop/openarm_gui.py --demo` |
| 筆電做測試（可能接 USB-CAN） | 第 1～3 節，然後 `--check` |

不管哪個平台，容器內都是 Ubuntu 24.04 + ROS 2 Jazzy + Python 3.12，所以**程式碼不分平台**，
平台差異只在 `ros2_ws/docker/<平台>/` 的 build / run 腳本裡。

---

## 1. 要準備的東西

### A. 程式：clone 這個 repo

```bash
# [主機]
git clone https://github.com/jay88402/openarm-A1.git
cd openarm-A1 && git checkout v2      # 合併進 main 之後就不用這行
```

repo 結構（只列部署相關）：

```
openarm-A1/
├── README.md  DEPLOY.md
└── ros2_ws/                       ← 容器內的 /workspace
    ├── docker/
    │   ├── build.sh  run.sh       ← 入口：自動判斷平台
    │   ├── platform.sh
    │   ├── thor/  orin/  pc/      ← 各平台實際的 build / run（Dockerfile 在 thor/）
    ├── config/                    ← 每台主機的 hardware_map、產生的 udev 規則
    └── src/
        ├── openarm_teleop/openarm_teleop/   GUI、bridge、夾爪、leader、硬體識別
        ├── openarm_data/openarm_data/       common.py（任務登記表）、舊錄製流程
        └── openarm_deploy/ openarm_server/ openarm_bringup/ openarm_interfaces/
```

### B. 舊機器主機上的 udev 規則（有就帶，省掉重新辨識）

```bash
# [主機, 舊機器]
ls /etc/udev/rules.d/ | grep -Ei 'u2d2|ftdi|openarm'
```

| 檔案 | 用途 | 可攜性 |
|---|---|---|
| `99-u2d2.rules` | `/dev/u2d2_leader`、`/dev/u2d2_gripper` | 用 U2D2 序號比對，直接複製可用 |
| `99-ftdi-low-latency.rules` | FTDI latency 1ms（leader 延遲的關鍵） | 通用，直接複製 |
| `99-openarm-can.rules` | CAN 改名 `can_left`/`can_right`（若有做） | 有序號才可攜 |

### C. 硬體對應：已經在 repo 裡

`ros2_ws/config/hardware_map.<主機名稱>.json`，每台電腦一份，跟著 git 走。
新機器第一次用時還沒有自己那份，會先讀共用的 `hardware_map.json`（如果有）；
跑過 `identify_hardware --assign / --cameras` 之後就會產生本機專用的那份。記得 commit。

### D. 資料（選擇性）

`~/follower_lerobot_dataset/`、`~/follower_raw_episodes/`。只有要在新機器上**續錄同一個資料集**才需要帶。
論文用的話建議每台機器開自己的 dataset 目錄，事後再合併 —— 不同機器的相機位置、燈光混在同一個資料集裡，事後很難分開。

### E. Docker 映像：每台機器自己 build

映像會烙入「build 的那個帳號」的名稱與 UID/GID，而且 Jetson 是 arm64、筆電通常是 amd64。
不要用 `docker save` / `load` 搬映像，在新機器上重新 build。

---

## 2. 主機設定（一次性）

```bash
# [主機] Docker（免 sudo）
sudo usermod -aG docker $USER      # 之後登出再登入
docker run --rm hello-world

# [主機, 只有 pc 平台且要用 NVIDIA 顯卡] 安裝 nvidia-container-toolkit，
#   沒裝也能跑，只是不掛 GPU。Jetson 不用做這步。

# [主機] udev 規則（從舊機器帶來的）
sudo cp 99-u2d2.rules 99-ftdi-low-latency.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/u2d2_*                  # 拔插兩條 U2D2 後確認

# [主機] CAN 轉接器有被核心認到
ip -br link | grep -i can
# 看不到時：candleLight / gs_usb 類轉接器 → sudo modprobe gs_usb
```

沒有舊規則可帶 → 先跳到第 4 節在容器裡辨識，它會把規則寫到 `ros2_ws/config/`，再回主機安裝。

**筆電（Ubuntu 24.04）**：預設是 Wayland，tkinter 會走 XWayland。開不出視窗時在主機上確認 `echo $DISPLAY` 有值。

---

## 3. 建置與啟動

```bash
# [主機]  不要加 sudo（build.sh 會擋）
cd openarm-A1/ros2_ws/docker
./build.sh          # 自動判斷 thor / orin / pc；判斷錯就 PLATFORM=orin ./build.sh
./run.sh

# [容器]（/workspace = ros2_ws）
colcon build --symlink-install     # 一次就好，install/ 會留在主機上
source install/setup.bash          # 之後新開的終端會自動 source
ros2 run openarm_teleop openarm_gui --check
```

`--check` 會列出：三個節點腳本的實際路徑、CAN 對應、lerobot / PyAV 是否存在、
哪些影像編碼器在這台機器上真的能用（Jetson 容器裡 `hevc_nvenc` 會是 ✗，存檔時自動退回 `h264`）。

不想 build 的話，所有指令都能改成直接跑原始碼：
`python3 src/openarm_teleop/openarm_teleop/openarm_gui.py --check`

**環境變數放哪裡**：`run.sh` 不會把主機的環境變數轉進容器。
`PLATFORM`、`OPENARM_GPU`、`ROS_*`、`HF_TOKEN` 是給主機腳本看的，寫在 `./run.sh` 前面；
`OPENARM_TASK`、`OPENARM_CMD_TIMEOUT`、`OPENARM_VCODEC`、`GRIPPER_*` 是給容器內程式看的，
要寫成 `./run.sh env VAR=值 指令`，或在容器 shell 裡 `export`。寫錯位置不會報錯，只是沒生效。

**ROS 隔離**：`run.sh` 預設 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。
多台手臂機在同一個區網時，不隔離的話 A 機 leader 的 `/arm_command` 會被 B 機的 bridge 收到。這個預設不要拿掉。

---

## 4. 硬體識別（容器內）

```bash
# [容器]
ros2 run openarm_teleop identify_hardware             # CAN 轉接器、相機有沒有唯一序號
ros2 run openarm_teleop identify_hardware --assign    # CAN：拔插法指認左右
ros2 run openarm_teleop identify_hardware --cameras   # 相機：遮擋法指認三台
ros2 run openarm_teleop identify_hardware --check     # 確認對應可攜
```

結果寫到 `ros2_ws/config/hardware_map.<主機名稱>.json`，回主機 `git add` 並 commit。

**相機接線**：這款相機（0c45:6368）不論解析度都佔滿 USB 頻寬，三台共用同一條 hub 上行時第三台會讀不到影格。
兩台夾爪相機可以接同一顆 hub，側面相機要接另一個主機埠。

沒帶 udev 規則的話：

```bash
# [容器] 辨識兩顆 U2D2，規則寫到 ros2_ws/config/99-u2d2.rules
ros2 run openarm_teleop setup_u2d2_udev
# [主機] 照它印出的三行指令安裝，然後拔插 U2D2
```

---

## 5. 第一次上機

1. `ros2 run openarm_teleop openarm_gui --demo`：確認視窗、字型、版面正常。
2. **follower 馬達電源先不要開**，只開 leader 與控制電腦：
   `ros2 run openarm_teleop openarm_gui --task <任務>`，做 ① 連接 leader、② 零位確認。
   零位表 16 顆都要有數字（顯示「未偵測」代表沒讀到，不是在 0°）。
3. 開 follower 電源 → ③ CAN 啟動 → ④ CAN 連接（14 顆致能、夾爪雙側就緒）。
4. ⑤ 啟動遙操作前，人站在急停旁。接合後**每個關節慢慢單獨動一次**，確認 follower 是同一側、同一方向。
   左右顛倒 → 第 4 節 CAN 對應錯了；方向反了 → 第 7 節。
5. 測一次緊急停止：按 ESC → 手臂應停在原地，按鈕顯示「已停止（已確認）」。
   再測一次實體 E-STOP 斷電 → 送電 → 「復歸手臂」→「解除」→ 重跑 ⑤。
6. 頂列「控制迴圈」燈要是綠的（約 100/100Hz）。

---

## 6. 錄正式資料前

- [ ] 夾爪過載門檻量過（`GRIPPER_LOAD_THRESHOLD`，預設 350 是估的）：夾住實際物件看錄製頁的夾爪負載，取 60～80%。
      量好之後啟動 GUI 時帶進去（GUI 啟動的 gripper_node 會繼承這個環境變數）：
      `./run.sh env GRIPPER_LOAD_THRESHOLD=420 ros2 run openarm_teleop openarm_gui --task med_bottle`
- [ ] 試錄一集短的，儲存後看 log 的 `[writer] 影像編碼器：…`，確認實際用了哪個編碼器、沒有寫入失敗。
- [ ] 狀態列確認「力矩記錄 ON / PWM… / 門檻…」是這次實驗要的那一組。

---

## 7. 整套新手臂才需要：逐項校正

這些值是**跟著硬體走**的，舊機器的數字不能直接沿用。改完一項就實測一項。
檔案都在 `ros2_ws/src/openarm_teleop/openarm_teleop/`。

| 檔案 | 項目 | 怎麼驗 |
|---|---|---|
| `leader_publisher.py` | `MOTOR_CONFIG` 的 `direction` | 接合後 leader 每個關節單獨動，follower 對應關節要同方向 |
| `bridge.py` | `FOLLOWER_ARM_CONFIG` 馬達型號、CAN ID | ④ 能全部致能 |
| `bridge.py` | `JOINT_LIMITS_DEG` | 每關節慢推到機構極限前，確認會先被擋住 |
| `bridge.py` | `JOINT_MAPPING_SCALE` | leader 轉 30°，follower 轉的角度符合預期 |
| `bridge.py` | `FOLLOWER_GAINS` | 進 HOLD 後追隨誤差欄接近 0（撐得住重力） |
| `gripper_node.py` | `*_LEADER_GRIPPER_RANGE_RAD`、`*_GRIPPER_RANGE_DEG` | 扳機全放／全壓，夾爪全開／全合且不頂死；需要時先用 `gripper_set_zero` 校零 |
| `gripper_node.py` | `GRIPPER_PWM_LIMIT`、`GRIPPER_LOAD_THRESHOLD` | 同第 6 節 |

---

## 常見卡點

| 症狀 | 原因 / 處理 |
|---|---|
| `ModuleNotFoundError: can` / `rclpy` | 在主機上跑了，要進容器（`./run.sh`） |
| `./run.sh` 秒退 | 平台判斷錯（例如 Orin 被當成 Thor 掛了 nvidia runtime）→ `PLATFORM=orin ./run.sh` |
| `ros2 run` 找不到 `openarm_*` | 容器內 `cd /workspace && colcon build --symlink-install` |
| ① 掃不到馬達 | `/dev/u2d2_leader` 不存在 → udev 規則沒裝在主機 |
| ③ 某個 CAN 不存在 | 轉接器沒被核心認到（第 2 節），或對應表解不開而退回預設 can4/can5 → `--assign` |
| 動右手、左手在動 | CAN 左右對應反了 → `identify_hardware --assign` |
| 某台相機黑畫面 / 讀不到 | 三台擠在同一條 hub 上行（第 4 節接線） |
| 存檔失敗、episode 遺失 | 看 `--check` 的編碼器欄；可直接 `./run.sh env OPENARM_VCODEC=h264 ros2 run openarm_teleop openarm_gui ...` |
| 設了環境變數卻沒效果 | 寫在 `./run.sh` 前面了，要改成 `./run.sh env VAR=值 指令`（第 3 節） |
| 拉了 v2 之後 `ros2 run` 找不到套件 | 舊映像的 entrypoint 路徑錯 → 重新 `./build.sh`，或手動 `source /workspace/install/setup.bash` |
| 檔案在主機上變成 root 的 | `build.sh` 用 sudo 跑過 → 不加 sudo 重新 build |
| 筆電開不出 GUI 視窗 | 主機 `DISPLAY` 沒設（Wayland 要有 XWayland） |
