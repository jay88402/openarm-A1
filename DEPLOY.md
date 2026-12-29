# 部署到新電腦

適用於 Jetson Thor、Jetson Orin，以及一般筆電或桌機（Ubuntu 22.04 / 24.04）。
標 **[主機]** 的指令在主機執行，標 **[容器]** 的指令在容器內執行。

| 情況 | 要做的步驟 |
|---|---|
| 同一組手臂，換電腦 | 1～6 |
| 新的手臂 | 1～7 |
| 只看 GUI 畫面 | 見「Demo」 |

## Demo

不需要硬體、ROS 或 Docker：

```bash
sudo apt install python3-tk python3-numpy
# 在 repo 根目錄執行
python3 ros2_ws/src/openarm_teleop/openarm_teleop/openarm_gui.py --demo
```

---

## 1. 準備

### 程式

```bash
# [主機]
git clone https://github.com/jay88402/openarm-A1.git
cd openarm-A1
git checkout v2      # 合併到 main 之後不需要這行
```

主要目錄：

```
openarm-A1/
└── ros2_ws/                       容器內的 /workspace
    ├── docker/
    │   ├── build.sh  run.sh       自動判斷平台
    │   └── thor/  orin/  pc/      各平台的腳本，Dockerfile 在 thor/
    ├── config/                    每台主機的硬體設定
    └── src/
        ├── openarm_teleop/        GUI、bridge、夾爪、leader、硬體識別
        └── openarm_data/          common.py（任務設定）
```

### udev 規則

如果舊電腦上已經設定過，可以直接複製到新電腦：

```bash
# [主機, 舊電腦]
ls /etc/udev/rules.d/ | grep -Ei 'u2d2|ftdi|openarm'
```

| 檔案 | 用途 |
|---|---|
| `99-u2d2.rules` | 建立 `/dev/u2d2_leader`、`/dev/u2d2_gripper` |
| `99-ftdi-low-latency.rules` | 降低 leader 的通訊延遲 |
| `99-openarm-can.rules` | 把 CAN 介面改名為 `can_left` / `can_right`（有設定才有） |

沒有舊檔案的話，第 4 節會重新產生。

### 硬體設定檔

存在 `ros2_ws/config/hardware_map.<主機名稱>.json`，每台電腦一份。
新電腦第一次執行第 4 節後會產生，產生後請 commit。

### 資料

`~/follower_lerobot_dataset/`、`~/follower_raw_episodes/` 只有在新電腦上要接著錄同一個資料集時才需要複製。

### Docker 映像

每台電腦都要自己 build，不要從別台複製。

---

## 2. 主機設定

```bash
# [主機] 安裝 Docker 後，讓目前帳號不用 sudo 就能使用
sudo usermod -aG docker $USER      # 重新登入後生效
docker run --rm hello-world

# [主機] 安裝 udev 規則
sudo cp 99-u2d2.rules 99-ftdi-low-latency.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/u2d2_*                  # 重新插拔 U2D2 後確認

# [主機] 確認看得到 CAN 介面
ip -br link | grep -i can
# 看不到時試試：sudo modprobe gs_usb
```

筆電或桌機要使用 NVIDIA 顯卡時，需要另外安裝 nvidia-container-toolkit。Jetson 不需要。

Ubuntu 24.04 筆電如果開不出 GUI 視窗，在主機上確認 `echo $DISPLAY` 有值。

---

## 3. Build 與啟動

```bash
# [主機] 不要加 sudo
cd openarm-A1/ros2_ws/docker
./build.sh               # 平台判斷錯誤時：PLATFORM=orin ./build.sh
./run.sh

# [容器]
colcon build --symlink-install     # 只需要做一次
source install/setup.bash
ros2 run openarm_teleop openarm_gui --check
```

`--check` 會列出節點程式的位置、CAN 對應、lerobot 是否安裝，以及可以使用的影像編碼器。

不 build 也可以直接執行原始碼：`python3 src/openarm_teleop/openarm_teleop/openarm_gui.py --check`

**環境變數**：`run.sh` 不會把主機的環境變數帶進容器。

- `PLATFORM`、`OPENARM_GPU`、`ROS_*`、`HF_TOKEN` 寫在 `./run.sh` 前面。
- `OPENARM_TASK`、`OPENARM_CMD_TIMEOUT`、`OPENARM_VCODEC`、`GRIPPER_*` 要寫成
  `./run.sh env 變數=值 指令`，或在容器內用 `export`。

**ROS**：`run.sh` 預設只在本機通訊，同一網路上的其他手臂機收不到這台的指令。請保留這個設定。

---

## 4. 硬體識別

```bash
# [容器]
ros2 run openarm_teleop identify_hardware             # 查看 CAN 和相機
ros2 run openarm_teleop identify_hardware --assign    # 設定左右 CAN（依指示拔插）
ros2 run openarm_teleop identify_hardware --cameras   # 設定三台相機（依指示遮住鏡頭）
ros2 run openarm_teleop identify_hardware --check     # 檢查設定
```

設定會存到 `ros2_ws/config/`，回到主機 commit。

**相機接法**：三台相機不能接在同一個 hub 上，第三台會沒有畫面。兩台夾爪相機可以共用一個 hub，側面相機接另一個 USB 埠。

沒有 udev 規則時：

```bash
# [容器] 產生規則，檔案會寫到 ros2_ws/config/99-u2d2.rules
ros2 run openarm_teleop setup_u2d2_udev
# [主機] 依畫面上的指令安裝，再重新插拔 U2D2
```

---

## 5. 第一次上機

1. 執行 `ros2 run openarm_teleop openarm_gui --demo`，確認視窗正常。
2. 先不要開 follower 的馬達電源。執行 `ros2 run openarm_teleop openarm_gui --task <任務>`，完成 ① 和 ②。
   零位表的 16 顆都要有數字，顯示「未偵測」表示沒有讀到。
3. 打開 follower 電源，完成 ③ 和 ④。手臂 14 顆要全部致能，兩個夾爪都要就緒。
4. 按 ⑤ 之前，請有人站在急停旁邊。接合後一次只動一個關節，確認 follower 的左右和方向都正確。
   左右相反：回第 4 節重新設定 CAN。方向相反：看第 7 節。
5. 測試緊急停止：按 ESC，手臂要停在原地，按鈕顯示「已停止（已確認）」。
   再測試實體 E-STOP：斷電、送電、按「復歸手臂」、按「解除」，再按一次 ⑤。
6. 上方的「控制迴圈」應該是綠色，約 100/100Hz。

---

## 6. 錄資料前

- [ ] 量夾爪的過載門檻。夾住實際要用的物品，看錄製頁的夾爪負載，門檻設為該值的 60～80%。
      預設 350 沒有量過。設定方式：
      `./run.sh env GRIPPER_LOAD_THRESHOLD=420 ros2 run openarm_teleop openarm_gui --task med_bottle`
- [ ] 先錄一段短的。存檔後看 log 中的 `[writer] 影像編碼器：…`，確認沒有寫入失敗。
- [ ] 確認錄製頁上方的「力矩記錄 / PWM / 門檻」是這次實驗要用的設定。

---

## 7. 新的手臂

以下數值依手臂而不同，舊的數值不能直接使用。每改一項就測試一次。
檔案在 `ros2_ws/src/openarm_teleop/openarm_teleop/`。

| 檔案 | 項目 | 測試方式 |
|---|---|---|
| `leader_publisher.py` | `MOTOR_CONFIG` 的 `direction` | 一次動一個 leader 關節，follower 要同方向 |
| `bridge.py` | `FOLLOWER_ARM_CONFIG`（馬達型號、CAN ID） | ④ 可以全部致能 |
| `bridge.py` | `JOINT_LIMITS_DEG` | 每個關節慢慢推到極限，要在撞到之前停住 |
| `bridge.py` | `JOINT_MAPPING_SCALE` | leader 轉 30°，follower 轉的角度正確 |
| `bridge.py` | `FOLLOWER_GAINS` | 停住不動時，追隨誤差接近 0 |
| `gripper_node.py` | `*_LEADER_GRIPPER_RANGE_RAD`、`*_GRIPPER_RANGE_DEG` | 扳機全放、全壓時，夾爪全開、全合且不頂住；需要時先用 `gripper_set_zero` |
| `gripper_node.py` | `GRIPPER_PWM_LIMIT`、`GRIPPER_LOAD_THRESHOLD` | 同第 6 節 |

---

## 常見問題

| 狀況 | 處理方式 |
|---|---|
| `ModuleNotFoundError: can` 或 `rclpy` | 在主機上執行了，先用 `./run.sh` 進入容器 |
| `./run.sh` 執行後馬上結束 | 平台判斷錯誤，改用 `PLATFORM=orin ./run.sh` |
| `ros2 run` 找不到 `openarm_*` | 在容器內執行 `cd /workspace && colcon build --symlink-install` |
| 從舊版更新後 `ros2 run` 找不到套件 | 重新執行 `./build.sh`，或在容器內 `source /workspace/install/setup.bash` |
| ① 找不到馬達 | 主機沒有 `/dev/u2d2_leader`，udev 規則沒有安裝 |
| ③ 找不到 CAN 介面 | 主機看不到 CAN（第 2 節），或還沒執行 `identify_hardware --assign` |
| 動右手時左手在動 | 執行 `identify_hardware --assign` |
| 某台相機沒有畫面 | 三台相機接在同一個 hub，側面相機改接另一個 USB 埠 |
| 存檔失敗 | 看 `--check` 的編碼器結果，或用 `./run.sh env OPENARM_VCODEC=h264 ros2 run openarm_teleop openarm_gui ...` |
| 環境變數沒有作用 | 寫在 `./run.sh` 前面了，改成 `./run.sh env 變數=值 指令` |
| 主機上的檔案變成 root 的 | 用 sudo 執行過 `build.sh`，不加 sudo 重新 build |
| 筆電開不出 GUI 視窗 | 主機的 `DISPLAY` 沒有設定 |
