# 雙機資料收集 — 開機操作手冊

筆電（收資料）→ 桌機（GPU 編碼寫 LeRobotDataset）。兩台走 ZMQ（REQ/REP），
筆電**不需要 lerobot**，桌機**不需要 ROS2**。

> **💡 更簡單的替代：單機 raw 落地模式（`--local`）**
> 收資料時完全不碰網路、不做編碼——JPEG 直接串寫本機磁碟（~3-4 MB/s，SSD 零壓力），
> 儲存/丟棄毫秒完成，之後再批次轉檔：
> ```bash
> # 收資料（筆電，不用起桌機 server）
> python follower_data_collect_lerobot_gui.py --local
> # 轉檔（桌機或任何有 lerobot 的機器；雙機就先 rsync raw 目錄過去）
> rsync -av 筆電:~/follower_raw_episodes/ ~/follower_raw_episodes/   # 跨機才需要
> conda activate lerobot310
> python convert_raw_to_lerobot.py
> ```
> raw 目錄（`~/follower_raw_episodes/ep_*`）轉完會搬進 `converted/`，可安全重跑續轉。
> 網路不穩或不想顧桌機 server 時建議直接用這個模式；以下雙機即時流程仍照常可用。

```
┌─────────────── 筆電 ───────────────┐        ┌───────────── 桌機 (RTX 5070 Ti) ─────────────┐
│ ROS2 + USB×3 相機 + GUI            │  ZMQ   │ writer service                              │
│ follower_data_collect_lerobot_gui │ ─────► │ follower_dataset_writer_server              │
│ 錄製中即時 JPEG 壓縮→邊錄邊送     │ :5556  │ 佇列→背景 worker 解JPEG→GPU 硬編→寫入資料集 │
└────────────────────────────────────┘        └──────────────────────────────────────────────┘
```

---

## 前置（只需做一次）

- 兩台的 python env 都要有 `pyzmq`（`pip install pyzmq`）。
- 桌機 writer 跑在 **`lerobot310`**（lerobot 0.4.4，已驗證）。
- 兩台要能互通網路，桌機的 5556 埠沒被防火牆擋。

---

## 步驟 1 — 桌機：啟動 writer service

```bash
conda activate lerobot310
cd ~/openarm/openarm_control/dual_machine
python follower_dataset_writer_server.py --bind 0.0.0.0:5556
```

可選參數：
| 參數 | 預設 | 說明 |
|------|------|------|
| `--bind` | `0.0.0.0:5556` | 監聽位址；`0.0.0.0` 讓筆電連得到，本機自測可用 `127.0.0.1:5556` |
| `--root` | `~/follower_lerobot_dataset` | 資料集目錄；**同一個目錄會自動續錄**（重開沿用同編碼器 hevc_nvenc） |
| `--repo-id` | `openarm/follower_dual` | LeRobot repo_id |

看到這幾行就代表起來了：
```
[writer] listening on tcp://0.0.0.0:5556
[writer] dataset root = /home/hungyu/follower_lerobot_dataset  ...
```

> 查桌機的區網 IP（筆電要用）：`hostname -I` 取第一個像 `192.168.x.x` 的位址。

---

## 步驟 2 — 筆電：先把 ROS2 上游節點跑起來

GUI 需要這些 topic 有資料才錄得到東西：
- action 來源：`/arm_command`(J1-7)、`/gripper_command`(J8) ← leader publisher
- state 來源：`/follower_left_state`、`/follower_right_state`、`/follower_gripper_state`

依你平常的流程啟動 leader / bridge / gripper 節點（`leader_dual_arm_ros2_publisher.py`、
`dual_arm_leader_follower_bridge_fixed.py`、`follower_gripper_node.py`）與 3 支 USB 相機。

> 相機索引不確定就先開 GUI，啟動 log 會印出偵測到的裝置清單，再回填 `Config.USB_CAMERAS`。

---

## 步驟 3 — 筆電：啟動收資料 GUI

```bash
# 筆電端的 env（有 ROS2 + pyzmq + cv2 即可，不需 lerobot）
cd ~/openarm/openarm_control/dual_machine
python follower_data_collect_lerobot_gui.py --server <桌機IP>:5556
```

- `--server` 預設是 `127.0.0.1:5556`（同機自測用）；跨機一定要填**桌機的區網 IP**。
- 連不上會直接報 `無法連上桌機 writer service` 並退出 → 先確認步驟 1 有起來、IP/埠正確。

連上後 GUI「狀態」框會顯示：
```
已寫入 N｜桌機佇列 M
```
- **已寫入 N** = 桌機資料集目前累積的 episode 數（權威計數，重開一致）。
- **桌機佇列 M** = 已送出、桌機還沒編碼寫完的段數；每 3 秒自動更新。
- 佇列 ≥ 5 會變**橙色 `⚠️積壓`**，提示稍等讓桌機消化再繼續錄。

---

## 步驟 4 — 錄一段的流程

1. 填「任務描述」（task）。
2. 按**開始錄製** → 狀態變 `🔴 錄製中`，操作雙臂做示範。
   **錄製期間 frames 就持續同步到桌機**（邊錄邊送），不是錄完才傳。
3. 按**停止** → 若尾巴還沒送完，狀態會短暫顯示 `📤 邊錄邊送中...已同步 x frames`。
4. 按**儲存** → 只補送尾巴 + commit，幾乎立刻完成（`✅ 已排入桌機佇列`）；
   按**丟棄**則通知桌機丟掉這段 staging。桌機收到 commit 後把整段丟進佇列即回，
   背景 worker 才做 GPU 編碼。
   若錄製中網路曾中斷，儲存時會自動退回「整段重送」（`📤 背景重送中... x/y frames`），
   資料不會遺失。
5. 重複 2–4 收多段。「已寫入」會在每段編碼寫完後 +1。

---

## 步驟 5 — 收工

- **桌機**：在 writer service 視窗按 `Ctrl-C` → 會等佇列排空、`finalize()` 後才結束：
  ```
  [writer] 收到結束訊號，等佇列排空後 finalize …
  [writer] finalize 完成，total_episodes=K
  ```
  ⚠️ 別在「桌機佇列 M > 0」時硬關，會丟掉還沒寫完的段。先等筆電上的佇列歸 0。
- **筆電**：關掉 GUI 視窗即可。

---

## 疑難排解

| 症狀 | 原因 / 解法 |
|------|------------|
| GUI 一開就 `無法連上桌機` | 步驟 1 沒起 / IP 或埠錯 / 防火牆擋 5556。桌機先用 `--bind 127.0.0.1` 本機自測。 |
| log 出現 `begin/append 失敗` 或 `桌機 Ns 未回應` | 桌機 writer 掛了或網路斷了（不是資料太大）。**資料不會丟**：該段留在筆電記憶體，桌機恢復後自動重送（狀態列顯示「等桌機恢復後自動重送」）。先檢查桌機 writer 視窗還在不在、`ping 桌機IP` 通不通；常斷建議改接網路線，並用 `iperf3 -c 桌機IP` 確認頻寬 ≥ 50 Mbps。 |
| 「桌機佇列」一直漲不消 | 桌機編碼跟不上；放慢錄製節奏，等橙色警示解除。 |
| 想確認有沒有用到 GPU 硬編 | 桌機 log 應出現 `vcodec=hevc_nvenc`（新建）或 `續錄沿用編碼器 vcodec=hevc_nvenc`（重開續錄）。 |
| 讀資料集/播影片報 `libav*.so missing` | 已知：`lerobot310` 的 torchcodec **解碼**路徑壞，只影響讀取/訓練，不影響本流程的寫入。影片檔本身正常（可用 PyAV/一般播放器開）。 |
| 想換成最高相容編碼（瀏覽器/HF viewer） | 改 `follower_lerobot_common.py` 的 `Config.VIDEO_CODEC = "h264_nvenc"`（檔案較大但到處能播）。 |

---

## 不接硬體想先測管線（煙霧測試）

用模擬 client 合成 state/影像，走與 GUI 相同的 ZMQ 協定餵桌機，不需 ROS2/相機：

```bash
# 桌機先照步驟 1 起 server（可指 --root 到一個測試目錄）
conda activate lerobot310
python <scratchpad>/sim_collect_client.py --server 127.0.0.1:5556 --episodes 2 --frames 45
```
（`sim_collect_client.py` 目前在本次 session 的 scratchpad；要常用的話可收進 repo。）
