#!/usr/bin/env python3
"""
follower_data_collect_lerobot_gui.py - Follower 雙臂數據收集 GUI（LeRobot API 版）

這是 follower_data_collect_gui.py 的改寫版本：
  - 舊版：錄成自訂 data.json + *.mp4，再用 convert_to_lerobot_v2.py 事後轉檔。
  - 本版：錄製時「直接」寫進 lerobot 的 LeRobotDataset，省掉中間格式與轉換步驟，
          產物即為標準 LeRobot v2 資料集（GR00T / Isaac GROOT 相容）。

訂閱 Follower 的實際狀態（不是 Leader 指令），雙臂（左 8 + 右 8 = 16 關節）。

ROS2 Topics（關節走 ROS）：
  訂閱：
    - /arm_command             (Leader J1-J7，左右交錯 14 關節 → arm action 來源)
    - /gripper_command         (Leader J8 夾爪，2 關節 → gripper action 來源)
    - /follower_left_state     (左臂實測狀態，8 關節 → arm state 來源)
    - /follower_right_state    (右臂實測狀態，8 關節 → arm state 來源)
    - /follower_gripper_state  (夾爪實測狀態，2 關節 → gripper state 來源)

相機：直接用 cv2.VideoCapture 抓 USB 廣角 RGB 相機（不走 ROS、不用 cv_bridge）。
  切換/對應相機 → 改 Config.USB_CAMERAS（key→device index）。

輸出（LeRobot v2 標準結構）：
  ~/follower_lerobot_dataset/
    ├── data/chunk-000/episode_000000.parquet
    ├── videos/chunk-000/observation.images.*/episode_000000.mp4
    └── meta/{info.json, episodes.jsonl, tasks.jsonl, stats.json ...}

資料語義（實測校正後，符合 §5.1/§5.2）：
  - observation.state  = 當下 follower 關節實測 position（/follower_*_state = motor.pos）
  - action             = 原始 Leader 指令 /joint_command（= 真實關節角 θ）
  ★ 實測確認：raw /joint_command == sim joint_pos == /follower_state == θ（真實角，同空間）。
    sim 也是用「同一隻實體 leader」的 raw /joint_command 驅動，所以 action 兩階段是同一個訊號、自動對齊。
  ⚠️ 不要用 /follower_*_command（= leader×scale）當 action：那是 bridge 內部給馬達的「放大編碼值」，
     不是關節角；JOINT_MAPPING_SCALE 是真機馬達的內部命令校正，不該進資料集。
  ⚠️ /joint_command 為「左右交錯」順序、關節名 openarm_left_*/openarm_right_*，
     依關節名映射到 16 維 canonical（左 8 + 右 8，見 Config.LEADER_TO_ACTION_INDEX）。
  ⚠️ 在收到第一筆 /joint_command 之前不錄製（避免把全零當成 action）。

作者：OpenArm Project
日期：2026-06-15
版本：Follower Dual-Arm LeRobot v1.0
"""

import argparse
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import cv2
import time
import queue
import sys
import threading

# 共用設定 + ZMQ 線路工具（Config/相機設定/JPEG/pickle-over-zmq）。
# 筆電端不再需要 lerobot：LeRobotWriter 只在桌機 writer service 使用。
from follower_lerobot_common import Config, jpeg_encode, send_obj, recv_obj

# GUI
import tkinter as tk
from tkinter import ttk, filedialog
from PIL import Image as PILImage, ImageTk

# 嘗試導入 pynput
try:
    from pynput import keyboard
    PYNPUT_AVAILABLE = True
except ImportError:
    PYNPUT_AVAILABLE = False
    print("Warning: pynput not installed, global keyboard shortcuts disabled")

# ==========================================
# USB 相機管理（cv2.VideoCapture，背景執行緒更新最新 frame）
# ==========================================

def letterbox(img, out_w, out_h):
    """等比例縮放後置中補黑邊到 (out_h, out_w)，保留完整視野（不裁切、不變形）。"""
    h, w = img.shape[:2]
    if (w, h) == (out_w, out_h):
        return img
    scale = min(out_w / w, out_h / h)
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    img = cv2.resize(img, (new_w, new_h))
    canvas = np.zeros((out_h, out_w, 3), dtype=img.dtype)
    x0, y0 = (out_w - new_w) // 2, (out_h - new_h) // 2
    canvas[y0:y0 + new_h, x0:x0 + new_w] = img
    return canvas


class USBCameraManager:
    """依 Config.USB_CAMERAS（key→device index）開啟對應的 USB 廣角 RGB 相機。

    切換相機：改 Config.USB_CAMERAS 即可——填 int（裝置索引）或路徑字串綁定特定裝置、
    None 自動指派、對應不到裝置就停用該路。每路一條背景執行緒持續 cap.read() 更新 frame。
    """

    def __init__(self, camera_config, width, height, fps):
        self.width, self.height, self.fps = width, height, fps
        self._caps = {}             # key -> cv2.VideoCapture
        self._frames = {}           # key -> np.ndarray (最新 RGB uint8)
        self._active_keys = []      # 實際成功啟動的相機 key（依設定順序）
        self._lock = threading.Lock()
        self._running = False
        self._threads = []
        self._assign_and_start(camera_config)

    def _assign_and_start(self, camera_config):
        self._running = True
        for key, device in camera_config.items():
            if device is None:
                print(f"[USBCamera] {key}: 未設定裝置，略過")
                continue
            self._start_one(key, device)

    def _start_one(self, key, device):
        cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not cap.isOpened():
            print(f"[USBCamera] {key} (device {device}) 開啟失敗，略過")
            return
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap_w, cap_h = Config.CAPTURE_RESOLUTIONS.get(key, (self.width, self.height))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cap_w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cap_h)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        # 不可設 1：V4L2 佇列只有一個 buffer 時，本執行緒握著它處理的期間驅動程式沒有
        # 空 buffer 可放下一張影格，那張就被丟掉 → 實得幀率剛好砍半
        # （實測 side 1080p：BUFFERSIZE=1 → 14.9fps，=4 → 29.7fps）。
        # 背景執行緒持續 drain，佇列不會積壓，所以加深 buffer 不會增加延遲。
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 4)
        self._caps[key] = cap
        self._active_keys.append(key)
        t = threading.Thread(target=self._poll_loop, args=(key, cap), daemon=True)
        t.start()
        self._threads.append(t)
        print(f"[USBCamera] {key} ← device {device} 已啟動")

    def _poll_loop(self, key, cap):
        while self._running:
            ret, frame = cap.read()
            if not ret:
                if not self._running:
                    break
                continue
            img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            if key == Config.SIDE_CAM_KEY:
                img = cv2.rotate(img, cv2.ROTATE_180)
            img = letterbox(img, self.width, self.height)
            with self._lock:
                self._frames[key] = np.ascontiguousarray(img)

    def active_keys(self):
        return list(self._active_keys)

    def get(self, key):
        with self._lock:
            img = self._frames.get(key)
            return None if img is None else img.copy()

    def stop(self):
        self._running = False
        for cap in self._caps.values():
            try:
                cap.release()
            except Exception:
                pass


# ==========================================
# ROS2 數據收集節點
# ==========================================

class FollowerDataCollectorNode(Node):
    def __init__(self):
        super().__init__('follower_dual_lerobot_collector')


        # State 緩衝（follower 實測）- 16 個關節（左 8 + 右 8）
        self.current_left_positions = np.zeros(Config.NUM_JOINTS_PER_ARM, dtype=np.float32)
        self.current_right_positions = np.zeros(Config.NUM_JOINTS_PER_ARM, dtype=np.float32)

        # Action 緩衝（原始 Leader 指令 /joint_command，已依名稱映射到 16 維 canonical）
        self.current_action = np.zeros(Config.NUM_JOINTS, dtype=np.float32)
        self.command_received = False

        # 相機：cv2.VideoCapture 直抓 USB 廣角 RGB（依 Config.USB_CAMERAS 開啟對應裝置）
        self.camera_manager = USBCameraManager(
            Config.USB_CAMERAS, Config.IMAGE_WIDTH, Config.IMAGE_HEIGHT, Config.TARGET_FPS)

        # 錄製狀態
        self.is_recording = False
        self.frame_count = 0

        # Episode 緩衝（先存記憶體，save 時才一次寫入 LeRobotDataset；discard 直接丟）
        self.episode_data = self._empty_episode()

        # 鎖
        self.lock = threading.Lock()

        # 訂閱 Leader 指令（action 來源 = 真實關節角）
        self.create_subscription(JointState, Config.LEADER_COMMAND_TOPIC, self.leader_command_callback, 10)
        # 夾爪 action：映射後的 follower 指令角度（index 7, 15）
        self.create_subscription(JointState, Config.GRIPPER_COMMAND_TOPIC, self.gripper_command_callback, 10)

        # 訂閱 Follower 狀態（state 來源）
        self.create_subscription(JointState, Config.LEFT_STATE_TOPIC, self.left_state_callback, 10)
        self.create_subscription(JointState, Config.RIGHT_STATE_TOPIC, self.right_state_callback, 10)
        # 夾爪 state：實測回饋（index 7, 15）
        self.create_subscription(JointState, Config.GRIPPER_STATE_TOPIC, self.gripper_state_callback, 10)

        # 錄製定時器
        self.create_timer(1.0 / Config.TARGET_FPS, self.recording_callback)

        self.get_logger().info("FollowerDataCollectorNode (LeRobot) initialized")
        self.get_logger().info(f"arm action   ← {Config.LEADER_COMMAND_TOPIC}")
        self.get_logger().info(f"gripper action ← {Config.GRIPPER_COMMAND_TOPIC}")
        self.get_logger().info(f"arm state    ← {Config.LEFT_STATE_TOPIC} / {Config.RIGHT_STATE_TOPIC}")
        self.get_logger().info(f"gripper state ← {Config.GRIPPER_STATE_TOPIC}")

    @staticmethod
    def _empty_episode():
        return {
            'timestamps': [],
            'states': [],
            'actions': [],
            'left_gripper_images': [],
            'right_gripper_images': [],
            'side_images': [],
        }

    def left_state_callback(self, msg):
        # 只取 joint1-7（arm），index 7 由 gripper_state_callback 填
        with self.lock:
            n = min(len(msg.position), Config.NUM_JOINTS_PER_ARM - 1)
            self.current_left_positions[:n] = np.array(msg.position[:n], dtype=np.float32)

    def right_state_callback(self, msg):
        with self.lock:
            n = min(len(msg.position), Config.NUM_JOINTS_PER_ARM - 1)
            self.current_right_positions[:n] = np.array(msg.position[:n], dtype=np.float32)

    def gripper_state_callback(self, msg):
        """夾爪實測位置 → state index 7 (left) / 15 (right)"""
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                if name == 'left_gripper':
                    self.current_left_positions[7] = float(pos)
                elif name == 'right_gripper':
                    self.current_right_positions[7] = float(pos)

    def gripper_command_callback(self, msg):
        """leader 夾爪原始角度（/gripper_command）→ action index 7 (left) / 15 (right)"""
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                if name == 'openarm_left_finger_joint1':
                    self.current_action[7] = float(pos)
                elif name == 'openarm_right_finger_joint1':
                    self.current_action[15] = float(pos)

    def leader_command_callback(self, msg):
        """接收 Leader 指令 /joint_command（= 真實關節角 θ），依關節名映射到 16 維 action。

        /joint_command 為交錯順序、使用 openarm_* 命名，用 name→index 對應，
        不依賴 position 的排列順序；未在對應表中的名稱忽略。
        """
        n = min(len(msg.name), len(msg.position))
        with self.lock:
            for i in range(n):
                idx = Config.LEADER_TO_ACTION_INDEX.get(msg.name[i])
                if idx is not None:
                    self.current_action[idx] = float(msg.position[i])
            self.command_received = True

    def detected_cameras(self):
        """回傳實際啟動的 USB 相機 key 集合（由 manager 決定）。"""
        return set(self.camera_manager.active_keys())

    def recording_callback(self):
        if not self.is_recording:
            return

        with self.lock:
            # 還沒收到任何控制器目標時不錄（避免把全零當 action）
            if not self.command_received:
                return

            # state = 當下 follower 實測（左 8 + 右 8）
            current_state = np.concatenate([
                self.current_left_positions,
                self.current_right_positions
            ]).astype(np.float32)
            # action = 原始 Leader 指令 /joint_command（真實角 θ，已映射成 16 維 canonical）
            current_action = self.current_action.copy()

        # 相機 frame 由 manager 取（自帶鎖，在 node lock 外抓，避免跨鎖）；
        # 立刻 JPEG 壓縮存 bytes（省筆電 RAM ~10x、儲存時直接把 bytes 送桌機，不再本地 h264）。
        # 顯示走 camera_manager.get() 即時串流、不受影響。inactive 相機 get() 回 None → jpeg None。
        left_gripper_jpg = jpeg_encode(self.camera_manager.get(Config.LEFT_GRIPPER_CAM_KEY))
        right_gripper_jpg = jpeg_encode(self.camera_manager.get(Config.RIGHT_GRIPPER_CAM_KEY))
        side_jpg = jpeg_encode(self.camera_manager.get(Config.SIDE_CAM_KEY))

        # 記錄數據：state = 當下實測 proprioception；action = Leader 指令
        self.episode_data['timestamps'].append(time.time())
        self.episode_data['states'].append(current_state)
        self.episode_data['actions'].append(current_action)
        self.episode_data['left_gripper_images'].append(left_gripper_jpg)
        self.episode_data['right_gripper_images'].append(right_gripper_jpg)
        self.episode_data['side_images'].append(side_jpg)

        self.frame_count += 1

    def start_recording(self):
        """開始錄製並回傳本段的 episode buffer 引用（給邊錄邊送的串流執行緒讀）。

        錄製迴圈對各 list 只做 append（CPython 下原子），串流端讀 [sent:end]
        切片安全；後續 start_recording 會換新 dict，不影響舊引用。
        """
        with self.lock:
            self.is_recording = True
            self.frame_count = 0
            self.episode_data = self._empty_episode()
            return self.episode_data

    def stop_recording(self):
        with self.lock:
            self.is_recording = False
        return self.frame_count

    def take_episode(self):
        """取出並清空當前 episode 緩衝（save 用）"""
        with self.lock:
            data = self.episode_data
            self.episode_data = self._empty_episode()
            self.frame_count = 0
            return data

    def clear_episode(self):
        with self.lock:
            self.episode_data = self._empty_episode()
            self.frame_count = 0

    def get_joint_positions(self):
        with self.lock:
            return np.concatenate([
                self.current_left_positions,
                self.current_right_positions
            ])

    def has_command(self):
        with self.lock:
            return self.command_received

    def get_left_gripper_image(self):
        return self.camera_manager.get(Config.LEFT_GRIPPER_CAM_KEY)

    def get_right_gripper_image(self):
        return self.camera_manager.get(Config.RIGHT_GRIPPER_CAM_KEY)

    def get_side_image(self):
        return self.camera_manager.get(Config.SIDE_CAM_KEY)


# ==========================================
# Episode 傳送（ZMQ REQ → 桌機 writer service）
# ==========================================

class EpisodeSender:
    """把 episode（影像已 JPEG 壓縮）送到桌機 follower_dataset_writer_server.py。

    改寫自 openarm_smolvla_deploy/openarm_zmq_ros2_client.py 的 ZMQLink：
      - REQ/REP + pickle，持久 socket。
      - hello 交握由桌機建立/載入 dataset，回權威 camera_keys 與已寫入 episode 數。
      - begin/append_slice/commit/abort 供「邊錄邊送」串流用：錄製中就持續 append，
        儲存時只補送尾巴 + commit（桌機把整段丟進佇列、背景 worker 才做 GPU 編碼）。
      - send_episode() 為整段重送 fallback（串流中途失敗時用，內含 begin→append→commit）。
    筆電端不做任何 h264 編碼、不需要 lerobot。
    """

    APPEND_BATCH = 100      # 每則 append 最多送多少 frames（pickle 短、GIL 佔用短）
    STREAM_BATCH_MIN = 15   # 邊錄邊送：湊滿約 0.5 秒再送，避免高頻小 RPC

    # 逾時分級：append 資料量大給足 30s（走 socket 預設）；控制訊息（begin/commit/
    # status）幾十 byte，桌機正常時毫秒級回，5s 沒回就是掛了，不用陪 30 秒；
    # ping 只做存活探測，再短。
    CONTROL_TIMEOUT_MS = 5000
    PING_TIMEOUT_MS = 2000

    # 相機 key → episode_data 影像欄位
    _CAM_FIELD = {
        Config.LEFT_GRIPPER_CAM_KEY: 'left_gripper_images',
        Config.RIGHT_GRIPPER_CAM_KEY: 'right_gripper_images',
        Config.SIDE_CAM_KEY: 'side_images',
    }

    def __init__(self, server, camera_keys, timeout_ms=30000):
        import zmq
        self._zmq = zmq
        self._server = server
        self._timeout_ms = timeout_ms
        self.ctx = zmq.Context()
        self.sock = None
        self._new_socket()

        resp = self._rpc({"cmd": "hello", "camera_keys": list(camera_keys)})
        # 以桌機（dataset）為權威：相機 key 與 episode 計數都聽桌機的
        self.camera_keys = resp.get("camera_keys", list(camera_keys))
        self.written = resp.get("written", 0)
        self.queued = resp.get("queued", 0)
        print(f"[sender] 已連桌機 tcp://{server}｜camera_keys={self.camera_keys}｜"
              f"已寫入={self.written} 佇列={self.queued}")

    def _new_socket(self):
        """（重）建立 REQ socket。REQ/REP 是嚴格 lock-step，任一次逾時就會卡在錯誤狀態，
        必須丟掉重建才能復原，否則之後連儲存都會失敗。"""
        if self.sock is not None:
            try:
                self.sock.close(0)
            except Exception:  # noqa: BLE001
                pass
        self.sock = self.ctx.socket(self._zmq.REQ)
        self.sock.setsockopt(self._zmq.RCVTIMEO, self._timeout_ms)
        self.sock.setsockopt(self._zmq.SNDTIMEO, self._timeout_ms)
        self.sock.setsockopt(self._zmq.LINGER, 0)
        self.sock.connect(f"tcp://{self._server}")

    def _rpc(self, obj, timeout_ms=None):
        """一問一答 RPC。timeout_ms 覆蓋預設收包逾時（None = socket 預設 30s）。"""
        tmo = self._timeout_ms if timeout_ms is None else timeout_ms
        try:
            send_obj(self.sock, obj)
            if not self.sock.poll(tmo, self._zmq.POLLIN):
                raise TimeoutError(
                    f"桌機 {tmo/1000:.0f}s 未回應（cmd={obj.get('cmd')}）")
            resp = recv_obj(self.sock)
        except Exception:
            # 逾時/連線問題會讓 REQ socket 卡死 → 重建 socket 讓後續請求能復原
            self._new_socket()
            raise
        if not resp.get("ok"):
            raise RuntimeError("writer server: " + str(resp.get("error")))
        return resp

    def ping(self):
        """存活探測：桌機短時間內有回應就 True，任何錯誤都回 False。"""
        try:
            self._rpc({"cmd": "ping"}, timeout_ms=self.PING_TIMEOUT_MS)
            return True
        except Exception:  # noqa: BLE001
            return False

    def cam_fields(self):
        """回傳桌機認可的相機路 → episode_data 影像欄位。"""
        return {k: self._CAM_FIELD[k] for k in self.camera_keys if k in self._CAM_FIELD}

    def begin(self, task):
        """在桌機開一個 staging session，回傳 sid。"""
        return self._rpc({"cmd": "begin", "task": task},
                         timeout_ms=self.CONTROL_TIMEOUT_MS)["sid"]

    def append_slice(self, sid, episode_data, start, end):
        """把 episode_data 的 [start:end) 送進桌機 staging。"""
        images = {}
        for cam_key, field in self.cam_fields().items():
            buf = episode_data.get(field, [])
            images[cam_key] = [buf[i] if i < len(buf) else None for i in range(start, end)]
        self._rpc({
            "cmd": "append",
            "sid": sid,
            "states": episode_data['states'][start:end],
            "actions": episode_data['actions'][start:end],
            "images": images,
        })

    def commit(self, sid, task):
        """把 staging 整段丟進桌機編碼佇列。task 覆蓋 begin 時的任務文字
        （邊錄邊送時 begin 在錄製開始，使用者可能事後才改文字）。
        回傳 (frames, written, queued)。"""
        resp = self._rpc({"cmd": "commit", "sid": sid, "task": task},
                         timeout_ms=self.CONTROL_TIMEOUT_MS)
        self.written = resp.get("written", self.written)
        self.queued = resp.get("queued", self.queued)
        return resp.get("frames", 0), self.written, self.queued

    def abort(self, sid):
        """丟棄桌機 staging（best effort，失敗不 raise）。"""
        try:
            self._rpc({"cmd": "abort", "sid": sid},
                      timeout_ms=self.CONTROL_TIMEOUT_MS)
        except Exception:  # noqa: BLE001
            pass

    def send_episode(self, episode_data, task, progress_cb=None):
        """整段重送 fallback：串流中途失敗時，把整段 episode 分批送到桌機佇列。
        回傳 (frames, written, queued)。progress_cb(sent, total) 可選。"""
        num_frames = len(episode_data['states'])
        if num_frames == 0:
            return 0, self.written, self.queued

        sid = self.begin(task)
        try:
            for start in range(0, num_frames, self.APPEND_BATCH):
                end = min(start + self.APPEND_BATCH, num_frames)
                self.append_slice(sid, episode_data, start, end)
                if progress_cb:
                    progress_cb(end, num_frames)
            return self.commit(sid, task)
        except Exception:
            # 送到一半失敗 → 請桌機丟棄 staging，此段視為未存、可重錄
            self.abort(sid)
            raise

    def status(self):
        """向桌機查詢 (written, queued)。連線出錯時回上次已知值。"""
        try:
            resp = self._rpc({"cmd": "status"}, timeout_ms=self.CONTROL_TIMEOUT_MS)
            self.written = resp.get("written", self.written)
            self.queued = resp.get("queued", self.queued)
        except Exception:  # noqa: BLE001
            pass
        return self.written, self.queued

    def close(self):
        try:
            self.sock.close(0)
            self.ctx.term()
        except Exception:  # noqa: BLE001
            pass


class EpisodeStream:
    """一段 episode 的「邊錄邊送」狀態：buffer 引用 + 已送進度 + 最終決定。

    錄製開始時建立並排進串流佇列；串流執行緒錄製中就持續把新 frames append 到
    桌機 staging，使用者按「儲存/丟棄」後才 commit/abort。episode_data 是 node
    當段 buffer 的引用：node 只 append、不改既有元素，串流端讀切片安全。
    """

    def __init__(self, episode_data, task):
        self.episode_data = episode_data
        self.task = task               # begin 用；save 時更新成最終文字（commit 覆蓋）
        self.sent = 0                  # 已 append 到桌機的 frames 數
        self.broken = False            # begin/append 失敗 → save 時整段重送
        self.finished = threading.Event()   # 錄製已停止（不會再有新 frame）
        self._decision = None          # None（未定）/ 'save' / 'discard'
        self._decision_evt = threading.Event()

    def decide(self, decision):
        self._decision = decision
        self.finished.set()
        self._decision_evt.set()

    @property
    def decision(self):
        return self._decision

    def decided(self):
        return self._decision is not None

    def wait_decision(self, timeout):
        self._decision_evt.wait(timeout)

    def frames_ready(self, cam_fields):
        """目前各欄位都齊的 frames 數（錄製迴圈依序 append 各 list，取 min 保證一致）。"""
        d = self.episode_data
        lens = [len(d['states']), len(d['actions'])]
        lens += [len(d[f]) for f in cam_fields.values()]
        return min(lens)


# ==========================================
# GUI 應用程式
# ==========================================

class NoCameraError(RuntimeError):
    """啟動時沒偵測到任何相機 → 中止，不連桌機、不建立資料集。"""


class FollowerRecorderGUI:
    def __init__(self, server, local_dir=None):
        self.server = server
        self.local_dir = local_dir

        # ROS2 初始化
        rclpy.init()
        self.node = FollowerDataCollectorNode()

        # ROS2 spin 執行緒
        self.ros_thread = threading.Thread(target=self._ros_spin, daemon=True)
        self.ros_thread.start()

        # 相機：USBCameraManager 啟動時已決定哪些 key 成功開啟（無需等待）
        detected = self.node.detected_cameras()
        # 固定相機順序：左夾爪 / 右夾爪 / 側面
        ordered = [Config.LEFT_GRIPPER_CAM_KEY, Config.RIGHT_GRIPPER_CAM_KEY, Config.SIDE_CAM_KEY]
        self.camera_keys = [k for k in ordered if k in detected]

        # 防呆：沒偵測到任何相機就不要連桌機、不要建立資料集。
        # （否則會建出只有 state/action、沒有 observation.images.* 的殘缺資料集，
        #   且桌機一旦建好就固定該結構，後續即使接上相機也不會補影像欄位。）
        if not self.camera_keys:
            raise NoCameraError(
                "沒有偵測到任何相機，已中止（避免建立沒有影像的資料集）。\n"
                f"  期望的相機路徑（Config.USB_CAMERAS）：\n"
                + "\n".join(f"    {k}: {p}" for k, p in Config.USB_CAMERAS.items())
                + "\n  請確認：USB 相機已接上、by-path 路徑正確（可用 `ls /dev/video*` 查），"
                "再重開。若只想錄關節請自行放寬此檢查。"
            )
        print(f"啟用相機：{self.camera_keys}")

        if local_dir:
            # 單機模式：raw episodes 直接落地本機磁碟（零編碼、零網路），
            # 之後用 convert_raw_to_lerobot.py 批次轉檔
            from local_episode_sink import LocalEpisodeSink
            self.sender = LocalEpisodeSink(local_dir, self.camera_keys)
        else:
            # 連桌機 writer service（由桌機建立/載入 dataset、做 GPU 編碼與寫入）
            self.sender = EpisodeSender(server, self.camera_keys)
        self.camera_keys = self.sender.camera_keys  # 以落地端實際為準
        self.queued_count = self.sender.queued

        # 建立主視窗
        self.root = tk.Tk()
        self.root.title(f"Follower Data Recorder - Dual Arm (→ {local_dir or server})")
        self.root.geometry("1800x1000")
        self.root.minsize(1400, 800)
        self.root.configure(bg='#2b2b2b')

        # 樣式設定
        self.style = ttk.Style()
        self.style.theme_use('clam')
        self.configure_styles()

        # 狀態變數
        self.episode_count = self.sender.written
        self.task_description = tk.StringVar(value=Config.DEFAULT_TASK)
        self.dataset_dir = tk.StringVar(
            value=(f"local {local_dir} (raw, convert later)" if local_dir
                   else f"{server}  (writer {Config.DATASET_DIR})"))
        self.is_recording = False
        # 邊錄邊送：開始錄製就對桌機 begin，串流執行緒錄製中持續 append 新 frames，
        # 按「儲存」只補送尾巴 + commit（近即時）、按「丟棄」abort。
        # REQ socket 是嚴格 lock-step，串流與佇列輪詢共用同一顆 → 用 _sock_lock 互斥。
        self._active_stream = None       # 當前錄製段的 EpisodeStream
        self._streams_inflight = 0       # 尚未收尾（commit/abort 完成）的串流數
        self._stream_queue = queue.Queue()
        self._sock_lock = threading.Lock()
        self._stream_thread = threading.Thread(target=self._stream_worker, daemon=True)
        self._stream_thread.start()

        # 建立 GUI 元件
        self.create_widgets()

        # 開始更新迴圈
        self.update_display()
        # 背景輪詢桌機佇列深度（讓積壓警告能隨佇列消化自動更新/解除）
        self.root.after(3000, self._poll_queue)

    def configure_styles(self):
        # 容器內沒有 Arial/Consolas/中文字型 → 用 Linux 內建的 DejaVu，介面全英文
        self.style.configure('TFrame', background='#2b2b2b')
        self.style.configure('TLabel', background='#2b2b2b', foreground='white', font=('DejaVu Sans', 10))
        self.style.configure('Title.TLabel', font=('DejaVu Sans', 16, 'bold'))
        self.style.configure('Subtitle.TLabel', font=('DejaVu Sans', 12, 'bold'))
        self.style.configure('Status.TLabel', font=('DejaVu Sans', 12))
        self.style.configure('Joint.TLabel', font=('DejaVu Sans Mono', 10))
        self.style.configure('TButton', font=('DejaVu Sans', 11), padding=10)
        self.style.configure('Record.TButton', font=('DejaVu Sans', 14, 'bold'))
        self.style.configure('TEntry', font=('DejaVu Sans', 11))
        self.style.configure('TLabelframe', background='#2b2b2b', foreground='white')
        self.style.configure('TLabelframe.Label', background='#2b2b2b', foreground='white', font=('Arial', 11, 'bold'))

    def create_widgets(self):
        # 主框架
        main_frame = ttk.Frame(self.root, padding=10)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # 左側面板（控制）
        left_panel = ttk.Frame(main_frame, width=450)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))

        # 右側面板（影像 + 關節）
        right_panel = ttk.Frame(main_frame)
        right_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # === 左側面板內容 ===
        title_label = ttk.Label(left_panel, text="Follower Recorder (LeRobot)", style='Title.TLabel')
        title_label.pack(pady=(0, 10))

        info_label = ttk.Label(left_panel, text="(dual-arm data collection)", style='Subtitle.TLabel')
        info_label.pack(pady=(0, 20))

        # 任務設定框
        task_frame = ttk.LabelFrame(left_panel, text="Task", padding=10)
        task_frame.pack(fill=tk.X, pady=(0, 10))

        ttk.Label(task_frame, text="Task description (LeRobot task):").pack(anchor=tk.W)
        task_entry = ttk.Entry(task_frame, textvariable=self.task_description, width=40)
        task_entry.pack(fill=tk.X, pady=(5, 10))

        ttk.Label(task_frame, text="Output (writer / local dir):").pack(anchor=tk.W)
        dir_entry = ttk.Entry(task_frame, textvariable=self.dataset_dir, width=40, state='readonly')
        dir_entry.pack(fill=tk.X, pady=(5, 0))

        cams_text = ", ".join(self.camera_keys) if self.camera_keys else "none"
        ttk.Label(task_frame, text=f"Cameras: {cams_text}").pack(anchor=tk.W, pady=(8, 0))

        # 狀態框
        status_frame = ttk.LabelFrame(left_panel, text="Status", padding=10)
        status_frame.pack(fill=tk.X, pady=(0, 10))

        self.status_label = ttk.Label(status_frame, text="Idle", style='Status.TLabel')
        self.status_label.pack(anchor=tk.W)

        self.episode_label = ttk.Label(status_frame)
        self.episode_label.pack(anchor=tk.W, pady=(5, 0))
        self._refresh_queue_label(self.episode_count, self.queued_count)

        self.frame_label = ttk.Label(status_frame, text="Frames: 0")
        self.frame_label.pack(anchor=tk.W)

        self.duration_label = ttk.Label(status_frame, text="Duration: 0.0 s")
        self.duration_label.pack(anchor=tk.W)

        # 控制按鈕
        control_frame = ttk.LabelFrame(left_panel, text="Recording", padding=10)
        control_frame.pack(fill=tk.X, pady=(0, 10))

        self.record_btn = tk.Button(
            control_frame,
            text="START recording (S)",
            font=('DejaVu Sans', 14, 'bold'),
            bg='#4CAF50', fg='white', activebackground='#45a049',
            command=self.toggle_recording, height=2
        )
        self.record_btn.pack(fill=tk.X, pady=(0, 10))

        btn_frame = ttk.Frame(control_frame)
        btn_frame.pack(fill=tk.X)

        self.save_btn = tk.Button(
            btn_frame, text="Save (E)", font=('DejaVu Sans', 11),
            bg='#2196F3', fg='white', command=self.save_episode,
            state=tk.DISABLED, width=15
        )
        self.save_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 5))

        self.discard_btn = tk.Button(
            btn_frame, text="Discard (D)", font=('DejaVu Sans', 11),
            bg='#f44336', fg='white', command=self.discard_episode,
            state=tk.DISABLED, width=15
        )
        self.discard_btn.pack(side=tk.LEFT, expand=True, fill=tk.X)

        # 快捷鍵說明
        hotkey_frame = ttk.LabelFrame(left_panel, text="Hotkeys", padding=10)
        hotkey_frame.pack(fill=tk.X)
        for key, desc in [("S", "start / stop recording"), ("E", "save episode"),
                          ("D", "discard episode"), ("Q", "quit")]:
            ttk.Label(hotkey_frame, text=f"[{key}] {desc}").pack(anchor=tk.W)

        # === 右側面板內容 ===
        joints_container = ttk.Frame(right_panel)
        joints_container.pack(fill=tk.X, pady=(0, 10))

        # 左手臂關節
        left_joints_frame = ttk.LabelFrame(joints_container, text="Follower Left Arm (deg)", padding=10)
        left_joints_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

        self.left_joint_labels = []
        for i in range(Config.NUM_JOINTS_PER_ARM):
            frame = ttk.Frame(left_joints_frame)
            frame.pack(fill=tk.X, pady=2)
            ttk.Label(frame, text=f"J{i+1}:", width=5).pack(side=tk.LEFT)
            value_label = ttk.Label(frame, text="0.00°", style='Joint.TLabel', width=10)
            value_label.pack(side=tk.LEFT)
            progress = ttk.Progressbar(frame, length=120, mode='determinate')
            progress.pack(side=tk.LEFT, padx=(10, 0), fill=tk.X, expand=True)
            self.left_joint_labels.append((value_label, progress))

        # 右手臂關節
        right_joints_frame = ttk.LabelFrame(joints_container, text="Follower Right Arm (deg)", padding=10)
        right_joints_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.right_joint_labels = []
        for i in range(Config.NUM_JOINTS_PER_ARM):
            frame = ttk.Frame(right_joints_frame)
            frame.pack(fill=tk.X, pady=2)
            ttk.Label(frame, text=f"J{i+1}:", width=5).pack(side=tk.LEFT)
            value_label = ttk.Label(frame, text="0.00°", style='Joint.TLabel', width=10)
            value_label.pack(side=tk.LEFT)
            progress = ttk.Progressbar(frame, length=120, mode='determinate')
            progress.pack(side=tk.LEFT, padx=(10, 0), fill=tk.X, expand=True)
            self.right_joint_labels.append((value_label, progress))

        # 下方：攝影機影像
        cam_frame = ttk.LabelFrame(right_panel, text="Cameras", padding=10)
        cam_frame.pack(fill=tk.BOTH, expand=True)

        _CAM_LABELS = {
            Config.LEFT_GRIPPER_CAM_KEY:  'Left gripper cam',
            Config.RIGHT_GRIPPER_CAM_KEY: 'Right gripper cam',
            Config.SIDE_CAM_KEY:          'Side cam',
        }
        _active_cams = {k: v for k, v in Config.USB_CAMERAS.items() if v is not None}
        _gripper_cams = [k for k in _active_cams if 'gripper' in k]
        _other_cams   = [k for k in _active_cams if 'gripper' not in k]

        self._cam_canvases   = {}   # key → Canvas
        self._cam_canvas_sz  = {}   # key → (w, h)

        if _gripper_cams:
            row = ttk.Frame(cam_frame)
            row.pack(fill=tk.BOTH, expand=True, pady=(0, 5))
            for key in _gripper_cams:
                f = ttk.Frame(row)
                f.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))
                ttk.Label(f, text=_CAM_LABELS.get(key, key)).pack()
                c = tk.Canvas(f, bg='#1a1a1a', highlightthickness=0)
                c.pack(fill=tk.BOTH, expand=True)
                self._cam_canvases[key]  = c
                self._cam_canvas_sz[key] = (400, 300)
                c.bind('<Configure>', lambda e, k=key: self._on_cam_resize(e, k))

        for key in _other_cams:
            f = ttk.Frame(cam_frame)
            f.pack(fill=tk.BOTH, expand=True)
            ttk.Label(f, text=_CAM_LABELS.get(key, key)).pack()
            c = tk.Canvas(f, bg='#1a1a1a', highlightthickness=0)
            c.pack(fill=tk.BOTH, expand=True)
            self._cam_canvases[key]  = c
            self._cam_canvas_sz[key] = (800, 400)
            c.bind('<Configure>', lambda e, k=key: self._on_cam_resize(e, k))

        if not _active_cams:
            ttk.Label(cam_frame, text="No camera connected", foreground='gray').pack(expand=True)

        # 綁定快捷鍵：用 bind_all + keysym（大小寫/輸入法狀態都吃得到），
        # 焦點在文字輸入框時不觸發（否則打任務描述打到 s/e/d 會誤觸錄製）
        self.root.bind_all('<KeyPress>', self._on_hotkey)

        # 開視窗後強制取得鍵盤焦點（容器/XWayland 下 WM 不一定主動給）
        self.root.after(300, self.root.focus_force)

        self._setup_global_keyboard()
        self.root.protocol("WM_DELETE_WINDOW", self.quit_app)

    def _dispatch_hotkey(self, key):
        """統一派發快捷鍵（主執行緒）。tk bind_all 與 pynput 全域監聽是「兩條」路徑：
        視窗有焦點時同一次按鍵會兩邊都觸發 → toggle_recording 開了又立刻停、
        save_episode 第二次跳 modal 警告卡住 GUI。這裡以 300ms 去重（同時擋鍵盤自動重複）。"""
        now = time.monotonic()
        last = getattr(self, '_last_hotkey', {})
        if now - last.get(key, 0.0) < 0.3:
            return
        last[key] = now
        self._last_hotkey = last
        action = {'s': self.toggle_recording, 'e': self.save_episode,
                  'd': self.discard_episode, 'q': self.quit_app}.get(key)
        if action:
            action()

    def _on_hotkey(self, event):
        if isinstance(event.widget, (tk.Entry, ttk.Entry, tk.Text)):
            return  # 正在輸入文字，不當快捷鍵
        self._dispatch_hotkey(event.keysym.lower())

    # ------------------------------------------------------------------
    # 懸浮訊息（toast）：取代 modal 跳窗——不搶焦點、不擋操作、自動消失
    # ------------------------------------------------------------------
    def _toast(self, text, level='info', ms=2500):
        colors = {'info': '#323232', 'warn': '#e65100', 'error': '#b71c1c'}
        old = getattr(self, '_toast_win', None)
        if old is not None:
            try:
                old.destroy()
            except tk.TclError:
                pass
        win = tk.Toplevel(self.root)
        win.overrideredirect(True)  # 無邊框、不進工作列、不搶焦點
        try:
            win.attributes('-topmost', True)
        except tk.TclError:
            pass
        tk.Label(win, text=text, bg=colors.get(level, colors['info']), fg='white',
                 font=('DejaVu Sans', 12, 'bold'), padx=16, pady=8).pack()
        win.update_idletasks()
        x = self.root.winfo_rootx() + (self.root.winfo_width() - win.winfo_width()) // 2
        y = self.root.winfo_rooty() + self.root.winfo_height() - win.winfo_height() - 40
        win.geometry(f'+{max(x, 0)}+{max(y, 0)}')
        self._toast_win = win
        win.after(ms, win.destroy)

    def _confirm_twice(self, action, message):
        """非阻塞二段確認：3 秒內再觸發一次同一動作才算確認（取代 askyesno modal）。"""
        now = time.monotonic()
        pending = getattr(self, '_pending_confirm', {})
        if now - pending.get(action, 0.0) < 3.0:
            pending[action] = 0.0  # 消耗掉，避免第三按又直接通過
            self._pending_confirm = pending
            return True
        pending[action] = now
        self._pending_confirm = pending
        self._toast(message, level='warn', ms=3000)
        return False

    def _setup_global_keyboard(self):
        if PYNPUT_AVAILABLE:
            def on_global_press(key):
                try:
                    ch = key.char
                except AttributeError:
                    return
                if ch in ('s', 'e', 'd', 'q'):
                    # Tk 非執行緒安全 → 丟回主執行緒，由 _dispatch_hotkey 與 bind_all 去重
                    self.root.after(0, lambda c=ch: self._dispatch_hotkey(c))
            self.keyboard_listener = keyboard.Listener(on_press=on_global_press)
            self.keyboard_listener.start()
            print("Global keyboard listener started (S/E/D/Q)")

    def _ros_spin(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def toggle_recording(self):
        if not self.is_recording:
            self.start_recording()
        else:
            self.stop_recording()

    def start_recording(self):
        # 上一段還沒存/丟就直接開錄 → 視同丟棄（與原本清空 buffer 的語義一致），
        # 並讓串流執行緒去 abort 桌機上的 staging。
        if self._active_stream is not None and not self._active_stream.decided():
            self._active_stream.decide('discard')

        self.is_recording = True
        episode_buf = self.node.start_recording()
        # 邊錄邊送：建立本段串流並交給背景執行緒（begin → 錄製中持續 append）
        self._active_stream = EpisodeStream(episode_buf, self.task_description.get())
        self._streams_inflight += 1
        self._stream_queue.put(self._active_stream)
        self.record_btn.config(text="STOP recording (S)", bg='#f44336')
        self.status_label.config(text="RECORDING...")
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def stop_recording(self):
        self.is_recording = False
        frame_count = self.node.stop_recording()
        if self._active_stream is not None:
            self._active_stream.finished.set()  # 通知串流：不會再有新 frame，可送尾巴
        self.record_btn.config(text="START recording (S)", bg='#4CAF50')
        self.status_label.config(text=f"Stopped ({frame_count} frames)")
        if frame_count > 0:
            self.save_btn.config(state=tk.NORMAL)
            self.discard_btn.config(state=tk.NORMAL)

    def _poll_queue(self):
        """每 3 秒向桌機查佇列深度並更新標籤（串流中則跳過，避免 REQ socket 交錯）。
        RPC 丟到背景執行緒：桌機沒回應時逾時發生在背景，不會凍住 GUI 主執行緒。"""
        def _bg():
            if self._sock_lock.acquire(blocking=False):
                try:
                    written, queued = self.sender.status()  # 自帶錯誤吞噬，回上次已知值
                finally:
                    self._sock_lock.release()
                self.root.after(0, lambda: self._refresh_queue_label(written, queued))
        threading.Thread(target=_bg, daemon=True).start()
        self.root.after(3000, self._poll_queue)

    def _refresh_queue_label(self, written, queued):
        """更新「已寫入 N｜桌機佇列 M」標籤；佇列積壓時轉橙色 + 加標記。"""
        self.episode_count = written
        self.queued_count = queued
        over = queued >= Config.QUEUE_WARN_THRESHOLD
        text = f"written {written} | queued {queued}" + ("  [BACKLOG]" if over else "")
        try:
            self.episode_label.config(text=text, foreground=('#ff9800' if over else 'white'))
        except tk.TclError:
            self.episode_label.config(text=text)

    def save_episode(self):
        if self.node.frame_count == 0 or self._active_stream is None:
            self._toast("No data to save", level='warn')
            return
        # 邊錄邊送：大部分 frames 已在錄製時同步到桌機，這裡只更新最終任務文字、
        # 通知串流執行緒「補送尾巴 + commit」，立刻返回 → 馬上可以錄下一段。
        stream = self._active_stream
        stream.task = self.task_description.get()
        stream.decide('save')
        self.node.take_episode()  # 清空 node 指標與計數（stream 仍握有 buffer 引用）
        self._set_send_status("Finalizing... (most frames already synced)")
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def _set_send_status(self, text):
        """更新送出狀態。錄製中不覆蓋「🔴 錄製中」的狀態文字。"""
        if not self.is_recording:
            self.status_label.config(text=text)

    def _stream_worker(self):
        """背景執行緒：依序處理每段錄製的邊錄邊送（begin → 持續 append → commit/abort）。
        所有 GUI 更新都經 root.after 丟回主執行緒（Tk 非執行緒安全）。"""
        while True:
            stream = self._stream_queue.get()
            try:
                self._stream_one(stream)
            except Exception as e:  # noqa: BLE001  單段出錯不能讓串流執行緒死掉
                import traceback
                traceback.print_exc()
                self.root.after(0, lambda err=e: self._on_send_failed(err))
            finally:
                self._streams_inflight -= 1

    def _stream_one(self, stream):
        """單段 episode 的完整生命週期：錄製中持續 append，決定後 commit/abort。

        任一步網路失敗 → stream.broken，資料仍完整留在本地 buffer，
        save 時走 send_episode() 整段重送 fallback；本段永遠不會因串流失敗而遺失。
        """
        cam_fields = self.sender.cam_fields()
        sid = None
        try:
            with self._sock_lock:
                # 先 ping 探測（2s）：桌機不在就立刻進「本地緩衝」模式，
                # 不讓每段錄製都白等 begin 逾時
                if not self.sender.ping():
                    raise TimeoutError("ping 無回應")
                sid = self.sender.begin(stream.task)
        except Exception as e:  # noqa: BLE001
            print(f"[stream] begin 失敗，本段先留在本地、儲存時再送：{e}")
            stream.broken = True

        # 邊錄邊送主迴圈：湊滿 STREAM_BATCH_MIN（或錄製已停止）就 append 一批；
        # 追平且已決定 → 進收尾。
        while True:
            ready = stream.frames_ready(cam_fields)
            avail = ready - stream.sent
            if not stream.broken and avail > 0 and (
                    avail >= EpisodeSender.STREAM_BATCH_MIN or stream.finished.is_set()):
                end = min(stream.sent + EpisodeSender.APPEND_BATCH, ready)
                try:
                    with self._sock_lock:
                        self.sender.append_slice(sid, stream.episode_data, stream.sent, end)
                    stream.sent = end
                    self.root.after(0, lambda s=end: self._set_send_status(
                        f"Streaming... {s} frames synced"))
                except Exception as e:  # noqa: BLE001
                    print(f"[stream] append 失敗，改為儲存時整段重送：{e}")
                    stream.broken = True
                continue
            if stream.decided() and (stream.broken or avail == 0):
                break
            stream.wait_decision(0.05)

        # 收尾：save → commit（broken 則整段重送）；discard → abort
        if stream.decision != 'save':
            if sid is not None:
                with self._sock_lock:
                    self.sender.abort(sid)
            return

        def _progress(sent, total):
            self.root.after(0, lambda s=sent, t=total: self._set_send_status(
                f"Resending... {s}/{t} frames"))

        # 資料完整留在本地 buffer → 送失敗不算遺失：等桌機恢復（ping 通）後自動重送，
        # 直到成功為止。後面段落的儲存會排在佇列裡，等這段送完依序處理。
        attempt = 0
        while True:
            try:
                if stream.broken:
                    if sid is not None:
                        with self._sock_lock:
                            self.sender.abort(sid)
                        sid = None
                    with self._sock_lock:
                        num_frames, written, queued = self.sender.send_episode(
                            stream.episode_data, stream.task, progress_cb=_progress)
                else:
                    try:
                        with self._sock_lock:
                            num_frames, written, queued = self.sender.commit(sid, stream.task)
                    except Exception:
                        # commit 失敗 → 桌機 staging 狀態不明，之後一律走整段重送
                        stream.broken = True
                        raise
                break
            except Exception as e:  # noqa: BLE001
                attempt += 1
                print(f"[stream] 送出失敗（第 {attempt} 次）：{e}，資料保留中，等桌機恢復…")
                self.root.after(0, lambda a=attempt: self._set_send_status(
                    f"Send failed (attempt {a}); data kept, will auto-retry..."))
                while True:
                    time.sleep(3)
                    with self._sock_lock:
                        alive = self.sender.ping()
                    if alive:
                        break

        self.root.after(0, lambda n=num_frames, w=written, q=queued:
                        self._on_send_done(n, w, q))

    def _on_send_done(self, num_frames, written, queued):
        self._refresh_queue_label(written, queued)
        if queued >= Config.QUEUE_WARN_THRESHOLD:
            # 桌機編碼跟不上收集速度 → 狀態列提醒（不跳 modal，避免打斷錄製）
            self._set_send_status(f"Writer backlog: {queued} episodes queued, consider pausing")
        else:
            self._set_send_status(f"Saved / queued ({num_frames} frames)")

    def _on_send_failed(self, err):
        # 資料已被 take_episode 取走且送出失敗 → 此段遺失，需重錄
        self._set_send_status("Send FAILED (episode lost, please re-record)")
        self._toast(f"Send failed: {err} — episode NOT saved, please re-record",
                    level='error', ms=6000)

    def discard_episode(self):
        if not self._confirm_twice('discard', "Press D / Discard again to confirm"):
            return
        if self._active_stream is not None and not self._active_stream.decided():
            self._active_stream.decide('discard')  # 串流執行緒會去 abort 桌機 staging
        self.node.clear_episode()
        self.status_label.config(text="Discarded")
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def update_display(self):
        positions = self.node.get_joint_positions()

        for i, (label, progress) in enumerate(self.left_joint_labels):
            if i < Config.NUM_JOINTS_PER_ARM:
                deg = np.degrees(positions[i])
                label.config(text=f"{deg:+7.2f}°")
                progress['value'] = max(0, min(100, ((deg + 180) / 360) * 100))

        for i, (label, progress) in enumerate(self.right_joint_labels):
            idx = i + Config.NUM_JOINTS_PER_ARM
            if idx < Config.NUM_JOINTS:
                deg = np.degrees(positions[idx])
                label.config(text=f"{deg:+7.2f}°")
                progress['value'] = max(0, min(100, ((deg + 180) / 360) * 100))

        if self.is_recording:
            self.frame_label.config(text=f"Frames: {self.node.frame_count}")
            duration = self.node.frame_count / Config.TARGET_FPS
            self.duration_label.config(text=f"Duration: {duration:.1f} s")
            if not self.node.has_command():
                self.status_label.config(text="Waiting for leader /arm_command...")

        for key, canvas in self._cam_canvases.items():
            try:
                img = self.node.camera_manager.get(key)
                self._render_camera(canvas, self._cam_canvas_sz[key], img, f"camera not ready\n{key}")
            except Exception as e:
                print(f"[UI] {key} 渲染失敗: {e}")

        self.root.after(33, self.update_display)

    def _render_camera(self, canvas, size, image, placeholder):
        # 優先取實際已渲染的 canvas 尺寸，避免 Configure 事件早於 layout 完成
        w = canvas.winfo_width()
        h = canvas.winfo_height()
        if w <= 1 or h <= 1:          # widget 還沒 realize，用記錄的估計值
            w, h = size
        if w <= 50 or h <= 50:
            return
        if image is not None:
            self._update_canvas(canvas, image, w, h)
        else:
            canvas.delete("all")
            canvas.create_text(w // 2, h // 2, text=placeholder,
                               fill='gray', font=('DejaVu Sans', 12), justify=tk.CENTER)

    def _update_canvas(self, canvas, image, width, height):
        width  = max(int(width),  1)
        height = max(int(height), 1)
        if image.ndim == 2:                          # 灰階 → RGB
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
        elif image.shape[2] == 4:                    # RGBA → RGB
            image = image[:, :, :3]
        resized   = cv2.resize(image, (width, height))
        pil_image = PILImage.fromarray(resized.astype('uint8'))
        photo     = ImageTk.PhotoImage(pil_image)
        canvas.delete("all")
        canvas.create_image(0, 0, anchor=tk.NW, image=photo)
        canvas.image = photo

    def _on_cam_resize(self, event, key):
        if event.width > 10 and event.height > 10:
            self._cam_canvas_sz[key] = (event.width, event.height)

    def quit_app(self):
        if self.is_recording:
            if not self._confirm_twice('quit', "Recording! Press Q again to quit anyway"):
                return
        elif self._streams_inflight > 0:
            # 錄製中必有 in-flight 串流，上面已確認過 → 用 elif 避免連問兩次
            if not self._confirm_twice(
                    'quit', "Episode still sending / unsaved — press Q again to quit"):
                return
        try:
            self.sender.close()  # 關 ZMQ 連線；資料集 finalize 由桌機 writer service 負責
        except Exception as e:  # noqa: BLE001
            print(f"sender 關閉略過：{e}")
        try:
            self.node.camera_manager.stop()  # 釋放 USB 相機 VideoCapture
        except Exception as e:  # noqa: BLE001
            print(f"相機關閉略過：{e}")
        self.root.destroy()
        self.node.destroy_node()
        rclpy.shutdown()

    def run(self):
        self.root.mainloop()


# ==========================================
# 主程式
# ==========================================

def main():
    ap = argparse.ArgumentParser(
        description="Follower 雙臂數據收集 GUI（雙機：JPEG 送桌機 GPU 編碼；"
                    "單機 --local：raw 落地本機、事後批次轉檔）")
    ap.add_argument("--server", default=Config.REMOTE_WRITER,
                    help=f"桌機 writer service host:port（預設 {Config.REMOTE_WRITER}）")
    ap.add_argument("--local", nargs="?", const=Config.RAW_EPISODES_DIR, default=None,
                    metavar="DIR",
                    help="單機模式：不連桌機，raw episodes 直接落地本機"
                         f"（預設目錄 {Config.RAW_EPISODES_DIR}），"
                         "之後用 convert_raw_to_lerobot.py 批次轉檔")
    args = ap.parse_args()

    print("=" * 70)
    print("  Follower Data Recorder - Dual Arm（筆電端 / 只管收資料）")
    print("=" * 70)
    print()
    print(f"任務：{Config.ACTIVE_TASK}   (OPENARM_TASK)")
    print(f"  語言指令：{Config.DEFAULT_TASK!r}")
    print(f"  raw 落地：{Config.RAW_EPISODES_DIR}")
    print(f"  repo_id ：{Config.REPO_ID}")
    print()
    print("action 來源（leader 原始角度）：")
    print(f"  arm J1-J7:   {Config.LEADER_COMMAND_TOPIC}  (openarm_left/right_joint1-7)")
    print(f"  gripper J8:  {Config.GRIPPER_COMMAND_TOPIC}  (openarm_left/right_finger_joint1)")
    print("state 來源（follower 實測）：")
    print(f"  arm J1-J7:   {Config.LEFT_STATE_TOPIC} / {Config.RIGHT_STATE_TOPIC}")
    print(f"  gripper J8:  {Config.GRIPPER_STATE_TOPIC}  (left_gripper / right_gripper)")
    print()
    if args.local:
        print(f"單機模式：raw episodes 落地 {args.local}（零編碼、零網路）")
        print("轉檔：python convert_raw_to_lerobot.py")
    else:
        print("影像 JPEG 壓縮後送桌機 writer service（桌機 GPU 編碼 + 寫入 LeRobotDataset）：")
        print(f"  server  = {args.server}")
        print(f"  repo_id = {Config.REPO_ID}")
    print("=" * 70)
    print()

    try:
        app = FollowerRecorderGUI(server=args.server, local_dir=args.local)
    except NoCameraError as e:
        print(f"✗ {e}")
        sys.exit(2)
    except Exception as e:
        if args.local:
            print(f"啟動失敗：{e}")
        else:
            print(f"無法連上桌機 writer service（{args.server}）：{e}")
            print("請先在桌機啟動：python follower_dataset_writer_server.py --bind 0.0.0.0:5556")
        sys.exit(1)
    app.run()


if __name__ == '__main__':
    main()
