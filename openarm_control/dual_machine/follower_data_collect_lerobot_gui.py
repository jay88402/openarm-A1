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
from tkinter import ttk, messagebox, filedialog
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
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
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
        with self.lock:
            self.is_recording = True
            self.frame_count = 0
            self.episode_data = self._empty_episode()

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
    """把整段 episode（影像已 JPEG 壓縮）分批送到桌機 follower_dataset_writer_server.py。

    改寫自 openarm_smolvla_deploy/openarm_zmq_ros2_client.py 的 ZMQLink：
      - REQ/REP + pickle，持久 socket。
      - hello 交握由桌機建立/載入 dataset，回權威 camera_keys 與已寫入 episode 數。
      - send_episode() 用 begin/append/commit 分批送（避免單則數十 MB 巨大 pickle 卡住/逾時），
        commit 立即回 ack（桌機把整段丟進佇列、背景 worker 才做 GPU 編碼）。
    筆電端不做任何 h264 編碼、不需要 lerobot。
    """

    APPEND_BATCH = 100  # 每則 append 送多少 frames（小批次 → 每次 pickle 短、GIL 佔用短）
    INTER_BATCH_PAUSE_S = 0.02  # 批次間讓出 CPU，讓背景傳送不搶 UI 更新與 30fps 錄製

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

    def _rpc(self, obj):
        try:
            send_obj(self.sock, obj)
            resp = recv_obj(self.sock)
        except Exception:
            # 逾時/連線問題會讓 REQ socket 卡死 → 重建 socket 讓後續請求能復原
            self._new_socket()
            raise
        if not resp.get("ok"):
            raise RuntimeError("writer server: " + str(resp.get("error")))
        return resp

    def send_episode(self, episode_data, task, progress_cb=None):
        """分批把整段 episode 送到桌機佇列。回傳 (frames, written, queued)。

        progress_cb(sent, total) 可選：用來在 GUI status bar 顯示送出進度。
        """
        num_frames = len(episode_data['states'])
        if num_frames == 0:
            return 0, self.written, self.queued

        # 只送桌機認可的相機路
        cam_fields = {k: self._CAM_FIELD[k] for k in self.camera_keys if k in self._CAM_FIELD}

        sid = self._rpc({"cmd": "begin", "task": task})["sid"]
        try:
            for start in range(0, num_frames, self.APPEND_BATCH):
                end = min(start + self.APPEND_BATCH, num_frames)
                images = {}
                for cam_key, field in cam_fields.items():
                    buf = episode_data.get(field, [])
                    images[cam_key] = [buf[i] if i < len(buf) else None for i in range(start, end)]
                self._rpc({
                    "cmd": "append",
                    "sid": sid,
                    "states": episode_data['states'][start:end],
                    "actions": episode_data['actions'][start:end],
                    "images": images,
                })
                if progress_cb:
                    progress_cb(end, num_frames)
                if end < num_frames:
                    time.sleep(self.INTER_BATCH_PAUSE_S)
            resp = self._rpc({"cmd": "commit", "sid": sid})
        except Exception:
            # 送到一半失敗 → 請桌機丟棄 staging（best effort），此段視為未存、可重錄
            try:
                self._rpc({"cmd": "abort", "sid": sid})
            except Exception:  # noqa: BLE001
                pass
            raise

        self.written = resp.get("written", self.written)
        self.queued = resp.get("queued", self.queued)
        return resp.get("frames", num_frames), self.written, self.queued

    def status(self):
        """向桌機查詢 (written, queued)。連線出錯時回上次已知值。"""
        try:
            resp = self._rpc({"cmd": "status"})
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


# ==========================================
# GUI 應用程式
# ==========================================

class NoCameraError(RuntimeError):
    """啟動時沒偵測到任何相機 → 中止，不連桌機、不建立資料集。"""


class FollowerRecorderGUI:
    def __init__(self, server):
        self.server = server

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

        # 連桌機 writer service（由桌機建立/載入 dataset、做 GPU 編碼與寫入）
        self.sender = EpisodeSender(server, self.camera_keys)
        self.camera_keys = self.sender.camera_keys  # 以桌機資料集實際為準
        self.queued_count = self.sender.queued

        # 建立主視窗
        self.root = tk.Tk()
        self.root.title(f"Follower Data Recorder - Dual Arm (→ {server})")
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
        self.dataset_dir = tk.StringVar(value=f"{server}  (桌機 {Config.DATASET_DIR})")
        self.is_recording = False
        # 背景送出：儲存時只把 episode 排進佇列，由 worker 執行緒送桌機，
        # GUI/錄製不被傳送卡住。REQ socket 是嚴格 lock-step，
        # 背景送出與佇列輪詢共用同一顆 → 用 _sock_lock 互斥。
        self._sending = False
        self._send_queue = queue.Queue()
        self._sock_lock = threading.Lock()
        self._send_thread = threading.Thread(target=self._send_worker, daemon=True)
        self._send_thread.start()

        # 建立 GUI 元件
        self.create_widgets()

        # 開始更新迴圈
        self.update_display()
        # 背景輪詢桌機佇列深度（讓積壓警告能隨佇列消化自動更新/解除）
        self.root.after(3000, self._poll_queue)

    def configure_styles(self):
        self.style.configure('TFrame', background='#2b2b2b')
        self.style.configure('TLabel', background='#2b2b2b', foreground='white', font=('Arial', 10))
        self.style.configure('Title.TLabel', font=('Arial', 16, 'bold'))
        self.style.configure('Subtitle.TLabel', font=('Arial', 12, 'bold'))
        self.style.configure('Status.TLabel', font=('Arial', 12))
        self.style.configure('Joint.TLabel', font=('Consolas', 10))
        self.style.configure('TButton', font=('Arial', 11), padding=10)
        self.style.configure('Record.TButton', font=('Arial', 14, 'bold'))
        self.style.configure('TEntry', font=('Arial', 11))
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
        title_label = ttk.Label(left_panel, text="📊 Follower Recorder (LeRobot)", style='Title.TLabel')
        title_label.pack(pady=(0, 10))

        info_label = ttk.Label(left_panel, text="(影像 JPEG 送桌機 GPU 編碼)", style='Subtitle.TLabel')
        info_label.pack(pady=(0, 20))

        # 任務設定框
        task_frame = ttk.LabelFrame(left_panel, text="任務設定", padding=10)
        task_frame.pack(fill=tk.X, pady=(0, 10))

        ttk.Label(task_frame, text="任務描述（LeRobot task）：").pack(anchor=tk.W)
        task_entry = ttk.Entry(task_frame, textvariable=self.task_description, width=40)
        task_entry.pack(fill=tk.X, pady=(5, 10))

        ttk.Label(task_frame, text="桌機 writer（資料集在桌機）：").pack(anchor=tk.W)
        dir_entry = ttk.Entry(task_frame, textvariable=self.dataset_dir, width=40, state='readonly')
        dir_entry.pack(fill=tk.X, pady=(5, 0))

        cams_text = "、".join(self.camera_keys) if self.camera_keys else "無"
        ttk.Label(task_frame, text=f"相機：{cams_text}").pack(anchor=tk.W, pady=(8, 0))

        # 狀態框
        status_frame = ttk.LabelFrame(left_panel, text="狀態", padding=10)
        status_frame.pack(fill=tk.X, pady=(0, 10))

        self.status_label = ttk.Label(status_frame, text="⏹ 待機中", style='Status.TLabel')
        self.status_label.pack(anchor=tk.W)

        self.episode_label = ttk.Label(status_frame)
        self.episode_label.pack(anchor=tk.W, pady=(5, 0))
        self._refresh_queue_label(self.episode_count, self.queued_count)

        self.frame_label = ttk.Label(status_frame, text="當前 Frames: 0")
        self.frame_label.pack(anchor=tk.W)

        self.duration_label = ttk.Label(status_frame, text="時長: 0.0 秒")
        self.duration_label.pack(anchor=tk.W)

        # 控制按鈕
        control_frame = ttk.LabelFrame(left_panel, text="錄製控制", padding=10)
        control_frame.pack(fill=tk.X, pady=(0, 10))

        self.record_btn = tk.Button(
            control_frame,
            text="⏺ 開始錄製 (S)",
            font=('Arial', 14, 'bold'),
            bg='#4CAF50', fg='white', activebackground='#45a049',
            command=self.toggle_recording, height=2
        )
        self.record_btn.pack(fill=tk.X, pady=(0, 10))

        btn_frame = ttk.Frame(control_frame)
        btn_frame.pack(fill=tk.X)

        self.save_btn = tk.Button(
            btn_frame, text="💾 儲存 (E)", font=('Arial', 11),
            bg='#2196F3', fg='white', command=self.save_episode,
            state=tk.DISABLED, width=15
        )
        self.save_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 5))

        self.discard_btn = tk.Button(
            btn_frame, text="🗑 丟棄 (D)", font=('Arial', 11),
            bg='#f44336', fg='white', command=self.discard_episode,
            state=tk.DISABLED, width=15
        )
        self.discard_btn.pack(side=tk.LEFT, expand=True, fill=tk.X)

        # 快捷鍵說明
        hotkey_frame = ttk.LabelFrame(left_panel, text="快捷鍵", padding=10)
        hotkey_frame.pack(fill=tk.X)
        for key, desc in [("S", "開始/停止錄製"), ("E", "儲存 Episode"),
                          ("D", "丟棄 Episode"), ("Q", "退出程式")]:
            ttk.Label(hotkey_frame, text=f"[{key}] {desc}").pack(anchor=tk.W)

        # === 右側面板內容 ===
        joints_container = ttk.Frame(right_panel)
        joints_container.pack(fill=tk.X, pady=(0, 10))

        # 左手臂關節
        left_joints_frame = ttk.LabelFrame(joints_container, text="Follower 左臂關節 (度)", padding=10)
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
        right_joints_frame = ttk.LabelFrame(joints_container, text="Follower 右臂關節 (度)", padding=10)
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
        cam_frame = ttk.LabelFrame(right_panel, text="攝影機影像", padding=10)
        cam_frame.pack(fill=tk.BOTH, expand=True)

        _CAM_LABELS = {
            Config.LEFT_GRIPPER_CAM_KEY:  '左夾爪相機',
            Config.RIGHT_GRIPPER_CAM_KEY: '右夾爪相機',
            Config.SIDE_CAM_KEY:          '側面相機',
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
                ttk.Label(f, text=f"🎥 {_CAM_LABELS.get(key, key)}").pack()
                c = tk.Canvas(f, bg='#1a1a1a', highlightthickness=0)
                c.pack(fill=tk.BOTH, expand=True)
                self._cam_canvases[key]  = c
                self._cam_canvas_sz[key] = (400, 300)
                c.bind('<Configure>', lambda e, k=key: self._on_cam_resize(e, k))

        for key in _other_cams:
            f = ttk.Frame(cam_frame)
            f.pack(fill=tk.BOTH, expand=True)
            ttk.Label(f, text=f"🎥 {_CAM_LABELS.get(key, key)}").pack()
            c = tk.Canvas(f, bg='#1a1a1a', highlightthickness=0)
            c.pack(fill=tk.BOTH, expand=True)
            self._cam_canvases[key]  = c
            self._cam_canvas_sz[key] = (800, 400)
            c.bind('<Configure>', lambda e, k=key: self._on_cam_resize(e, k))

        if not _active_cams:
            ttk.Label(cam_frame, text="無相機連接", foreground='gray').pack(expand=True)

        # 綁定快捷鍵
        self.root.bind('<s>', lambda e: self.toggle_recording())
        self.root.bind('<S>', lambda e: self.toggle_recording())
        self.root.bind('<e>', lambda e: self.save_episode())
        self.root.bind('<E>', lambda e: self.save_episode())
        self.root.bind('<d>', lambda e: self.discard_episode())
        self.root.bind('<D>', lambda e: self.discard_episode())
        self.root.bind('<q>', lambda e: self.quit_app())
        self.root.bind('<Q>', lambda e: self.quit_app())

        self._setup_global_keyboard()
        self.root.protocol("WM_DELETE_WINDOW", self.quit_app)

    def _setup_global_keyboard(self):
        if PYNPUT_AVAILABLE:
            def on_global_press(key):
                try:
                    if key.char == 's':
                        self.root.after(0, self.toggle_recording)
                    elif key.char == 'e':
                        self.root.after(0, self.save_episode)
                    elif key.char == 'd':
                        self.root.after(0, self.discard_episode)
                    elif key.char == 'q':
                        self.root.after(0, self.quit_app)
                except AttributeError:
                    pass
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
        self.is_recording = True
        self.node.start_recording()
        self.record_btn.config(text="⏹ 停止錄製 (S)", bg='#f44336')
        self.status_label.config(text="🔴 錄製中...")
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def stop_recording(self):
        self.is_recording = False
        frame_count = self.node.stop_recording()
        self.record_btn.config(text="⏺ 開始錄製 (S)", bg='#4CAF50')
        self.status_label.config(text=f"⏸ 已停止 ({frame_count} frames)")
        if frame_count > 0:
            self.save_btn.config(state=tk.NORMAL)
            self.discard_btn.config(state=tk.NORMAL)

    def _poll_queue(self):
        """每 3 秒向桌機查佇列深度並更新標籤（背景送出中則跳過，避免 REQ socket 交錯）。"""
        if self._sock_lock.acquire(blocking=False):
            try:
                written, queued = self.sender.status()  # status() 自帶錯誤吞噬，回上次已知值
            finally:
                self._sock_lock.release()
            self._refresh_queue_label(written, queued)
        self.root.after(3000, self._poll_queue)

    def _refresh_queue_label(self, written, queued):
        """更新「已寫入 N｜桌機佇列 M」標籤；佇列積壓時轉橙色 + 加標記。"""
        self.episode_count = written
        self.queued_count = queued
        over = queued >= Config.QUEUE_WARN_THRESHOLD
        text = f"已寫入 {written}｜桌機佇列 {queued}" + ("  ⚠️積壓" if over else "")
        try:
            self.episode_label.config(text=text, foreground=('#ff9800' if over else 'white'))
        except tk.TclError:
            self.episode_label.config(text=text)

    def save_episode(self):
        if self.node.frame_count == 0:
            messagebox.showwarning("警告", "沒有數據可以儲存！")
            return
        # 只做「取走資料 + 排進佇列」，立刻返回 → 馬上可以錄下一段。
        # 實際傳送由 _send_worker 背景執行緒處理。
        episode_data = self.node.take_episode()
        task = self.task_description.get()
        self._sending = True
        self._send_queue.put((episode_data, task))
        self._set_send_status(f"📤 已排入背景傳送（待送 {self._send_queue.qsize()} 段）")
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def _set_send_status(self, text):
        """更新送出狀態。錄製中不覆蓋「🔴 錄製中」的狀態文字。"""
        if not self.is_recording:
            self.status_label.config(text=text)

    def _send_worker(self):
        """背景執行緒：依序把佇列中的 episode 送往桌機，GUI/錄製不被卡住。
        所有 GUI 更新都經 root.after 丟回主執行緒（Tk 非執行緒安全）。"""
        while True:
            episode_data, task = self._send_queue.get()

            def _progress(sent, total):
                self.root.after(0, lambda s=sent, t=total: self._set_send_status(
                    f"📤 背景送往桌機中... {s}/{t} frames"))

            try:
                with self._sock_lock:
                    num_frames, written, queued = self.sender.send_episode(
                        episode_data, task, progress_cb=_progress)
            except Exception as e:
                print(f"Error sending episode: {e}")
                import traceback
                traceback.print_exc()
                self.root.after(0, lambda err=e: self._on_send_failed(err))
            else:
                self.root.after(0, lambda n=num_frames, w=written, q=queued:
                                self._on_send_done(n, w, q))
            finally:
                self._sending = not self._send_queue.empty()

    def _on_send_done(self, num_frames, written, queued):
        self._refresh_queue_label(written, queued)
        if queued >= Config.QUEUE_WARN_THRESHOLD:
            # 桌機編碼跟不上收集速度 → 狀態列提醒（不跳 modal，避免打斷錄製）
            self._set_send_status(f"⚠️ 桌機佇列積壓 {queued} 段，建議稍等再錄")
        else:
            self._set_send_status(f"✅ 已排入桌機佇列（{num_frames} frames）")

    def _on_send_failed(self, err):
        # 資料已被 take_episode 取走且送出失敗 → 此段遺失，需重錄
        self._set_send_status("❌ 送往桌機失敗（此段遺失，需重錄）")
        messagebox.showerror("錯誤", f"送往桌機失敗：{err}\n此段未存，需重錄該段。")

    def discard_episode(self):
        if messagebox.askyesno("確認", "確定要丟棄當前錄製的數據嗎？"):
            self.node.clear_episode()
            self.status_label.config(text="🗑 已丟棄")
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
            self.frame_label.config(text=f"當前 Frames: {self.node.frame_count}")
            duration = self.node.frame_count / Config.TARGET_FPS
            self.duration_label.config(text=f"時長: {duration:.1f} 秒")
            if not self.node.has_command():
                self.status_label.config(text="⚠️ 等待 Leader 指令 /arm_command...")

        for key, canvas in self._cam_canvases.items():
            try:
                img = self.node.camera_manager.get(key)
                self._render_camera(canvas, self._cam_canvas_sz[key], img, f"相機未就緒\n{key}")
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
                               fill='gray', font=('Arial', 12), justify=tk.CENTER)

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
            if not messagebox.askyesno("確認", "正在錄製中，確定要退出嗎？"):
                return
        if self._sending or not self._send_queue.empty():
            if not messagebox.askyesno(
                    "確認", "尚有 episode 在背景送往桌機，現在退出會遺失該段。\n確定要退出嗎？"):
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
        description="Follower 雙臂數據收集 GUI（筆電端；影像 JPEG 送桌機 GPU 編碼寫入）")
    ap.add_argument("--server", default=Config.REMOTE_WRITER,
                    help=f"桌機 writer service host:port（預設 {Config.REMOTE_WRITER}）")
    args = ap.parse_args()

    print("=" * 70)
    print("  Follower Data Recorder - Dual Arm（筆電端 / 只管收資料）")
    print("=" * 70)
    print()
    print("action 來源（leader 原始角度）：")
    print(f"  arm J1-J7:   {Config.LEADER_COMMAND_TOPIC}  (openarm_left/right_joint1-7)")
    print(f"  gripper J8:  {Config.GRIPPER_COMMAND_TOPIC}  (openarm_left/right_finger_joint1)")
    print("state 來源（follower 實測）：")
    print(f"  arm J1-J7:   {Config.LEFT_STATE_TOPIC} / {Config.RIGHT_STATE_TOPIC}")
    print(f"  gripper J8:  {Config.GRIPPER_STATE_TOPIC}  (left_gripper / right_gripper)")
    print()
    print("影像 JPEG 壓縮後送桌機 writer service（桌機 GPU 編碼 + 寫入 LeRobotDataset）：")
    print(f"  server  = {args.server}")
    print(f"  repo_id = {Config.REPO_ID}")
    print("=" * 70)
    print()

    try:
        app = FollowerRecorderGUI(server=args.server)
    except NoCameraError as e:
        print(f"✗ {e}")
        sys.exit(2)
    except Exception as e:
        print(f"無法連上桌機 writer service（{args.server}）：{e}")
        print("請先在桌機啟動：python follower_dataset_writer_server.py --bind 0.0.0.0:5556")
        sys.exit(1)
    app.run()


if __name__ == '__main__':
    main()
