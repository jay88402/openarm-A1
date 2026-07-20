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

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import cv2
import time
import os
import sys
import inspect
import subprocess
import threading
from datetime import datetime
from pathlib import Path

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

# ------------------------------------------------------------------
# LeRobot API 導入（相容新舊匯入路徑：2025 後移除了 `common` 層級）
# ------------------------------------------------------------------
LeRobotDataset = None
_lerobot_import_error = None
for _path in (
    "lerobot.datasets.lerobot_dataset",
    "lerobot.common.datasets.lerobot_dataset",
):
    try:
        _mod = __import__(_path, fromlist=["LeRobotDataset"])
        LeRobotDataset = _mod.LeRobotDataset
        break
    except Exception as e:  # noqa: BLE001
        _lerobot_import_error = e

if LeRobotDataset is None:
    print("=" * 70)
    print("錯誤：找不到 lerobot 套件，無法使用 LeRobotDataset API。")
    print(f"匯入錯誤：{_lerobot_import_error}")
    print("請先安裝：pip install lerobot")
    print("=" * 70)


# ==========================================
# 配置參數
# ==========================================

class Config:
    # 關節配置（Follower 雙臂）
    LEFT_JOINT_NAMES = [
        "follower_left_joint1", "follower_left_joint2", "follower_left_joint3", "follower_left_joint4",
        "follower_left_joint5", "follower_left_joint6", "follower_left_joint7", "follower_left_gripper"
    ]

    RIGHT_JOINT_NAMES = [
        "follower_right_joint1", "follower_right_joint2", "follower_right_joint3", "follower_right_joint4",
        "follower_right_joint5", "follower_right_joint6", "follower_right_joint7", "follower_right_gripper"
    ]

    ALL_JOINT_NAMES = LEFT_JOINT_NAMES + RIGHT_JOINT_NAMES

    NUM_JOINTS = 16  # 左右各 8 個
    NUM_JOINTS_PER_ARM = 8

    # ROS2 Topics - 訂閱 Follower 狀態（state 來源）
    LEFT_STATE_TOPIC = "/follower_left_state"
    RIGHT_STATE_TOPIC = "/follower_right_state"

    # ROS2 Topic - 訂閱 Leader 指令（action 來源 = 真實關節角 θ）
    # leader_dual_arm_ros2_publisher.py 把 J1-J7 發布到 /arm_command（左右交錯順序）
    LEADER_COMMAND_TOPIC  = "/arm_command"
    # 夾爪 action：leader 發布的原始夾爪角度（J8，openarm_left/right_finger_joint1）
    GRIPPER_COMMAND_TOPIC = "/gripper_command"
    # 夾爪 state 來自夾爪控制器的實測回饋（follower_gripper_node.py 發布）
    GRIPPER_STATE_TOPIC   = "/follower_gripper_state"

    # Leader 指令關節名 → action 16 維索引（canonical：左 8 + 右 8，對齊 ALL_JOINT_NAMES）。
    # 夾爪（index 7, 15）由 GRIPPER_COMMAND_TOPIC 填入，不在此表。
    LEADER_TO_ACTION_INDEX = {
        "openarm_left_joint1": 0, "openarm_left_joint2": 1, "openarm_left_joint3": 2,
        "openarm_left_joint4": 3, "openarm_left_joint5": 4, "openarm_left_joint6": 5,
        "openarm_left_joint7": 6,
        "openarm_right_joint1": 8, "openarm_right_joint2": 9, "openarm_right_joint3": 10,
        "openarm_right_joint4": 11, "openarm_right_joint5": 12, "openarm_right_joint6": 13,
        "openarm_right_joint7": 14,
    }

    # 相機在 LeRobot 資料集中的特徵鍵名（observation.images.<key>）
    LEFT_GRIPPER_CAM_KEY = "left_gripper"
    RIGHT_GRIPPER_CAM_KEY = "right_gripper"
    SIDE_CAM_KEY = "side"

    # === USB 相機設定（cv2.VideoCapture 直抓）=====================================
    # key → 裝置索引（int，如 0/1/2）或路徑（如 "/dev/video0"），None 表示自動指派。
    #   - 填 int 或路徑字串：綁定特定裝置。
    #   - 填 None          ：自動指派「下一台尚未被用到的」可用裝置。
    #   - 對應不到裝置    ：該路自動停用，資料集就不含這台（不會報錯）。
    # 不知道索引？啟動時 log 會印出偵測到的裝置清單，照著填即可。
    USB_CAMERAS = {
        LEFT_GRIPPER_CAM_KEY:  "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:9.1:1.0-video-index0",
        RIGHT_GRIPPER_CAM_KEY: "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:9.3:1.0-video-index0",
        SIDE_CAM_KEY:          "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:9.2:1.0-video-index0",
    }

    # 錄製設定
    # 20：與 dual_machine/follower_lerobot_common.py 及部署端 CONTROL_HZ 對齊
    # （資料集頻率必須等於部署控制頻率，否則學到的動作會被放快/放慢）。
    TARGET_FPS = 20
    IMAGE_WIDTH = 640
    IMAGE_HEIGHT = 480

    # 相機擷取解析度（key→(w, h)，未列出的用 IMAGE_WIDTH x IMAGE_HEIGHT）。
    # side 相機感光元件原生 1920x1080（16:9），直接要 4:3 會被韌體裁掉左右視野，
    # 故以原生解析度擷取，再等比縮小＋上下補黑邊（letterbox）成 640x480。
    # 不要改 720p：低解析度模式是感光元件的「中央裁切」而非縮放，視野會少掉三分之一。
    CAPTURE_RESOLUTIONS = {
        SIDE_CAM_KEY: (1920, 1080),
    }

    # LeRobot 資料集
    DATASET_DIR = os.path.expanduser("~/follower_lerobot_dataset")
    REPO_ID = "openarm/follower_dual"
    ROBOT_TYPE = "openarm_dual"

    # 預設任務
    DEFAULT_TASK = "dual arm manipulation task"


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

    @staticmethod
    def _apply_v4l2_ctrls(key, device):
        """關閉動態幀率（暗處自動降 fps 造成頻閃/卡頓）並鎖定 60Hz 防頻閃。
        v4l2 設定在相機重插/重開機後會還原，故每次開啟時重新套用。
        （曾試過手動曝光 1/60s 抗 PWM 頻閃，但會過曝，已還原為自動曝光。）"""
        dev_path = f'/dev/video{device}' if isinstance(device, int) else device
        try:
            subprocess.run(
                ['v4l2-ctl', '-d', dev_path,
                 '--set-ctrl', 'exposure_dynamic_framerate=0',
                 '--set-ctrl', 'power_line_frequency=2',
                 '--set-ctrl', 'auto_exposure=3'],
                capture_output=True, timeout=5)
        except Exception as e:
            print(f"[USBCamera] {key}: v4l2 設定失敗（不影響開啟）: {e}")

    def _start_one(self, key, device):
        self._apply_v4l2_ctrls(key, device)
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

        # 相機 frame 由 manager 取（自帶鎖，在 node lock 外抓，避免跨鎖）
        left_gripper_img = self.camera_manager.get(Config.LEFT_GRIPPER_CAM_KEY)
        right_gripper_img = self.camera_manager.get(Config.RIGHT_GRIPPER_CAM_KEY)
        side_img = self.camera_manager.get(Config.SIDE_CAM_KEY)

        # 記錄數據：state = 當下實測 proprioception；action = Leader 指令
        self.episode_data['timestamps'].append(time.time())
        self.episode_data['states'].append(current_state)
        self.episode_data['actions'].append(current_action)
        self.episode_data['left_gripper_images'].append(left_gripper_img)
        self.episode_data['right_gripper_images'].append(right_gripper_img)
        self.episode_data['side_images'].append(side_img)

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
# LeRobot 資料集封裝
# ==========================================

class LeRobotWriter:
    """封裝 LeRobotDataset 的建立 / 載入 / 寫入，並吸收新舊版 API 差異。"""

    def __init__(self, root, repo_id, camera_keys):
        self.root = Path(root)
        self.repo_id = repo_id
        self.camera_keys = list(camera_keys)  # 在資料集存活期間固定
        self.dataset = self._open_or_create()

        # 偵測 add_frame / save_episode 是否接受 task 參數（版本差異）
        self._task_in_add = 'task' in inspect.signature(self.dataset.add_frame).parameters
        self._task_in_save = 'task' in inspect.signature(self.dataset.save_episode).parameters

    def _build_features(self):
        features = {
            "observation.state": {
                "dtype": "float32",
                "shape": (Config.NUM_JOINTS,),
                "names": Config.ALL_JOINT_NAMES,
            },
            "action": {
                "dtype": "float32",
                "shape": (Config.NUM_JOINTS,),
                "names": Config.ALL_JOINT_NAMES,
            },
        }
        for key in self.camera_keys:
            features[f"observation.images.{key}"] = {
                "dtype": "video",
                "shape": (Config.IMAGE_HEIGHT, Config.IMAGE_WIDTH, 3),
                "names": ["height", "width", "channels"],
            }
        return features

    def _open_or_create(self):
        info_path = self.root / "meta" / "info.json"
        tasks_path = self.root / "meta" / "tasks.parquet"
        if info_path.exists() and tasks_path.exists():
            # 既有資料集完整 → 載入並續錄
            print(f"載入既有 LeRobot 資料集：{self.root}")
            try:
                dataset = LeRobotDataset(self.repo_id, root=str(self.root))
                existing_cams = [
                    k.split("observation.images.")[-1]
                    for k in dataset.features
                    if k.startswith("observation.images.")
                ]
                if existing_cams:
                    self.camera_keys = existing_cams
                return dataset
            except Exception as e:
                print(f"載入失敗：{e}")
                print("將建立新資料集（舊目錄請手動備份或刪除後重試）")
                raise

        print(f"建立新的 LeRobot 資料集：{self.root}")
        num_cams = max(len(self.camera_keys), 1)
        create_kwargs = dict(
            repo_id=self.repo_id,
            fps=Config.TARGET_FPS,
            root=str(self.root),
            robot_type=Config.ROBOT_TYPE,
            features=self._build_features(),
            use_videos=True,
            image_writer_processes=0,
            image_writer_threads=4 * num_cams,
            metadata_buffer_size=1,
            vcodec="h264",
        )
        # 依此版本 create 的實際簽名過濾，吸收版本差異
        allowed = inspect.signature(LeRobotDataset.create).parameters
        create_kwargs = {k: v for k, v in create_kwargs.items() if k in allowed}
        return LeRobotDataset.create(**create_kwargs)

    @property
    def num_episodes(self):
        for attr in ("num_episodes",):
            if hasattr(self.dataset, attr):
                try:
                    return int(getattr(self.dataset, attr))
                except Exception:
                    pass
        try:
            return int(self.dataset.meta.total_episodes)
        except Exception:
            return 0

    def _blank_image(self):
        return np.zeros((Config.IMAGE_HEIGHT, Config.IMAGE_WIDTH, 3), dtype=np.uint8)

    def save_episode(self, episode_data, task):
        """把一個 episode 緩衝寫入資料集。回傳寫入的 frame 數。"""
        states = episode_data['states']
        actions = episode_data['actions']
        num_frames = len(states)
        if num_frames == 0:
            return 0

        cam_buffers = {
            Config.LEFT_GRIPPER_CAM_KEY: episode_data['left_gripper_images'],
            Config.RIGHT_GRIPPER_CAM_KEY: episode_data['right_gripper_images'],
            Config.SIDE_CAM_KEY: episode_data['side_images'],
        }

        for i in range(num_frames):
            frame = {
                "observation.state": np.asarray(states[i], dtype=np.float32),
                "action": np.asarray(actions[i], dtype=np.float32),
            }
            for key in self.camera_keys:
                imgs = cam_buffers.get(key, [])
                img = imgs[i] if i < len(imgs) else None
                if img is None:
                    img = self._blank_image()
                frame[f"observation.images.{key}"] = np.ascontiguousarray(img, dtype=np.uint8)

            if self._task_in_add:
                self.dataset.add_frame(frame, task=task)
            elif not self._task_in_save:
                # lerobot 0.4.x：add_frame/save_episode 都不收 task → 放進 frame dict
                frame["task"] = task
                self.dataset.add_frame(frame)
            else:
                self.dataset.add_frame(frame)

        if self._task_in_save:
            self.dataset.save_episode(task=task)
        else:
            self.dataset.save_episode()

        return num_frames

    def finalize(self):
        """收尾：lerobot 0.4.x 有 metadata buffer，結束時必須 finalize() 才會把緩衝寫出。
        舊版改用 consolidate()。都沒有則 save_episode 已自動處理。"""
        for name in ("finalize", "consolidate"):
            fn = getattr(self.dataset, name, None)
            if callable(fn):
                try:
                    fn()
                except Exception as e:  # noqa: BLE001
                    print(f"{name}() 略過：{e}")
                return


# ==========================================
# GUI 應用程式
# ==========================================

class FollowerRecorderGUI:
    def __init__(self):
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
        print(f"啟用相機：{self.camera_keys if self.camera_keys else '（無，僅錄關節）'}")

        # 建立 / 載入 LeRobot 資料集
        self.writer = LeRobotWriter(
            root=Config.DATASET_DIR,
            repo_id=Config.REPO_ID,
            camera_keys=self.camera_keys,
        )
        self.camera_keys = self.writer.camera_keys  # 以資料集實際為準

        # 建立主視窗
        self.root = tk.Tk()
        self.root.title("Follower Data Recorder - Dual Arm (LeRobot)")
        self.root.geometry("1800x1000")
        self.root.minsize(1400, 800)
        self.root.configure(bg='#2b2b2b')

        # 樣式設定
        self.style = ttk.Style()
        self.style.theme_use('clam')
        self.configure_styles()

        # 狀態變數
        self.episode_count = self.writer.num_episodes
        self.task_description = tk.StringVar(value=Config.DEFAULT_TASK)
        self.dataset_dir = tk.StringVar(value=Config.DATASET_DIR)
        self.is_recording = False

        # 建立 GUI 元件
        self.create_widgets()

        # 開始更新迴圈
        self.update_display()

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

        info_label = ttk.Label(left_panel, text="(直接寫入 LeRobotDataset)", style='Subtitle.TLabel')
        info_label.pack(pady=(0, 20))

        # 任務設定框
        task_frame = ttk.LabelFrame(left_panel, text="任務設定", padding=10)
        task_frame.pack(fill=tk.X, pady=(0, 10))

        ttk.Label(task_frame, text="任務描述（LeRobot task）：").pack(anchor=tk.W)
        task_entry = ttk.Entry(task_frame, textvariable=self.task_description, width=40)
        task_entry.pack(fill=tk.X, pady=(5, 10))

        ttk.Label(task_frame, text="資料集目錄（建立後不可改）：").pack(anchor=tk.W)
        dir_entry = ttk.Entry(task_frame, textvariable=self.dataset_dir, width=40, state='readonly')
        dir_entry.pack(fill=tk.X, pady=(5, 0))

        cams_text = "、".join(self.camera_keys) if self.camera_keys else "無"
        ttk.Label(task_frame, text=f"相機：{cams_text}").pack(anchor=tk.W, pady=(8, 0))

        # 狀態框
        status_frame = ttk.LabelFrame(left_panel, text="狀態", padding=10)
        status_frame.pack(fill=tk.X, pady=(0, 10))

        self.status_label = ttk.Label(status_frame, text="⏹ 待機中", style='Status.TLabel')
        self.status_label.pack(anchor=tk.W)

        self.episode_label = ttk.Label(status_frame, text=f"資料集 Episodes: {self.episode_count}")
        self.episode_label.pack(anchor=tk.W, pady=(5, 0))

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

    def save_episode(self):
        if self.node.frame_count == 0:
            messagebox.showwarning("警告", "沒有數據可以儲存！")
            return
        try:
            self.status_label.config(text="💾 寫入 LeRobotDataset 中...")
            self.root.update()

            episode_data = self.node.take_episode()
            task = self.task_description.get()
            num_frames = self.writer.save_episode(episode_data, task)

            self.episode_count = self.writer.num_episodes
            self.episode_label.config(text=f"資料集 Episodes: {self.episode_count}")
            self.status_label.config(text=f"✅ Episode 已寫入（{num_frames} frames）")

            self.save_btn.config(state=tk.DISABLED)
            self.discard_btn.config(state=tk.DISABLED)

            messagebox.showinfo("成功", f"Episode 已寫入 LeRobotDataset！\n"
                                        f"frames：{num_frames}\n資料集：{self.dataset_dir.get()}")
        except Exception as e:
            print(f"Error saving episode: {e}")
            import traceback
            traceback.print_exc()
            messagebox.showerror("錯誤", f"寫入失敗：{e}")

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
        try:
            self.writer.finalize()
        except Exception as e:  # noqa: BLE001
            print(f"finalize 略過：{e}")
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
    print("=" * 70)
    print("  Follower Data Recorder - Dual Arm (LeRobot API)")
    print("=" * 70)
    print()
    print("action 來源（leader 原始角度）：")
    print(f"  arm J1-J7:   {Config.LEADER_COMMAND_TOPIC}  (openarm_left/right_joint1-7)")
    print(f"  gripper J8:  {Config.GRIPPER_COMMAND_TOPIC}  (openarm_left/right_finger_joint1)")
    print("state 來源（follower 實測）：")
    print(f"  arm J1-J7:   {Config.LEFT_STATE_TOPIC} / {Config.RIGHT_STATE_TOPIC}")
    print(f"  gripper J8:  {Config.GRIPPER_STATE_TOPIC}  (left_gripper / right_gripper)")
    print()
    print("直接寫入 LeRobotDataset：")
    print(f"  root    = {Config.DATASET_DIR}")
    print(f"  repo_id = {Config.REPO_ID}")
    print("=" * 70)
    print()

    if LeRobotDataset is None:
        print("缺少 lerobot 套件，結束。")
        sys.exit(1)

    app = FollowerRecorderGUI()
    app.run()


if __name__ == '__main__':
    main()
