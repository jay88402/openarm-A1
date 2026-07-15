#!/usr/bin/env python3
"""
follower_data_collect_pickplace_gui.py - Follower 雙臂收資料 GUI（pick / place 拆段版）

與 follower_data_collect_lerobot_gui.py 的差別只有一個：**同一段連續實演會被切成兩個
episode**——前半段是 pick、後半段是 place，各自帶自己的語言指令（Config.PICK_TASK /
Config.PLACE_TASK），分別落地成獨立的 raw episode。之後照舊用 convert_raw_to_lerobot.py
轉成 LeRobotDataset（轉檔逐段讀 meta["task"]，所以兩段的 task 會各自寫進資料集）。

操作流程（一次連續動作、動作不中斷）：
  1. [S] START  ── 開始錄製（此時算 pick 段）
  2. …遙操作把物體抓起來…
  3. [SPACE]     ── 物體「剛抓穩、要開始搬」的瞬間按一次，標記 pick→place 邊界
  4. …遙操作把物體放進盒子…
  5. [S] STOP   ── 停止錄製
  6. [E] SAVE   ── 依邊界切成 pick / place 兩個 episode，各自落地
     （或 [D] DISCARD 整段丟棄）

★ 只支援單機 --local（raw JPEG + npz 落地本機、零編碼、零網路）。不連桌機 writer。
  raw 落地目錄同樣是 Config.RAW_EPISODES_DIR（由 OPENARM_TASK 決定）；pick / place 兩段
  是兩個平行的 ep_* 目錄，靠各自 meta.json 的 task 區分。

  env OPENARM_TASK=red_can python3 follower_data_collect_pickplace_gui.py
    （--local 為預設；可用 --local DIR 改落地目錄。省略 OPENARM_TASK 會直接報錯。）

state / action / 相機語義與 follower_data_collect_lerobot_gui.py 完全一致（見該檔開頭），
本檔只重用它的 ROS 節點與相機管理，不重複實作。

作者：OpenArm Project
版本：pick/place split v1.0
"""

import argparse
import queue
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import tkinter as tk
from tkinter import ttk
from PIL import Image as PILImage, ImageTk

from follower_lerobot_common import Config
from local_episode_sink import LocalEpisodeSink

# 重用主收資料檔的 ROS 節點（訂閱/緩衝/相機）與例外，不重寫一遍。
# 匯入不會觸發 rclpy.init 或開視窗（那些都在各自的 main / __init__ 才做）。
from follower_data_collect_lerobot_gui import (
    FollowerDataCollectorNode,
    NoCameraError,
)

try:
    from pynput import keyboard
    PYNPUT_AVAILABLE = True
except ImportError:
    PYNPUT_AVAILABLE = False
    print("Warning: pynput not installed, global keyboard shortcuts disabled")


# episode 緩衝的所有欄位（切段時整批一起切，保證各 list 對齊）
_EPISODE_FIELDS = (
    'timestamps', 'states', 'actions',
    'left_gripper_images', 'right_gripper_images', 'side_images',
)


def _slice_episode(episode_data, start, end):
    """把一段 episode buffer 的 [start:end) 切出來成同結構的新 dict（供落地一個子段）。"""
    return {f: episode_data.get(f, [])[start:end] for f in _EPISODE_FIELDS}


class PickPlaceRecorderGUI:
    """單機（--local）pick/place 拆段收資料 GUI。

    錄製全程只在記憶體累積 episode buffer（影像在節點端已 JPEG 壓過），
    按 SAVE 時才依 pick→place 邊界切成兩段，交給背景 writer 執行緒依序落地。
    本地落地是毫秒級，不需要主收資料檔那套「邊錄邊送」的串流機制。
    """

    def __init__(self, local_dir):
        self.local_dir = local_dir

        # ROS2
        rclpy.init()
        self.node = FollowerDataCollectorNode()
        self.ros_thread = threading.Thread(target=self._ros_spin, daemon=True)
        self.ros_thread.start()

        # 相機：固定順序（左夾爪 / 右夾爪 / 側面），只留實際開起來的
        detected = self.node.detected_cameras()
        ordered = [Config.LEFT_GRIPPER_CAM_KEY, Config.RIGHT_GRIPPER_CAM_KEY, Config.SIDE_CAM_KEY]
        self.camera_keys = [k for k in ordered if k in detected]
        if not self.camera_keys:
            raise NoCameraError(
                "沒有偵測到任何相機，已中止（避免建立沒有影像的資料集）。\n"
                f"  期望的相機路徑（Config.USB_CAMERAS）：\n"
                + "\n".join(f"    {k}: {p}" for k, p in Config.USB_CAMERAS.items())
                + "\n  請確認 USB 相機已接上、by-path 路徑正確（`ls /dev/video*`），再重開。"
            )
        print(f"啟用相機：{self.camera_keys}")

        # 單機落地端（與 EpisodeSender 同介面）
        self.sender = LocalEpisodeSink(local_dir, self.camera_keys)
        self.camera_keys = self.sender.camera_keys

        # 錄製 / 切段狀態
        self.is_recording = False
        self.phase_boundary = None       # pick→place 切點（frame index）；None = 尚未標記
        self.pending_save = False        # 已 STOP、尚未 SAVE/DISCARD

        # 背景 writer：SAVE 時把 (episode_slice, task, label) 丟進佇列依序落地
        self._write_queue = queue.Queue()
        self._writer_thread = threading.Thread(target=self._writer_worker, daemon=True)
        self._writer_thread.start()

        # ---- GUI ----
        self.root = tk.Tk()
        self.root.title(f"Follower Recorder - pick/place split (→ local {local_dir})")
        self.root.geometry("1800x1000")
        self.root.minsize(1400, 800)
        self.root.configure(bg='#2b2b2b')
        self.style = ttk.Style()
        self.style.theme_use('clam')
        self._configure_styles()

        self.episode_count = self.sender.written
        self.create_widgets()
        self.update_display()

    # ------------------------------------------------------------------
    # 樣式 / ROS
    # ------------------------------------------------------------------
    def _configure_styles(self):
        self.style.configure('TFrame', background='#2b2b2b')
        self.style.configure('TLabel', background='#2b2b2b', foreground='white', font=('DejaVu Sans', 10))
        self.style.configure('Title.TLabel', font=('DejaVu Sans', 16, 'bold'))
        self.style.configure('Subtitle.TLabel', font=('DejaVu Sans', 12, 'bold'))
        self.style.configure('Status.TLabel', font=('DejaVu Sans', 12))
        self.style.configure('Joint.TLabel', font=('DejaVu Sans Mono', 10))
        self.style.configure('TLabelframe', background='#2b2b2b', foreground='white')
        self.style.configure('TLabelframe.Label', background='#2b2b2b', foreground='white',
                             font=('DejaVu Sans', 11, 'bold'))

    def _ros_spin(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.01)

    # ------------------------------------------------------------------
    # Widgets
    # ------------------------------------------------------------------
    def create_widgets(self):
        main_frame = ttk.Frame(self.root, padding=10)
        main_frame.pack(fill=tk.BOTH, expand=True)

        left_panel = ttk.Frame(main_frame, width=460)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        right_panel = ttk.Frame(main_frame)
        right_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # --- 左側：標題 + 任務 + 狀態 + 控制 + 快捷鍵 ---
        ttk.Label(left_panel, text="Pick / Place Recorder", style='Title.TLabel').pack(pady=(0, 4))
        ttk.Label(left_panel, text="(one demo → pick + place episodes)",
                  style='Subtitle.TLabel').pack(pady=(0, 16))

        task_frame = ttk.LabelFrame(left_panel, text="Tasks (auto-split)", padding=10)
        task_frame.pack(fill=tk.X, pady=(0, 10))
        ttk.Label(task_frame, text=f"OPENARM_TASK = {Config.ACTIVE_TASK}").pack(anchor=tk.W)
        ttk.Label(task_frame, text=f"pick : {Config.PICK_TASK}",
                  wraplength=420, justify=tk.LEFT).pack(anchor=tk.W, pady=(6, 0))
        ttk.Label(task_frame, text=f"place: {Config.PLACE_TASK}",
                  wraplength=420, justify=tk.LEFT).pack(anchor=tk.W, pady=(2, 6))
        ttk.Label(task_frame, text=f"Output: local {self.local_dir} (raw, convert later)",
                  wraplength=420, justify=tk.LEFT).pack(anchor=tk.W)
        cams_text = ", ".join(self.camera_keys) if self.camera_keys else "none"
        ttk.Label(task_frame, text=f"Cameras: {cams_text}").pack(anchor=tk.W, pady=(6, 0))

        status_frame = ttk.LabelFrame(left_panel, text="Status", padding=10)
        status_frame.pack(fill=tk.X, pady=(0, 10))
        self.status_label = ttk.Label(status_frame, text="Idle", style='Status.TLabel')
        self.status_label.pack(anchor=tk.W)
        self.written_label = ttk.Label(status_frame, text=f"Saved episodes: {self.episode_count}")
        self.written_label.pack(anchor=tk.W, pady=(5, 0))
        self.frame_label = ttk.Label(status_frame, text="Frames: 0")
        self.frame_label.pack(anchor=tk.W)
        self.duration_label = ttk.Label(status_frame, text="Duration: 0.0 s")
        self.duration_label.pack(anchor=tk.W)
        # pick/place 邊界指示（醒目一點：提醒操作者現在在哪一段）
        self.phase_label = ttk.Label(status_frame, text="Phase: -", style='Status.TLabel')
        self.phase_label.pack(anchor=tk.W, pady=(5, 0))

        control_frame = ttk.LabelFrame(left_panel, text="Recording", padding=10)
        control_frame.pack(fill=tk.X, pady=(0, 10))
        # takefocus=0：不讓按鈕搶鍵盤焦點，否則 SPACE 會去「按」聚焦的按鈕
        # 而不是走 bind_all 的標邊界（Return/Space 會觸發聚焦中的 tk.Button）。
        self.record_btn = tk.Button(
            control_frame, text="START recording (S)",
            font=('DejaVu Sans', 14, 'bold'),
            bg='#4CAF50', fg='white', activebackground='#45a049',
            command=self.toggle_recording, height=2, takefocus=0)
        self.record_btn.pack(fill=tk.X, pady=(0, 8))

        self.boundary_btn = tk.Button(
            control_frame, text="MARK pick → place (SPACE)",
            font=('DejaVu Sans', 12, 'bold'),
            bg='#9C27B0', fg='white', activebackground='#7B1FA2',
            command=self.mark_boundary, state=tk.DISABLED, height=2, takefocus=0)
        self.boundary_btn.pack(fill=tk.X, pady=(0, 8))

        btn_frame = ttk.Frame(control_frame)
        btn_frame.pack(fill=tk.X)
        self.save_btn = tk.Button(
            btn_frame, text="Save (E)", font=('DejaVu Sans', 11),
            bg='#2196F3', fg='white', command=self.save_episode,
            state=tk.DISABLED, width=15, takefocus=0)
        self.save_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 5))
        self.discard_btn = tk.Button(
            btn_frame, text="Discard (D)", font=('DejaVu Sans', 11),
            bg='#f44336', fg='white', command=self.discard_episode,
            state=tk.DISABLED, width=15, takefocus=0)
        self.discard_btn.pack(side=tk.LEFT, expand=True, fill=tk.X)

        hotkey_frame = ttk.LabelFrame(left_panel, text="Hotkeys", padding=10)
        hotkey_frame.pack(fill=tk.X)
        for key, desc in [("S", "start / stop recording"),
                          ("SPACE", "mark pick → place boundary"),
                          ("E", "save (split into pick + place)"),
                          ("D", "discard episode"), ("Q", "quit")]:
            ttk.Label(hotkey_frame, text=f"[{key}] {desc}").pack(anchor=tk.W)

        # --- 右側：關節 + 相機 ---
        self._build_joint_panels(right_panel)
        self._build_camera_panels(right_panel)

        # 快捷鍵：bind_all + keysym（文字輸入框內不觸發）
        self.root.bind_all('<KeyPress>', self._on_hotkey)
        self.root.after(300, self.root.focus_force)
        self._setup_global_keyboard()
        self.root.protocol("WM_DELETE_WINDOW", self.quit_app)

    def _build_joint_panels(self, parent):
        joints_container = ttk.Frame(parent)
        joints_container.pack(fill=tk.X, pady=(0, 10))

        left_frame = ttk.LabelFrame(joints_container, text="Follower Left Arm (deg)", padding=10)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))
        self.left_joint_labels = self._make_joint_rows(left_frame)

        right_frame = ttk.LabelFrame(joints_container, text="Follower Right Arm (deg)", padding=10)
        right_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.right_joint_labels = self._make_joint_rows(right_frame)

    def _make_joint_rows(self, parent):
        rows = []
        for i in range(Config.NUM_JOINTS_PER_ARM):
            frame = ttk.Frame(parent)
            frame.pack(fill=tk.X, pady=2)
            ttk.Label(frame, text=f"J{i+1}:", width=5).pack(side=tk.LEFT)
            value_label = ttk.Label(frame, text="0.00°", style='Joint.TLabel', width=10)
            value_label.pack(side=tk.LEFT)
            progress = ttk.Progressbar(frame, length=120, mode='determinate')
            progress.pack(side=tk.LEFT, padx=(10, 0), fill=tk.X, expand=True)
            rows.append((value_label, progress))
        return rows

    def _build_camera_panels(self, parent):
        cam_frame = ttk.LabelFrame(parent, text="Cameras", padding=10)
        cam_frame.pack(fill=tk.BOTH, expand=True)

        labels = {
            Config.LEFT_GRIPPER_CAM_KEY:  'Left gripper cam',
            Config.RIGHT_GRIPPER_CAM_KEY: 'Right gripper cam',
            Config.SIDE_CAM_KEY:          'Side cam',
        }
        active = {k: v for k, v in Config.USB_CAMERAS.items()
                  if v is not None and k in self.camera_keys}
        gripper_cams = [k for k in active if 'gripper' in k]
        other_cams = [k for k in active if 'gripper' not in k]

        self._cam_canvases = {}
        self._cam_canvas_sz = {}

        if gripper_cams:
            row = ttk.Frame(cam_frame)
            row.pack(fill=tk.BOTH, expand=True, pady=(0, 5))
            for key in gripper_cams:
                f = ttk.Frame(row)
                f.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))
                ttk.Label(f, text=labels.get(key, key)).pack()
                c = tk.Canvas(f, bg='#1a1a1a', highlightthickness=0)
                c.pack(fill=tk.BOTH, expand=True)
                self._cam_canvases[key] = c
                self._cam_canvas_sz[key] = (400, 300)
                c.bind('<Configure>', lambda e, k=key: self._on_cam_resize(e, k))

        for key in other_cams:
            f = ttk.Frame(cam_frame)
            f.pack(fill=tk.BOTH, expand=True)
            ttk.Label(f, text=labels.get(key, key)).pack()
            c = tk.Canvas(f, bg='#1a1a1a', highlightthickness=0)
            c.pack(fill=tk.BOTH, expand=True)
            self._cam_canvases[key] = c
            self._cam_canvas_sz[key] = (800, 400)
            c.bind('<Configure>', lambda e, k=key: self._on_cam_resize(e, k))

        if not active:
            ttk.Label(cam_frame, text="No camera connected", foreground='gray').pack(expand=True)

    # ------------------------------------------------------------------
    # 快捷鍵
    # ------------------------------------------------------------------
    def _dispatch_hotkey(self, key):
        """統一派發快捷鍵（主執行緒），300ms 去重（同時擋 tk/pynput 雙路徑與鍵盤自動重複）。"""
        now = time.monotonic()
        last = getattr(self, '_last_hotkey', {})
        if now - last.get(key, 0.0) < 0.3:
            return
        last[key] = now
        self._last_hotkey = last
        action = {'s': self.toggle_recording, 'space': self.mark_boundary,
                  'e': self.save_episode, 'd': self.discard_episode,
                  'q': self.quit_app}.get(key)
        if action:
            action()

    def _on_hotkey(self, event):
        if isinstance(event.widget, (tk.Entry, ttk.Entry, tk.Text)):
            return
        self._dispatch_hotkey(event.keysym.lower())

    def _setup_global_keyboard(self):
        if not PYNPUT_AVAILABLE:
            return

        def on_global_press(key):
            if key == keyboard.Key.space:
                ch = 'space'
            else:
                try:
                    ch = key.char
                except AttributeError:
                    return
            if ch in ('s', 'e', 'd', 'q', 'space'):
                self.root.after(0, lambda c=ch: self._dispatch_hotkey(c))

        self.keyboard_listener = keyboard.Listener(on_press=on_global_press)
        self.keyboard_listener.start()
        print("Global keyboard listener started (S/SPACE/E/D/Q)")

    # ------------------------------------------------------------------
    # 懸浮訊息 / 二段確認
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
        win.overrideredirect(True)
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
        now = time.monotonic()
        pending = getattr(self, '_pending_confirm', {})
        if now - pending.get(action, 0.0) < 3.0:
            pending[action] = 0.0
            self._pending_confirm = pending
            return True
        pending[action] = now
        self._pending_confirm = pending
        self._toast(message, level='warn', ms=3000)
        return False

    # ------------------------------------------------------------------
    # 錄製控制
    # ------------------------------------------------------------------
    def toggle_recording(self):
        if not self.is_recording:
            self.start_recording()
        else:
            self.stop_recording()

    def start_recording(self):
        # 上一段還沒存/丟就開錄 → 視同丟棄
        if self.pending_save:
            self.node.clear_episode()
            self.pending_save = False

        self.is_recording = True
        self.phase_boundary = None
        self.node.start_recording()
        self.record_btn.config(text="STOP recording (S)", bg='#f44336')
        self.status_label.config(text="RECORDING...")
        self.phase_label.config(text="Phase: PICK (press SPACE at grasp)", foreground='#4CAF50')
        self.boundary_btn.config(state=tk.NORMAL)
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def mark_boundary(self):
        if not self.is_recording:
            return
        if self.phase_boundary is not None:
            self._toast("Boundary already marked", level='warn')
            return
        # 目前緩衝長度即 pick 段的 frame 數（record 迴圈只 append，讀 len 安全）
        b = len(self.node.episode_data['states'])
        if b == 0:
            self._toast("No frames yet — wait for leader command", level='warn')
            return
        self.phase_boundary = b
        self.phase_label.config(text=f"Phase: PLACE (pick={b} frames)", foreground='#9C27B0')
        self.boundary_btn.config(state=tk.DISABLED)
        self._toast(f"pick → place boundary @ frame {b}", level='info')

    def stop_recording(self):
        self.is_recording = False
        frame_count = self.node.stop_recording()
        self.pending_save = frame_count > 0
        self.boundary_btn.config(state=tk.DISABLED)
        self.record_btn.config(text="START recording (S)", bg='#4CAF50')
        if self.phase_boundary is None:
            self.status_label.config(
                text=f"Stopped ({frame_count} frames) — NO boundary! press S to re-record")
        else:
            self.status_label.config(text=f"Stopped ({frame_count} frames)")
        if frame_count > 0:
            self.save_btn.config(state=tk.NORMAL)
            self.discard_btn.config(state=tk.NORMAL)

    def save_episode(self):
        if not self.pending_save:
            self._toast("No data to save", level='warn')
            return
        if self.phase_boundary is None:
            self._toast("No pick→place boundary marked — press SPACE during recording",
                        level='error', ms=5000)
            return

        episode = self.node.take_episode()  # 取出並清空節點緩衝
        self.pending_save = False
        total = len(episode['states'])
        b = min(self.phase_boundary, total)

        pick = _slice_episode(episode, 0, b)
        place = _slice_episode(episode, b, total)
        n_pick, n_place = len(pick['states']), len(place['states'])
        if n_pick == 0 or n_place == 0:
            self._toast(f"Split empty (pick={n_pick}, place={n_place}) — not saved",
                        level='error', ms=5000)
            return

        # 交給背景 writer 依序落地（pick 先、place 後）
        self._write_queue.put((pick, Config.PICK_TASK, 'pick'))
        self._write_queue.put((place, Config.PLACE_TASK, 'place'))
        self.phase_boundary = None
        self.status_label.config(text=f"Saving pick({n_pick}) + place({n_place}) frames...")
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    def discard_episode(self):
        if not self._confirm_twice('discard', "Press D / Discard again to confirm"):
            return
        self.node.clear_episode()
        self.pending_save = False
        self.phase_boundary = None
        self.status_label.config(text="Discarded")
        self.phase_label.config(text="Phase: -", foreground='white')
        self.save_btn.config(state=tk.DISABLED)
        self.discard_btn.config(state=tk.DISABLED)

    # ------------------------------------------------------------------
    # 背景落地
    # ------------------------------------------------------------------
    def _writer_worker(self):
        while True:
            job = self._write_queue.get()
            if job is None:
                break
            episode, task, label = job
            try:
                n, written, _ = self.sender.send_episode(episode, task)
                self.root.after(0, lambda l=label, n=n, w=written: self._on_saved(l, n, w))
            except Exception as e:  # noqa: BLE001  單段失敗不能讓 writer 執行緒死掉
                import traceback
                traceback.print_exc()
                self.root.after(0, lambda l=label, e=e: self._on_save_failed(l, e))

    def _on_saved(self, label, num_frames, written):
        self.episode_count = written
        self.written_label.config(text=f"Saved episodes: {written}")
        if not self.is_recording:
            self.status_label.config(text=f"Saved {label} ({num_frames} frames)")

    def _on_save_failed(self, label, err):
        if not self.is_recording:
            self.status_label.config(text=f"Save {label} FAILED — see console")
        self._toast(f"Save {label} failed: {err}", level='error', ms=6000)

    # ------------------------------------------------------------------
    # 顯示更新
    # ------------------------------------------------------------------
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
            fc = self.node.frame_count
            self.frame_label.config(text=f"Frames: {fc}")
            self.duration_label.config(text=f"Duration: {fc / Config.TARGET_FPS:.1f} s")
            if not self.node.has_command():
                self.status_label.config(text="Waiting for leader /arm_command...")

        for key, canvas in self._cam_canvases.items():
            try:
                img = self.node.camera_manager.get(key)
                self._render_camera(canvas, self._cam_canvas_sz[key], img, f"camera not ready\n{key}")
            except Exception as e:  # noqa: BLE001
                print(f"[UI] {key} 渲染失敗: {e}")

        self.root.after(33, self.update_display)

    def _render_camera(self, canvas, size, image, placeholder):
        w = canvas.winfo_width()
        h = canvas.winfo_height()
        if w <= 1 or h <= 1:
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
        width = max(int(width), 1)
        height = max(int(height), 1)
        if image.ndim == 2:
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
        elif image.shape[2] == 4:
            image = image[:, :, :3]
        resized = cv2.resize(image, (width, height))
        photo = ImageTk.PhotoImage(PILImage.fromarray(resized.astype('uint8')))
        canvas.delete("all")
        canvas.create_image(0, 0, anchor=tk.NW, image=photo)
        canvas.image = photo

    def _on_cam_resize(self, event, key):
        if event.width > 10 and event.height > 10:
            self._cam_canvas_sz[key] = (event.width, event.height)

    # ------------------------------------------------------------------
    # 收尾
    # ------------------------------------------------------------------
    def quit_app(self):
        if self.is_recording:
            if not self._confirm_twice('quit', "Recording! Press Q again to quit anyway"):
                return
        elif not self._write_queue.empty():
            if not self._confirm_twice('quit', "Episode still saving — press Q again to quit"):
                return
        try:
            self.sender.close()
        except Exception as e:  # noqa: BLE001
            print(f"sender 關閉略過：{e}")
        try:
            self.node.camera_manager.stop()
        except Exception as e:  # noqa: BLE001
            print(f"相機關閉略過：{e}")
        self.root.destroy()
        self.node.destroy_node()
        rclpy.shutdown()

    def run(self):
        self.root.mainloop()


def main():
    ap = argparse.ArgumentParser(
        description="Follower 雙臂收資料（pick/place 拆段，單機 --local raw 落地）")
    ap.add_argument("--local", nargs="?", const=Config.RAW_EPISODES_DIR,
                    default=Config.RAW_EPISODES_DIR, metavar="DIR",
                    help=f"raw episodes 落地目錄（預設 {Config.RAW_EPISODES_DIR}）")
    args = ap.parse_args()

    print("=" * 70)
    print("  Follower Data Recorder - pick/place split（單機 --local）")
    print("=" * 70)
    print(f"任務：{Config.ACTIVE_TASK}   (OPENARM_TASK)")
    print(f"  pick  指令：{Config.PICK_TASK!r}")
    print(f"  place 指令：{Config.PLACE_TASK!r}")
    print(f"  raw 落地  ：{args.local}")
    print("流程：S 開始 → 抓穩時按 SPACE 標邊界 → S 停止 → E 存（切成 pick+place 兩段）")
    print("轉檔：OPENARM_TASK=%s python3 convert_raw_to_lerobot.py" % Config.ACTIVE_TASK)
    print("=" * 70)
    print()

    try:
        app = PickPlaceRecorderGUI(local_dir=args.local)
    except NoCameraError as e:
        print(f"✗ {e}")
        sys.exit(2)
    except Exception as e:  # noqa: BLE001
        print(f"啟動失敗：{e}")
        sys.exit(1)
    app.run()


if __name__ == '__main__':
    main()
