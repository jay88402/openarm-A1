#!/usr/bin/env python3
"""
record_page.py - openarm_gui 第二頁：精簡版錄製介面

相對 collect_pickplace_gui.py 拿掉的東西：
  * pick/place 邊界切段（改成一段就是一個 episode）
  * pynput 全域熱鍵（視窗內熱鍵保留）
  * 遠端 writer service / ZMQ 串流（只做本機落地）

保留 / 新增的：
  * 三路相機即時預覽
  * 20Hz 同步取樣 observation(16) + action(16)
  * 背景 writer 執行緒，SAVE 不卡 UI
  * ★ 緊急停止（頂列已有一顆，這裡再放一顆，錄製時手不必離開這頁）
  * ★ 手臂 14 顆 + 夾爪 2 顆的即時溫度

────────────────────────────────────────────────────────────────────────────
資料格式
────────────────────────────────────────────────────────────────────────────
落地走 openarm_data.common.LeRobotWriter，欄位語義與現有收資料流程一致：

    episode_data = {
        'states':  [np.float32 x16, ...],     # follower 實測
        'actions': [np.float32 x16, ...],     # leader 指令
        'left_gripper_images' / 'right_gripper_images' / 'side_images':
                   [RGB uint8 ndarray, ...],
    }

順序都是 [左 J1-J7, 左夾爪, 右 J1-J7, 右夾爪]，與 Config.ALL_JOINT_NAMES 對齊。

★ 這裡是直接寫 LeRobot 資料集，不經過 raw episode 再轉檔那一步。如果你的流程
  依賴 raw（convert_raw_to_lerobot.py），把 _EpisodeWriter 換成 LocalEpisodeSink
  即可，介面刻意保持一致（save / written）。
"""

# ── 同目錄模組的匯入 ────────────────────────────────────────────────────
# 同一份檔案要能用三種方式執行：ros2 run（package 匯入）、python3 直接跑、
# 以及 openarm_gui 用路徑 spawn。後兩者本檔目錄自然在 sys.path 上；package 模式
# 不在，這裡補上，讓 `from gui_backend import ...` 這類裸匯入三種方式都通。
import os as _os
import sys as _sys
_PKG_DIR = _os.path.dirname(_os.path.abspath(__file__))
if _PKG_DIR not in _sys.path:
    _sys.path.insert(0, _PKG_DIR)
# ─────────────────────────────────────────────────────────────────────────

import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import numpy as np

BG = '#1e1e1e'
BG_PANEL = '#2b2b2b'
BG_ROW = '#252525'
FG = '#e0e0e0'
FG_DIM = '#808080'
OK = '#4CAF50'
WARN = '#FFB300'
BAD = '#f44336'
INFO = '#42A5F5'

MONO = ('DejaVu Sans Mono', 10)
MONO_SM = ('DejaVu Sans Mono', 9)

TEMP_WARN_C = 70
TEMP_CRIT_C = 85
GRIP_TEMP_WARN_C = 55
GRIP_TEMP_CRIT_C = 65


# ==========================================
# 相機
# ==========================================

class CameraGrabber:
    """一路相機，獨立執行緒抓最新一張。

    刻意只保留「最新一張」而不做佇列：錄製取樣是 20Hz 的定時抓取，
    積壓舊影格只會讓影像與關節資料對不上時間。
    """

    def __init__(self, key, path, width, height, fps):
        self.key = key
        self.path = path
        self.width = width
        self.height = height
        self.fps = fps
        self.cap = None
        self.frame = None
        self.error = None
        self.frame_count = 0
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

    def open(self):
        import cv2
        try:
            cap = cv2.VideoCapture(self.path, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(self.path)
            if not cap.isOpened():
                self.error = '無法開啟'
                return False
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.cap = cap
        except Exception as e:
            self.error = str(e)
            return False

        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return True

    def _loop(self):
        import cv2
        fails = 0
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                fails += 1
                if fails > 30:
                    self.error = '連續讀取失敗'
                    break
                time.sleep(0.02)
                continue
            fails = 0
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            with self._lock:
                self.frame = rgb
                self.frame_count += 1

    def latest(self):
        with self._lock:
            return None if self.frame is None else self.frame.copy()

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.cap:
            try:
                self.cap.release()
            except Exception:
                pass


# ==========================================
# 落地
# ==========================================

class _EpisodeWriter:
    """包住 LeRobotWriter，補上「延遲建立」——資料集在第一次 SAVE 才真的建立，
    這樣只是打開 GUI 看看卻沒錄任何東西時，不會留下一個空資料集。"""

    def __init__(self, camera_keys):
        from gui_backend import import_common
        self.Config = import_common().Config
        self.camera_keys = list(camera_keys)
        self.writer = None
        self.written = 0

    def _ensure(self):
        if self.writer is None:
            from gui_backend import import_common
            LeRobotWriter = import_common().LeRobotWriter
            self.writer = LeRobotWriter(
                self.Config.DATASET_DIR, self.Config.REPO_ID, self.camera_keys)
            # num_episodes 在 LeRobotWriter 是 @property，不能加括號（原本會 TypeError）
            self.written = self.writer.num_episodes
        return self.writer

    def save(self, episode_data, task):
        w = self._ensure()
        n = w.save_episode(episode_data, task)
        if n:
            self.written += 1
        return n

    def finalize(self):
        if self.writer is not None:
            self.writer.finalize()


# ==========================================
# 錄製頁
# ==========================================

class RecordPage:

    def __init__(self, parent, monitor, task=None, demo=False,
                 log=None, on_estop=None, allow_missing_cameras=False, bypass=None):
        self.parent = parent
        # 第三頁的相機 bypass：沒有相機也能錄，缺的畫面存成黑色
        self.allow_missing_cameras = bool(allow_missing_cameras)
        self.bypass = list(bypass or [])
        self.monitor = monitor
        self.demo = demo
        self._log = log or print
        self._on_estop_cb = on_estop
        self._pending = {}
        self._alive = True

        self.is_recording = False
        self.pending_save = False
        self.episode = self._blank_episode()
        self.record_started_at = None
        self.frames_dropped = 0

        self._write_queue = queue.Queue()
        self._writer = None
        self._writer_thread = None

        if demo:
            self.camera_keys = ['left_gripper', 'right_gripper', 'side']
            self.cameras = {}
            self.task_text = 'demo task'
            self.fps = 20
            self.Config = None      # demo 不落地，但補上避免任何路徑碰到未定義屬性
        else:
            self._init_backend()

        self._build()

        if not demo:
            self._sampler = threading.Thread(target=self._sample_loop, daemon=True)
            self._sampler.start()
            self._writer_thread = threading.Thread(target=self._writer_worker, daemon=True)
            self._writer_thread.start()

    # ---- 後端 ----

    def _init_backend(self):
        # 相容平鋪與 ROS package 兩種佈局，見 gui_backend.import_common
        from gui_backend import import_common
        Config = import_common().Config
        self.Config = Config
        self.fps = Config.TARGET_FPS
        self.task_text = Config.DEFAULT_TASK

        self.cameras = {}
        ordered = [Config.LEFT_GRIPPER_CAM_KEY,
                   Config.RIGHT_GRIPPER_CAM_KEY,
                   Config.SIDE_CAM_KEY]

        # 優先用 identify_hardware 的對應表（綁相機序號），解不開才退回
        # Config.USB_CAMERAS 的 by-path。by-path 記錄的是 USB 拓撲，換孔或
        # 換機器就失效 —— 那正是「影像有時候會跑掉」的成因。
        resolved = {}
        try:
            from identify_hardware import resolve_cameras
            resolved, basis = resolve_cameras()
            for key, node in resolved.items():
                self._log(f'相機 {key} → {node}（依據 {basis[key]}）')
                if basis[key] == 'by_path':
                    self._log(f'  ⚠ {key} 是靠 USB 埠比對的，換孔會跑掉')
        except Exception as e:
            self._log(f'相機對應表略過（{e}），改用 Config.USB_CAMERAS')

        for key in ordered:
            path = resolved.get(key) or Config.USB_CAMERAS.get(key)
            if not path:
                continue
            res = Config.CAPTURE_RESOLUTIONS.get(
                key, (Config.IMAGE_WIDTH, Config.IMAGE_HEIGHT))
            cam = CameraGrabber(key, path, res[0], res[1], Config.TARGET_FPS)
            if cam.open():
                self.cameras[key] = cam
                self._log(f'相機 {key} 已開啟')
            else:
                self._log(f'✗ 相機 {key} 開啟失敗：{cam.error}  ({path})')

        self.camera_keys = list(self.cameras.keys())
        if self.allow_missing_cameras:
            # 資料集欄位固定用完整的三支相機，缺的那支 LeRobotWriter 會補黑畫面。
            # 這樣有沒有接相機，寫出來的資料集結構都一樣，不會跟既有資料集衝突。
            missing = [k for k in ordered if k not in self.cameras]
            if missing:
                self._log(f'⚠ 相機 bypass：{missing} 沒有開啟，錄製時存成黑色畫面')
            self.camera_keys = list(ordered)
        elif not self.camera_keys:
            raise RuntimeError(
                '沒有偵測到任何相機，已中止（避免建立沒有影像的資料集）。\n'
                '期望路徑（Config.USB_CAMERAS）：\n'
                + '\n'.join(f'  {k}: {v}' for k, v in Config.USB_CAMERAS.items())
                + '\n\n注意：目前設定的 by-path 是 Jetson Thor 的 USB 拓撲，'
                  '在 Orin 上前綴不同，很可能要重新填。用 `ls -l /dev/v4l/by-path/` 查。')

        self._writer = _EpisodeWriter(self.camera_keys)

    def _blank_episode(self):
        ep = {'states': [], 'actions': [],
              'left_gripper_images': [], 'right_gripper_images': [],
              'side_images': [], 'timestamps': []}
        # 力矩等額外欄位：只有 TASKS 標 "extras": True 的任務才收
        cfg = getattr(self, 'Config', None)   # __init__ 早期呼叫時 Config 還沒設定
        if cfg is not None and getattr(cfg, 'RECORD_EXTRAS', False):
            ep['extras'] = {k: [] for k in cfg.EXTRA_FEATURES}
        return ep

    # ==================================================================
    # 版面
    # ==================================================================

    def _build(self):
        if self.bypass:
            # bypass 中錄的資料有欄位是 0 或黑畫面，一定要讓錄的人看見
            tk.Label(self.parent,
                     text='⚠ BYPASS 中：' + '、'.join(self.bypass) +
                          '。略過的手臂 / 夾爪資料為 0，沒接的相機存成黑畫面，'
                          '不建議混進正式資料集。',
                     bg='#8a5a00', fg='white', font=('DejaVu Sans', 11, 'bold'),
                     anchor=tk.W, padx=10, pady=6).pack(fill=tk.X, pady=(0, 6))

        top = tk.Frame(self.parent, bg=BG)
        top.pack(fill=tk.X)

        self._build_controls(top)
        self._build_temps(self.parent)

        body = tk.Frame(self.parent, bg=BG)
        body.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        self._build_cameras(body)
        self._build_joints(body)

    def _build_controls(self, parent):
        box = tk.Frame(parent, bg=BG_PANEL, padx=12, pady=10)
        box.pack(fill=tk.X)

        self.rec_btn = tk.Button(
            box, text='● 開始錄製  (R)', font=('DejaVu Sans', 15, 'bold'),
            bg=OK, fg='white', width=16, height=2, takefocus=0,
            command=self.toggle_recording)
        self.rec_btn.pack(side=tk.LEFT)

        self.save_btn = tk.Button(
            box, text='儲存  (S)', font=('DejaVu Sans', 12, 'bold'),
            bg='#3a3a3a', fg='#5a5a5a', state=tk.DISABLED,
            width=12, height=2, takefocus=0, command=self.save_episode)
        self.save_btn.pack(side=tk.LEFT, padx=(10, 0))

        self.discard_btn = tk.Button(
            box, text='捨棄  (D)', font=('DejaVu Sans', 12, 'bold'),
            bg='#3a3a3a', fg='#5a5a5a', state=tk.DISABLED,
            width=12, height=2, takefocus=0, command=self.discard_episode)
        self.discard_btn.pack(side=tk.LEFT, padx=(10, 0))

        info = tk.Frame(box, bg=BG_PANEL)
        info.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(20, 0))
        self.status_lbl = tk.Label(info, text='待命', bg=BG_PANEL, fg=FG,
                                   font=('DejaVu Sans', 15, 'bold'), anchor=tk.W)
        self.status_lbl.pack(fill=tk.X)
        self.detail_lbl = tk.Label(info, text='', bg=BG_PANEL, fg=FG_DIM,
                                   font=MONO, anchor=tk.W)
        self.detail_lbl.pack(fill=tk.X)

        # 錄製頁自己的緊急停止：錄到一半出事時，手不用先移到頂列去找按鈕
        self.estop_btn = tk.Button(
            box, text='🛑 緊急停止', font=('DejaVu Sans', 15, 'bold'),
            bg=BAD, fg='white', activebackground='#c62828',
            relief=tk.RAISED, bd=4, width=13, height=2, takefocus=0,
            command=self._trigger_estop)
        self.estop_btn.pack(side=tk.RIGHT)

        for seq, fn in (('<r>', self.toggle_recording), ('<R>', self.toggle_recording),
                        ('<s>', self.save_episode), ('<S>', self.save_episode),
                        ('<d>', self.discard_episode), ('<D>', self.discard_episode)):
            self.parent.winfo_toplevel().bind(seq, lambda e, f=fn: self._hotkey(e, f))

    @staticmethod
    def _hotkey(event, fn):
        """在輸入框裡打字（例如第三頁的密碼、參數）時，R / S / D 不能被當成快捷鍵。"""
        try:
            cls = event.widget.winfo_class()
        except Exception:
            cls = ''
        if cls in ('Entry', 'TEntry', 'TCombobox', 'Text', 'Spinbox', 'TSpinbox'):
            return
        fn()

    def _build_temps(self, parent):
        frame = ttk.LabelFrame(parent, text='溫度', padding=6)
        frame.pack(fill=tk.X, pady=(8, 0))

        self.temp_cells = {}
        for side, tag in (('left', 'L'), ('right', 'R')):
            row = tk.Frame(frame, bg=BG)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=f'{tag} 臂', bg=BG, fg=FG_DIM, font=MONO,
                     width=6, anchor=tk.W).pack(side=tk.LEFT)
            for j in range(1, 8):
                cell = tk.Frame(row, bg=BG_ROW, padx=4)
                cell.pack(side=tk.LEFT, padx=2)
                tk.Label(cell, text=f'J{j}', bg=BG_ROW, fg=FG_DIM,
                         font=MONO_SM).pack()
                lbl = tk.Label(cell, text='--', bg=BG_ROW, fg=FG_DIM,
                               font=MONO, width=5)
                lbl.pack()
                self.temp_cells[(tag, j)] = lbl

            cell = tk.Frame(row, bg=BG_ROW, padx=4)
            cell.pack(side=tk.LEFT, padx=(14, 2))
            tk.Label(cell, text='夾爪', bg=BG_ROW, fg=FG_DIM,
                     font=MONO_SM).pack()
            lbl = tk.Label(cell, text='--', bg=BG_ROW, fg=FG_DIM,
                           font=MONO, width=6)
            lbl.pack()
            self.temp_cells[(tag, 'grip')] = lbl

            self.temp_cells[(tag, 'note')] = tk.Label(
                row, text='', bg=BG, fg=FG_DIM, font=MONO_SM, anchor=tk.W)
            self.temp_cells[(tag, 'note')].pack(side=tk.LEFT, padx=(12, 0))

    def _build_cameras(self, parent):
        frame = ttk.LabelFrame(parent, text='相機', padding=4)
        frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.canvases = {}
        self._photo_refs = {}
        for key in self.camera_keys:
            cell = tk.Frame(frame, bg=BG)
            cell.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
            tk.Label(cell, text=key, bg=BG, fg=FG_DIM, font=MONO_SM).pack()
            canvas = tk.Canvas(cell, bg='#101010', highlightthickness=0, height=280)
            canvas.pack(fill=tk.BOTH, expand=True)
            self.canvases[key] = canvas

    def _build_joints(self, parent):
        frame = ttk.LabelFrame(parent, text='關節（實測 / 指令，單位：度）', padding=4)
        frame.pack(side=tk.LEFT, fill=tk.BOTH, padx=(8, 0))

        header = tk.Frame(frame, bg=BG)
        header.pack(fill=tk.X)
        for text, w in (('J', 5), ('L 實測', 8), ('L 指令', 8), ('L 力矩', 8),
                        ('R 實測', 8), ('R 指令', 8), ('R 力矩', 8)):
            tk.Label(header, text=text, bg=BG, fg=FG_DIM, font=MONO_SM,
                     width=w, anchor=tk.CENTER).pack(side=tk.LEFT)

        self.joint_cells = {}
        for j in range(1, 8):
            row = tk.Frame(frame, bg=BG_ROW if j % 2 else BG)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=f'J{j}', bg=row['bg'], fg=FG_DIM, font=MONO,
                     width=5, anchor=tk.CENTER).pack(side=tk.LEFT)
            for tag in ('L_pos', 'L_tgt', 'L_eff', 'R_pos', 'R_tgt', 'R_eff'):
                lbl = tk.Label(row, text='---', bg=row['bg'], fg=FG,
                               font=MONO, width=8, anchor=tk.CENTER)
                lbl.pack(side=tk.LEFT)
                self.joint_cells[(tag, j)] = lbl

        # 夾爪負載（XL430 Present Load，0.1% 單位，與手臂的 Nm 不同量綱，分開顯示）
        tk.Frame(frame, bg='#3a3a3a', height=1).pack(fill=tk.X, pady=(3, 2))
        grow = tk.Frame(frame, bg=BG)
        grow.pack(fill=tk.X)
        tk.Label(grow, text='夾爪', bg=BG, fg=FG_DIM, font=MONO,
                 width=5, anchor=tk.CENTER).pack(side=tk.LEFT)
        self.grip_load_cells = {}
        for tag, label in (('L', '左負載'), ('R', '右負載')):
            tk.Label(grow, text=label, bg=BG, fg=FG_DIM, font=MONO_SM,
                     width=8, anchor=tk.CENTER).pack(side=tk.LEFT)
            lbl = tk.Label(grow, text='---', bg=BG, fg=FG, font=MONO,
                           width=16, anchor=tk.CENTER)
            lbl.pack(side=tk.LEFT)
            self.grip_load_cells[tag] = lbl

    # ==================================================================
    # 錄製
    # ==================================================================

    def toggle_recording(self):
        if self.is_recording:
            self.stop_recording()
        else:
            self.start_recording()

    def start_recording(self):
        if self.is_recording or self.pending_save:
            return
        snap = self.monitor.snapshot()
        if snap['estop']:
            self._log('✗ 緊急停止生效中，無法開始錄製')
            return
        if snap['arm']['state'] != 'ENGAGED':
            self._log(f'✗ bridge 目前是 {snap["arm"]["state"]}，尚未接合，無法錄製')
            return
        self.episode = self._blank_episode()
        self.frames_dropped = 0
        self._extras_warned = False
        self.record_started_at = time.monotonic()
        self.is_recording = True
        self._log('● 開始錄製')

    def stop_recording(self):
        if not self.is_recording:
            return
        self.is_recording = False
        self.pending_save = len(self.episode['states']) > 0
        n = len(self.episode['states'])
        self._log(f'■ 停止錄製，共 {n} 幀'
                  + (f'（掉幀 {self.frames_dropped}）' if self.frames_dropped else ''))
        if not self.pending_save:
            self._log('  沒有任何資料，不需儲存')

    def save_episode(self):
        if not self.pending_save:
            return
        episode = self.episode
        self.episode = self._blank_episode()
        self.pending_save = False
        n = len(episode['states'])
        self._log(f'儲存中… {n} 幀（背景寫入，不會卡住畫面）')
        self._write_queue.put((episode, self.task_text))

    def discard_episode(self):
        if not self.pending_save:
            return
        if not self._confirm('discard', self.discard_btn, '再按一次確認捨棄'):
            return
        n = len(self.episode['states'])
        self.episode = self._blank_episode()
        self.pending_save = False
        self._log(f'已捨棄 {n} 幀')

    def _trigger_estop(self):
        if self._on_estop_cb:
            self._on_estop_cb()

    def on_estop(self):
        """由主 GUI 呼叫：緊急停止時中止錄製，但保留已錄的資料等待人為決定。

        刻意不自動捨棄 —— 緊急停止前的那段資料往往正是最需要看的東西。
        """
        if self.is_recording:
            self.is_recording = False
            self.pending_save = len(self.episode['states']) > 0
            self._log('🛑 緊急停止：錄製已中止，'
                      + ('資料保留，可自行決定儲存或捨棄' if self.pending_save else '無資料'))

    # ---- 取樣 ----

    def _sample_loop(self):
        period = 1.0 / self.fps
        next_t = time.monotonic()
        while self._alive:
            next_t += period
            now = time.monotonic()
            time.sleep(max(0.0, next_t - now))
            if next_t < time.monotonic() - period:
                next_t = time.monotonic()
            if not self.is_recording:
                continue
            try:
                self._sample_once()
            except Exception as e:
                self.frames_dropped += 1
                if self.frames_dropped <= 3:
                    self._log(f'取樣失敗：{e}')

    def _sample_once(self):
        state, action = self.monitor.latest_frame()
        if state is None or action is None:
            self.frames_dropped += 1
            return
        extras = None
        if 'extras' in self.episode:
            extras = self.monitor.latest_extras()
            if extras is None:
                # 缺力矩就整幀丟掉，不補 0；常見原因是 gripper_node 還沒更新成發布 effort
                self.frames_dropped += 1
                if not getattr(self, '_extras_warned', False):
                    self._extras_warned = True
                    self._log('⚠ 力矩欄位缺值或過期，該幀已丟棄'
                              '（gripper_node 是否已發布 effort？bridge 是否在線？）')
                return
        frames = {}
        for key, cam in self.cameras.items():
            img = cam.latest()
            if img is None:
                self.frames_dropped += 1
                return
            frames[key] = img

        ep = self.episode
        ep['states'].append(np.asarray(state, dtype=np.float32))
        ep['actions'].append(np.asarray(action, dtype=np.float32))
        ep['timestamps'].append(time.time())
        if extras is not None:
            for k, v in extras.items():
                ep['extras'][k].append(np.asarray(v, dtype=np.float32))
        ep['left_gripper_images'].append(frames.get(self.Config.LEFT_GRIPPER_CAM_KEY))
        ep['right_gripper_images'].append(frames.get(self.Config.RIGHT_GRIPPER_CAM_KEY))
        ep['side_images'].append(frames.get(self.Config.SIDE_CAM_KEY))

    # ---- 背景寫入 ----

    def _writer_worker(self):
        while self._alive:
            try:
                item = self._write_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            episode, task = item
            try:
                n = self._writer.save(episode, task)
                self._log(f'✓ 已寫入 {n} 幀，資料集共 {self._writer.written} 集')
            except Exception as e:
                self._log(f'✗ 寫入失敗：{e}')

    # ==================================================================
    # 更新
    # ==================================================================

    def update(self, snap):
        if not self._alive:
            return
        self._expire_confirms()
        self._update_status(snap)
        self._update_temps(snap)
        self._update_joints(snap)
        self._update_cameras()

    def _update_status(self, snap):
        pend = self._write_queue.qsize()
        if snap['estop']:
            self.status_lbl.config(text='🛑 緊急停止', fg=BAD)
        elif self.is_recording:
            n = len(self.episode['states'])
            secs = time.monotonic() - (self.record_started_at or time.monotonic())
            self.status_lbl.config(text=f'● 錄製中  {n} 幀 / {secs:5.1f}s', fg=BAD)
        elif self.pending_save:
            self.status_lbl.config(
                text=f'待處理  {len(self.episode["states"])} 幀', fg=WARN)
        else:
            self.status_lbl.config(text='待命', fg=FG)

        written = self._writer.written if self._writer else 0
        bits = [f'資料集 {written} 集']
        if pend:
            bits.append(f'寫入佇列 {pend}')
        if self.frames_dropped:
            bits.append(f'掉幀 {self.frames_dropped}')
        bits.append(f'bridge {snap["arm"]["state"]}')
        if 'extras' in self.episode:
            g = snap.get('gripper', {})
            pwm, thr = g.get('pwm_limit'), g.get('load_threshold')
            oc = g.get('oc_enabled')
            bits.append('力矩記錄 ON')
            if pwm is not None:
                bits.append(f'PWM{int(pwm)}')
            if oc is False:
                bits.append('夾持限制 OFF')
            elif thr is not None:
                bits.append(f'門檻{int(thr)}')
        self.detail_lbl.config(
            text='   '.join(bits),
            fg=WARN if (pend or self.frames_dropped) else FG_DIM)

        engaged = snap['arm']['state'] == 'ENGAGED' and not snap['estop']
        if self.is_recording:
            self.rec_btn.config(text='■ 停止錄製  (R)', bg=BAD, state=tk.NORMAL)
        elif engaged and not self.pending_save:
            self.rec_btn.config(text='● 開始錄製  (R)', bg=OK, state=tk.NORMAL)
        else:
            self.rec_btn.config(text='● 開始錄製  (R)', bg='#3a3a3a',
                                state=tk.DISABLED)

        for btn in (self.save_btn, self.discard_btn):
            if self.pending_save:
                btn.config(state=tk.NORMAL,
                           bg=INFO if btn is self.save_btn else '#5a5a5a', fg='white')
            else:
                btn.config(state=tk.DISABLED, bg='#3a3a3a', fg='#5a5a5a')

        if snap['estop']:
            self.estop_btn.config(text='🛑 已停止', bg='#7f1010', state=tk.DISABLED)
        else:
            self.estop_btn.config(text='🛑 緊急停止', bg=BAD, state=tk.NORMAL)

    def _update_temps(self, snap):
        joints = snap['arm']['joints']
        for (tag, j), lbl in self.temp_cells.items():
            if j in ('note',):
                continue
            if j == 'grip':
                side = 'left' if tag == 'L' else 'right'
                t = snap['gripper']['sides'].get(side, {}).get('temp_c')
                if t is None:
                    lbl.config(text='--', fg=FG_DIM)
                else:
                    lbl.config(text=f'{int(t)}°',
                               fg=BAD if t >= GRIP_TEMP_CRIT_C else
                                  (WARN if t >= GRIP_TEMP_WARN_C else FG_DIM))
                continue
            d = joints.get((tag, j))
            if not d or d['temp_mos'] is None:
                lbl.config(text='--', fg=FG_DIM)
                continue
            t = max(d['temp_mos'] or 0, d['temp_rotor'] or 0)
            lbl.config(text=f'{int(t)}°',
                       fg=BAD if t >= TEMP_CRIT_C else
                          (WARN if t >= TEMP_WARN_C else FG_DIM))

        for tag in ('L', 'R'):
            side_joints = [d for (s, _), d in joints.items() if s == tag]
            bad = [f'J{j}' for (s, j), d in sorted(joints.items())
                   if s == tag and not d['driving']]
            note = self.temp_cells[(tag, 'note')]
            if bad:
                note.config(text=f'⚠ 未致能：{" ".join(bad)}', fg=BAD)
            elif side_joints:
                hot = max((max(d['temp_mos'] or 0, d['temp_rotor'] or 0)
                           for d in side_joints), default=0)
                if hot >= TEMP_CRIT_C:
                    note.config(text='🔥 過熱，建議立刻停機降溫', fg=BAD)
                elif hot >= TEMP_WARN_C:
                    note.config(text='溫度偏高', fg=WARN)
                else:
                    note.config(text='', fg=FG_DIM)

    def _update_joints(self, snap):
        joints = snap['arm']['joints']
        try:
            efforts = self.monitor.arm_effort()
        except Exception:
            efforts = {}

        for j in range(1, 8):
            for tag in ('L', 'R'):
                d = joints.get((tag, j))
                pos_lbl = self.joint_cells[(f'{tag}_pos', j)]
                tgt_lbl = self.joint_cells[(f'{tag}_tgt', j)]
                eff_lbl = self.joint_cells[(f'{tag}_eff', j)]
                if not d:
                    for lbl in (pos_lbl, tgt_lbl, eff_lbl):
                        lbl.config(text='---', fg=FG_DIM)
                    continue
                pos = d['pos_deg']
                tgt = d['target_deg']
                pos_lbl.config(text=f'{pos:+6.1f}' if pos is not None else '---',
                               fg=FG if d['driving'] else BAD)
                tgt_lbl.config(text=f'{tgt:+6.1f}' if tgt is not None else '---',
                               fg=INFO)

                eff = efforts.get((tag, j))
                if eff is None:
                    eff_lbl.config(text='---', fg=FG_DIM)
                else:
                    # 門檻是相對值：DM4310 額定 ~10Nm、4340 ~15、8009P ~54，
                    # 這裡只用絕對值粗分三段，真正的判讀看趨勢而不是單點。
                    a = abs(eff)
                    eff_lbl.config(
                        text=f'{eff:+6.2f}',
                        fg=BAD if a > 8.0 else (WARN if a > 4.0 else FG))

        # 夾爪負載
        full = snap['gripper'].get('load_fullscale') or 1000.0
        thr = snap['gripper'].get('load_threshold')
        for tag, side in (('L', 'left'), ('R', 'right')):
            g = snap['gripper']['sides'].get(side, {})
            load = g.get('load_raw')
            lbl = self.grip_load_cells[tag]
            if load is None:
                lbl.config(text='---', fg=FG_DIM)
                continue
            pct = abs(load) / full * 100.0
            if g.get('overcurrent'):
                color = BAD
            elif thr and abs(load) > thr * 0.8:
                color = WARN
            else:
                color = FG
            lbl.config(text=f'{int(load):+5d} ({pct:3.0f}%)', fg=color)

    def _update_cameras(self):
        if self.demo:
            return
        try:
            from PIL import Image as PILImage, ImageTk
        except ImportError:
            return
        for key, canvas in self.canvases.items():
            cam = self.cameras.get(key)
            if cam is None:
                if key not in self._photo_refs:
                    w = max(canvas.winfo_width(), 1)
                    h = max(canvas.winfo_height(), 1)
                    canvas.delete('all')
                    canvas.create_text(w // 2, h // 2, text='未連接\n（錄製時存成黑畫面）',
                                       fill=FG_DIM, font=MONO, justify=tk.CENTER)
                    if w > 20:
                        self._photo_refs[key] = None   # 畫過一次就好
                continue
            img = cam.latest()
            if img is None:
                continue
            w = max(canvas.winfo_width(), 1)
            h = max(canvas.winfo_height(), 1)
            if w < 20 or h < 20:
                continue
            ih, iw = img.shape[:2]
            scale = min(w / iw, h / ih)
            size = (max(1, int(iw * scale)), max(1, int(ih * scale)))
            try:
                pil = PILImage.fromarray(img).resize(size)
                photo = ImageTk.PhotoImage(pil)
            except Exception:
                continue
            canvas.delete('all')
            canvas.create_image(w // 2, h // 2, image=photo)
            # 一定要保留參考，否則 PhotoImage 會被 GC 掉、畫面變全黑
            self._photo_refs[key] = photo

    # ---- 二段確認 ----

    def _confirm(self, key, widget, prompt):
        now = time.monotonic()
        if now - self._pending.get(key, 0.0) < 3.0:
            self._pending.pop(key, None)
            return True
        self._pending[key] = now
        self._pending[key + '_text'] = widget.cget('text')
        widget.config(text=prompt)
        return False

    def _expire_confirms(self):
        now = time.monotonic()
        for key in [k for k in self._pending if not k.endswith('_text')]:
            if now - self._pending[key] >= 3.0:
                text = self._pending.pop(key + '_text', None)
                self._pending.pop(key, None)
                if key == 'discard' and text:
                    self.discard_btn.config(text=text)

    # ==================================================================

    def shutdown(self):
        self._alive = False
        self.is_recording = False
        # 等背景寫入把佇列清空，否則最後一集會遺失
        deadline = time.monotonic() + 30.0
        while not self._write_queue.empty() and time.monotonic() < deadline:
            time.sleep(0.2)
        for cam in getattr(self, 'cameras', {}).values():
            cam.close()
        try:
            if self._writer:
                self._writer.finalize()
        except Exception as e:
            self._log(f'finalize 失敗：{e}')
