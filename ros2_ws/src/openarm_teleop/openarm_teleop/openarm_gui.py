#!/usr/bin/env python3
"""
openarm_gui.py - OpenArm 雙臂遙操作主控 GUI

    ros2 run openarm_teleop openarm_gui --task red_can     # colcon build 後
    python3 openarm_gui.py --task red_can                  # 不 build、直接跑原始碼也可以
    python3 openarm_gui.py --demo                          # 離線試玩版面（不碰硬體、不需 ROS）
    python3 openarm_gui.py --check                         # 只做環境檢查

────────────────────────────────────────────────────────────────────────────
分頁流程
────────────────────────────────────────────────────────────────────────────

  第一頁 硬體連接（依序解鎖，前一步沒過就按不下去）
      ① 連接 leader    啟動 leader_publisher --headless，等 16 顆馬達掃到
      ② 零位確認       全部關節 |θ| ≤ 容差才放行 ★安全閘門
      ③ CAN 啟動       ip link 帶起 can4/can5（只帶介面，不出力）
      ④ CAN 連接       啟動 bridge + gripper_node，等全部馬達致能
      ⑤ 啟動遙操作     送 /leader_enable，bridge 走對位接合

  第二頁 錄製（五步全綠才解鎖）
      精簡版錄製介面 + 緊急停止 + 手臂/夾爪溫度

  第三頁 相機
      三支相機的畫面與狀態、翻轉方向（錄製也套用），點畫面放大。見 camera_page.py

  第四頁 設定 / 硬體狀態（隨時可進，要密碼）
      bypass（單臂 / 不用夾爪 / 相機可缺）、安全與夾爪參數、裝置對應、
      連上後各硬體的即時狀態。節點執行中只能看不能改。見 settings_page.py

  第五頁 回報問題
      自動附上狀態、log、截圖，存本機並上傳 Google Drive。任何一頁按 F12 直接截圖回報。
      見 bug_page.py

★ 為什麼零位確認是安全閘門：
  bridge 一旦接合，follower 會去追 leader 的角度乘上 JOINT_MAPPING_SCALE
  （1.2~1.5 倍）。如果 leader 開機時擺在一個離零點很遠的姿態，接合瞬間
  follower 就會被命令做一次大幅度移動。先確認 leader 在零位附近，等於保證
  follower 從一個已知的、接近收合的姿態開始。

  （bridge 本身還有第二道防線：REQUIRE_POSITION_MATCH 會要求 leader 與
  follower 姿態對齊才接合。兩道是互補的，不是重複。）

────────────────────────────────────────────────────────────────────────────
程序架構
────────────────────────────────────────────────────────────────────────────
GUI 是「監管者」，三個節點仍是獨立行程：

    openarm_gui.py ──spawn──> leader_publisher.py --headless
                   ──spawn──> bridge.py
                   ──spawn──> gripper_node.py

這樣 GUI 崩潰不會讓手臂失去支撐（bridge 還活著、還在撐），bridge 崩潰 GUI
也還能顯示並讓你重試。代價是緊急停止要走 ROS 訊息，補償措施見 gui_backend.py
的心跳機制。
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

import argparse
import importlib.util
import math
import os
import collections
import queue
import sys
import threading
import time

# ★ 相依檢查必須排在 tkinter / cv2 這些重量級匯入「之前」。
#   否則缺哪個就在那一行直接 ModuleNotFoundError，使用者看到的是一行
#   traceback，修完再跑又撞下一個 —— 一次列完才對。
#   用 find_spec 只探測不載入，探測本身不會失敗。

# demo 只需要前兩項：在一台什麼都沒裝的筆電上，
#   sudo apt install python3-tk python3-numpy
# 就能直接看畫面，不必先 build 好幾 GB 的容器。
_DEMO_DEPS = (
    ('tkinter', 'GUI 本體', 'sudo apt install python3-tk'),
    ('numpy', '資料處理', 'sudo apt install python3-numpy'),
)
_DEPS = _DEMO_DEPS + (
    ('cv2', '相機擷取', 'sudo apt install python3-opencv'),
    ('PIL', '相機預覽', 'sudo apt install python3-pil python3-pil.imagetk'),
)
_ROS_DEPS = (
    ('rclpy', 'ROS 2 介面', 'source /opt/ros/jazzy/setup.bash'),
)


def _missing_modules(include_ros=True, demo=False):
    out = []
    deps = _DEMO_DEPS if demo else (_DEPS + (_ROS_DEPS if include_ros else ()))
    for name, why, fix in deps:
        try:
            found = importlib.util.find_spec(name) is not None
        except (ImportError, ValueError):
            found = False
        if not found:
            out.append((name, why, fix))
    return out


if __name__ == '__main__':
    _demo_mode = '--demo' in sys.argv
    _miss = _missing_modules(include_ros=not _demo_mode, demo=_demo_mode)
    if _miss:
        print('✗ 缺少必要套件：')
        for name, why, fix in _miss:
            print(f'  • {name:<10} （{why}）   → {fix}')
        if _demo_mode:
            print('\n--demo 只需要上面這些，裝完就能在主機上直接跑，不必進容器。')
        else:
            print('\n這些在 openarm 容器映像（thor / orin / pc）裡都有，'
                  '出現這個訊息通常代表你是在主機上跑，不是在容器裡。'
                  '\n只想看畫面的話改用 --demo。')
        sys.exit(1)

import tkinter as tk
from ui_scale import F
from tkinter import ttk
import ui_scale

from gui_backend import (
    CAN_INTERFACES, ProcessSupervisor, RosThread,
    bring_up_can, can_interface_state, resolve_can_interfaces, resolve_can_map,
)
import gui_settings

# ---- 配色 ----
BG = '#1e1e1e'
BG_PANEL = '#2b2b2b'
BG_ROW = '#252525'
FG = '#e0e0e0'
FG_DIM = '#808080'
OK = '#4CAF50'
WARN = '#FFB300'
BAD = '#f44336'
INFO = '#42A5F5'

MONO = F(11, mono=True)
MONO_SM = F(10, mono=True)

UPDATE_MS = 150

HERE = os.path.dirname(os.path.abspath(__file__))

# 被 spawn 的三個節點腳本要去哪裡找。
# 預設是「跟 openarm_gui.py 同一個目錄」—— 因為 GUI 是用 sys.executable 直接
# 跑它們，不是走 ros2 run 的 entry point。
# 若你的 repo 把節點放在 ROS package 裡（例如 openarm_bringup/openarm_bringup/），
# 設 OPENARM_NODE_DIR 指過去即可，不必複製第二份。
#   export OPENARM_NODE_DIR=/workspace/ros2_ws/src/openarm_bringup/openarm_bringup
NODE_DIRS = list(dict.fromkeys(
    d for d in (os.environ.get('OPENARM_NODE_DIR'), HERE, os.getcwd()) if d))

NODE_SCRIPTS = ('leader_publisher.py', 'bridge.py', 'gripper_node.py')

# 由 OpenArmGUI.__init__ 用 resolve_can_interfaces() 填入（這裡只是預設值）
_CAN_PAIR, _CAN_SRC = CAN_INTERFACES, '預設'


def _script(name):
    """找到節點腳本的絕對路徑。找不到就丟出「有講清楚去哪找過」的錯誤。

    ★ 這裡最怕的不是找不到，是「找到了但不是你以為的那一份」。
      如果 repo 裡同時存在 package 內的 bridge.py 和散在 src/ 的 bridge.py，
      ros2 run 用前者、這個 GUI 用後者，改了一份另一份沒改 —— 那種不一致
      非常難查。所以只認一個來源，並且啟動時就把實際用的路徑印出來。
    """
    for d in NODE_DIRS:
        path = os.path.join(d, name)
        if os.path.isfile(path):
            return path
    raise FileNotFoundError(
        f'找不到 {name}。已搜尋：\n' +
        '\n'.join(f'  {d}' for d in NODE_DIRS) +
        '\n把節點腳本跟 openarm_gui.py 放在同一個目錄，'
        '或設定 OPENARM_NODE_DIR 指向它們所在的位置。')


def preflight(demo=False):
    """啟動前檢查：相依套件、節點腳本位置、ROS workspace 是否已 source。

    刻意在「碰硬體之前」就做完，而且一次把所有缺的東西列出來 ——
    不要讓人修一個、重跑、再發現下一個。
    """
    problems, notes = [], []

    if not demo:
        for name in NODE_SCRIPTS:
            try:
                notes.append(f'{name} → {_script(name)}')
            except FileNotFoundError as e:
                problems.append(str(e))

        try:
            from gui_backend import import_common
            mod = import_common()
            notes.append(f'common 模組 → {getattr(mod, "__file__", "?")}')
        except SystemExit:
            notes.append('common 模組 → 找到了（尚未指定 OPENARM_TASK，稍後會問）')
        except ImportError as e:
            problems.append(f'錄製頁需要的 common.py 找不到：{e}')

        # ---- CAN 對應 ----
        try:
            from gui_backend import resolve_can_interfaces
            pair, src = resolve_can_interfaces()
            notes.append(f'CAN 介面 → 左={pair[0]} 右={pair[1]}（{src}）')
        except Exception as e:
            notes.append(f'⚠ CAN 對應解析失敗：{e}')

        # ---- 錄製相依（只影響第二頁，不擋硬體連接，所以列為警告）----
        for mod, why in (('lerobot', '寫 LeRobot 資料集'), ('av', '影片編碼 (PyAV)')):
            try:
                ok = importlib.util.find_spec(mod) is not None
            except (ImportError, ValueError):
                ok = False
            if not ok:
                notes.append(f'⚠ 缺少 {mod}（{why}）—— 第一頁可用，錄製頁存檔會失敗')

        try:
            from gui_backend import probe_video_encoder
            env = os.environ.get('OPENARM_VCODEC')
            table = []
            for c in ('hevc_nvenc', 'h264_nvenc', 'h264', 'libsvtav1'):
                r = probe_video_encoder(c)
                table.append(f'{c}={"✓" if r else ("?" if r is None else "✗")}')
            notes.append('影像編碼器 → ' + '  '.join(table) +
                         (f'   (OPENARM_VCODEC={env})' if env else
                          '   (未指定時：hevc_nvenc，不可用會自動退回 h264 → libsvtav1)'))
        except Exception as e:
            notes.append(f'⚠ 編碼器檢查失敗：{e}')

    notes += wsl_notes()
    return problems, notes


def wsl_notes():
    """在 Windows 的 WSL2（或 WSL2 上的 Docker）裡執行時，提醒已知限制。"""
    try:
        with open('/proc/version') as f:
            if 'microsoft' not in f.read().lower():
                return []
    except Exception:
        return []
    out = ['⚠ 偵測到 WSL2（Windows）。已知限制，詳見 DEPLOY.md「Windows / WSL2」：']
    if not os.path.isdir('/sys/module/can') and not os.path.exists('/proc/net/can'):
        out.append('  • 這個核心沒有 SocketCAN：步驟③④ 無法使用，要自己編 WSL 核心加上 CAN / gs_usb')
    if not any(n.startswith('video') for n in os.listdir('/dev')):
        out.append('  • 沒有 /dev/video*：預設 WSL 核心沒有 UVC 相機驅動，要自編核心')
    out.append('  • USB 裝置要先在 Windows 用 usbipd bind / attach 接進 WSL')
    out.append('  • 即時性：虛擬機加上 USB/IP 會有延遲抖動，不建議用來實際操作手臂')
    return out


# ==========================================
# 步驟定義
# ==========================================

PENDING, RUNNING, DONE, FAILED = 'PENDING', 'RUNNING', 'DONE', 'FAILED'

STEP_COLORS = {
    PENDING: FG_DIM,
    RUNNING: WARN,
    DONE: OK,
    FAILED: BAD,
}
STEP_MARKS = {PENDING: '○', RUNNING: '◐', DONE: '●', FAILED: '✗'}


class Step:
    def __init__(self, key, title, button, detail):
        self.key = key
        self.title = title
        self.button = button
        self.detail = detail
        self.state = PENDING
        self.message = ''


# ==========================================
# 主視窗
# ==========================================

class OpenArmGUI:

    def __init__(self, task=None, demo=False):
        self.demo = demo
        self.task = task
        self.log_queue = queue.Queue()
        self.supervisor = ProcessSupervisor(on_log=self.log_queue.put)
        self._alive = True
        self._pending = {}
        self._render_errors = {}
        self.record_page = None
        self.settings_page = None
        self.camera_page = None
        self.bug_page = None
        self.zoom = None
        self.log_history = collections.deque(maxlen=2000)   # 給問題回報用
        self._loading_page2 = False
        self._blink_n = 0
        self._can_map = None        # 步驟③ 實際帶起的介面，步驟④ 原樣交給 bridge

        # 第三頁的設定（bypass / 參數），每台電腦一份
        self.settings, self._settings_msg = gui_settings.load()

        # 與 bridge.py 共用同一份 hardware_map.json，兩邊才會帶起同一組介面
        global _CAN_PAIR, _CAN_SRC
        _CAN_PAIR, _CAN_SRC = resolve_can_interfaces()

        self.steps = [
            Step('leader', '① 連接 leader', '連接 leader',
                 '開啟 /dev/u2d2_leader，掃描 16 顆 Dynamixel（此時不發布任何指令）'),
            Step('zero', '② 零位確認', '確認零位',
                 '所有關節必須在零點附近，follower 才能從已知姿態開始'),
            Step('can_up', '③ CAN 啟動', '帶起 CAN', self._can_detail()),
            Step('can_conn', '④ CAN 連接', '連接手臂與夾爪',
                 '啟動 bridge + gripper_node，等待全部馬達回報致能'),
            Step('engage', '⑤ 啟動遙操作', '開始跟隨',
                 'leader 開始發布，bridge 對位後接合'),
        ]
        self.step_by_key = {s.key: s for s in self.steps}

        # ---- ROS ----
        if demo:
            from gui_backend_demo import DemoMonitor
            self.ros = None
            self.monitor = DemoMonitor()
        else:
            self.ros = RosThread()
            self.monitor = self.ros.start()
        self.monitor.set_fill(gui_settings.active_arms(self.settings),
                              not self.settings['bypass']['gripper'])

        # ---- 相機（相機頁與錄製頁共用）----
        from camera_hub import CameraHub, DemoCameraHub
        hub_cls = DemoCameraHub if demo else CameraHub
        self.camera_hub = hub_cls(lambda: self.settings['cameras'], log=self.log_queue.put)

        # ---- 視窗 ----
        self.root = tk.Tk()
        self.root.title('OpenArm 雙臂遙操作主控')
        # 字型跟著視窗縮放；第一次開啟配合螢幕大小（見 ui_scale.py）
        ui_scale.install(self.root)
        self.root.minsize(900, 600)
        self.root.configure(bg=BG)
        self.style = ttk.Style()
        self.style.theme_use('clam')
        self._configure_styles()

        self._build()
        self.log_queue.put(f'設定：{self._settings_msg}')
        items = gui_settings.bypass_items(self.settings)
        if items:
            self.log_queue.put(f'⚠ bypass 生效中：{"、".join(items)}')
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)
        self.root.bind('<Escape>', lambda e: self.on_estop())
        self.root.bind('<F12>', lambda e: self.quick_report())
        self.root.after(UPDATE_MS, self._tick)

    def _configure_styles(self):
        s = self.style
        s.configure('TFrame', background=BG)
        s.configure('TLabel', background=BG, foreground=FG, font=F(10))
        s.configure('TNotebook', background=BG, borderwidth=0)
        s.configure('TNotebook.Tab', background=BG_PANEL, foreground=FG_DIM,
                    padding=(20, 10), font=F(12, 'bold'))
        s.map('TNotebook.Tab',
              background=[('selected', '#3a3a3a')],
              foreground=[('selected', FG), ('disabled', '#4a4a4a')])
        s.configure('TLabelframe', background=BG, foreground=FG, bordercolor='#3a3a3a')
        s.configure('TLabelframe.Label', background=BG, foreground=FG,
                    font=F(11, 'bold'))

    # ==================================================================
    # 設定（第三頁）
    # ==================================================================

    def log(self, text):
        self.log_queue.put(text)

    def _can_detail(self):
        arms = gui_settings.active_arms(self.settings)
        cmap, src = resolve_can_map(arms)
        names = '  '.join(f'{"左" if a == "left" else "右"}={cmap[a]}' for a in arms)
        return f'ip link 帶起 {names}（只帶介面，馬達不會出力；來源：{src}）'

    def _snap(self):
        """monitor 的 snapshot 再套上 bypass 設定。所有判斷都用這個。"""
        return gui_settings.apply_to_snapshot(self.monitor.snapshot(), self.settings)

    def apply_settings(self, cfg):
        """第三頁按「儲存並套用」後呼叫。只會在沒有節點執行時被呼叫。"""
        self.settings = cfg
        self.monitor.set_fill(gui_settings.active_arms(cfg), not cfg['bypass']['gripper'])
        self._can_map = None
        for step in self.steps:
            step.state = PENDING
            step.message = ''
        self.step_by_key['can_up'].detail = self._can_detail()
        try:
            self.step_widgets['can_up']['detail'].config(
                text=self.step_by_key['can_up'].detail)
        except Exception:
            pass
        items = gui_settings.bypass_items(cfg)
        diff = gui_settings.diff_from_defaults(cfg)
        self.log('設定已套用。bypass：' + ('、'.join(items) if items else '無')
                 + ('；參數：' + '、'.join(diff) if diff else '；參數：全部預設')
                 + '。第一頁步驟已重設。')
        if self.record_page is not None:
            self.log('⚠ 錄製頁已經載入過，相機 bypass 要重開 GUI 才會生效')

    # ==================================================================
    # 版面
    # ==================================================================

    def _build(self):
        self._build_topbar()
        self.nb = ttk.Notebook(self.root)
        self.nb.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.page1 = ttk.Frame(self.nb, padding=10)
        self.nb.add(self.page1, text='  ① 硬體連接  ')
        self._build_page1(self.page1)

        self.page2 = ttk.Frame(self.nb, padding=10)
        self.nb.add(self.page2, text='  ② 錄製  ', state='disabled')
        self._build_page2_placeholder(self.page2)

        # 第三頁以後一開始就建好。不要在切換分頁時才建，
        # 那會踩到 <<NotebookTabChanged>> 的 segfault（見 _on_tab_changed）。
        self.page_cam = ttk.Frame(self.nb, padding=10)
        self.nb.add(self.page_cam, text='  ③ 相機  ')
        from camera_page import CameraPage, ZoomOverlay
        self.camera_page = CameraPage(self.page_cam, self)

        self.page3 = ttk.Frame(self.nb, padding=10)      # 設定頁（要密碼）
        self.nb.add(self.page3, text='  ④ 設定 / 硬體  ')
        from settings_page import SettingsPage
        self.settings_page = SettingsPage(self.page3, self)

        self.page_bug = ttk.Frame(self.nb, padding=10)
        self.nb.add(self.page_bug, text='  ⑤ 回報問題  ')
        from bug_page import BugPage
        self.bug_page = BugPage(self.page_bug, self)

        # 點相機畫面放大：蓋住分頁區，頂部的緊急停止仍然看得到、按得到
        self.zoom = ZoomOverlay(self.root, self.nb, self.camera_hub)

        self.nb.bind('<<NotebookTabChanged>>', self._on_tab_changed)

    # ---- 頂部：狀態燈 + 緊急停止 ----

    def _build_topbar(self):
        bar = tk.Frame(self.root, bg=BG_PANEL, padx=12, pady=8)
        bar.pack(fill=tk.X, padx=8, pady=8)

        self.lamps = {}
        lamp_box = tk.Frame(bar, bg=BG_PANEL)
        lamp_box.pack(side=tk.LEFT)
        for key, label in (('leader', 'LEADER'), ('arm', '手臂'),
                           ('gripper', '夾爪'), ('state', '狀態'),
                           ('loop', '控制迴圈')):
            cell = tk.Frame(lamp_box, bg=BG_PANEL, padx=10)
            cell.pack(side=tk.LEFT)
            tk.Label(cell, text=label, bg=BG_PANEL, fg=FG_DIM,
                     font=F(9)).pack()
            lbl = tk.Label(cell, text='—', bg=BG_PANEL, fg=FG_DIM,
                           font=F(15, 'bold'), width=9)
            lbl.pack()
            self.lamps[key] = lbl

        temp_box = tk.Frame(bar, bg=BG_PANEL, padx=14)
        temp_box.pack(side=tk.LEFT)
        tk.Label(temp_box, text='最高溫度', bg=BG_PANEL, fg=FG_DIM,
                 font=F(9)).pack()
        self.temp_lbl = tk.Label(temp_box, text='—', bg=BG_PANEL, fg=FG_DIM,
                                 font=F(15, 'bold'), width=16)
        self.temp_lbl.pack()

        self.estop_btn = tk.Button(
            bar, text='🛑  緊急停止  (ESC)', font=F(16, 'bold'),
            bg=BAD, fg='white', activebackground='#c62828', activeforeground='white',
            relief=tk.RAISED, bd=4, height=2, width=20,
            command=self.on_estop, takefocus=0)
        self.estop_btn.pack(side=tk.RIGHT)

        self.release_btn = tk.Button(
            bar, text='解除（按兩次）', font=F(11, 'bold'),
            bg='#424242', fg=FG_DIM, state=tk.DISABLED, height=2, width=15,
            command=self.on_release, takefocus=0)
        self.release_btn.pack(side=tk.RIGHT, padx=(0, 10))

        zoom = tk.Frame(bar, bg=BG_PANEL)
        zoom.pack(side=tk.RIGHT, padx=(0, 12))
        tk.Label(zoom, text='顯示大小', bg=BG_PANEL, fg=FG_DIM, font=F(9)).pack()
        zrow = tk.Frame(zoom, bg=BG_PANEL)
        zrow.pack()
        for text, factor in (('A−', 1 / 1.1), ('自動', None), ('A＋', 1.1)):
            tk.Button(zrow, text=text, font=F(10, 'bold'), bg='#3a3a3a', fg=FG,
                      takefocus=0, padx=4,
                      command=lambda f=factor: ui_scale.zoom(f)).pack(side=tk.LEFT, padx=1)

        # bypass / 參數已修改的警示列：平時隱藏，有就一直顯示在最上面
        self.bypass_bar = tk.Label(self.root, text='', bg='#8a5a00', fg='white',
                                   font=F(11, 'bold'), anchor=tk.W,
                                   padx=12, pady=4)
        self._bypass_text = None

    # ---- 第一頁 ----

    def _build_page1(self, parent):
        # 左右可拖拉的分隔；左邊內容太長時可捲動，底部按鈕固定不被捲走
        pane = tk.PanedWindow(parent, orient=tk.HORIZONTAL, bg=BG, sashwidth=8,
                              sashrelief=tk.FLAT, bd=0, opaqueresize=False)
        pane.pack(fill=tk.BOTH, expand=True)
        leftwrap = tk.Frame(pane, bg=BG)
        right = ttk.LabelFrame(pane, text='節點輸出', padding=4)
        pane.add(leftwrap, minsize=420, stretch='always')
        pane.add(right, minsize=240, stretch='always')
        self.page1_pane = pane
        self.root.after(200, self._init_sash)

        bottom = tk.Frame(leftwrap, bg=BG)
        bottom.pack(side=tk.BOTTOM, fill=tk.X, pady=(8, 0))
        self.page1_scroll = ui_scale.ScrollFrame(leftwrap, bg=BG)
        self.page1_scroll.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        left = self.page1_scroll.inner

        ui_scale.auto_wrap(tk.Label(
            left, text='依序完成每個步驟。前一步未完成或出現異常時，下一步不會解鎖。',
            bg=BG, fg=FG_DIM, font=F(10), anchor=tk.W, justify=tk.LEFT)).pack(
            fill=tk.X, pady=(0, 8))

        self.step_widgets = {}
        for step in self.steps:
            self.step_widgets[step.key] = self._build_step_row(left, step)
            if step.key == 'zero':
                # 設零點按鈕緊貼在步驟② 下面，不再放在左下角
                self._build_zero_action(left)

        # 零位確認的細節表
        self.zero_frame = ttk.LabelFrame(left, text='leader 各關節角度', padding=6)
        self.zero_frame.pack(fill=tk.X, pady=(10, 0))
        self._build_zero_table(self.zero_frame)

        self.stop_all_btn = tk.Button(
            bottom, text='全部停止並斷開', font=F(11),
            bg='#5a5a5a', fg=FG, height=2, width=16,
            command=self.on_stop_all, takefocus=0)
        self.stop_all_btn.pack(side=tk.LEFT)

        # 斷電復電後才會出現：手臂目前只有阻尼、可徒手移動，
        # 按下去才會致能變硬。平時隱藏，避免誤按。
        self.recover_btn = tk.Button(
            bottom, text='復歸手臂', font=F(12, 'bold'),
            bg=WARN, fg='black', height=2, width=14,
            command=self.on_recover, takefocus=0)

        self.hint_lbl = ui_scale.auto_wrap(tk.Label(
            bottom, text='', bg=BG, fg=FG_DIM, font=F(10), anchor=tk.W, justify=tk.LEFT))
        self.hint_lbl.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(12, 0))

        # 右側 log
        self.log_text = tk.Text(right, bg='#141414', fg='#c8c8c8', font=MONO_SM,
                                wrap=tk.NONE, relief=tk.FLAT, height=10, width=30)
        sb = ttk.Scrollbar(right, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=sb.set, state=tk.DISABLED)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.log_text.pack(fill=tk.BOTH, expand=True)

    def _init_sash(self):
        """左邊約佔 58%。"""
        try:
            w = self.page1_pane.winfo_width()
            if w > 100:
                self.page1_pane.sash_place(0, int(w * 0.58), 0)
        except Exception:
            pass

    def _build_step_row(self, parent, step):
        box = tk.Frame(parent, bg=BG_PANEL, padx=10, pady=8)
        box.pack(fill=tk.X, pady=3)

        mark = tk.Label(box, text=STEP_MARKS[PENDING], bg=BG_PANEL, fg=FG_DIM,
                        font=F(18), width=2)
        mark.pack(side=tk.LEFT)

        mid = tk.Frame(box, bg=BG_PANEL)
        mid.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(8, 8))
        title = tk.Label(mid, text=step.title, bg=BG_PANEL, fg=FG,
                         font=F(12, 'bold'), anchor=tk.W)
        title.pack(fill=tk.X)
        detail = ui_scale.auto_wrap(tk.Label(mid, text=step.detail, bg=BG_PANEL, fg=FG_DIM,
                                             font=F(9), anchor=tk.W, justify=tk.LEFT))
        detail.pack(fill=tk.X)
        msg = ui_scale.auto_wrap(tk.Label(mid, text='', bg=BG_PANEL, fg=FG_DIM, font=MONO_SM,
                                          anchor=tk.W, justify=tk.LEFT))
        msg.pack(fill=tk.X, pady=(2, 0))

        btn = tk.Button(box, text=step.button, font=F(11, 'bold'),
                        bg='#3a3a3a', fg=FG_DIM, state=tk.DISABLED,
                        width=12, height=2, takefocus=0,
                        command=lambda k=step.key: self.on_step(k))
        btn.pack(side=tk.RIGHT)

        return {'mark': mark, 'title': title, 'detail': detail, 'msg': msg, 'btn': btn}

    def _build_zero_table(self, parent):
        header = tk.Frame(parent, bg=BG)
        header.pack(fill=tk.X)
        for text in ('關節', 'L 角度', '判定', '關節', 'R 角度', '判定'):
            tk.Label(header, text=text, bg=BG, fg=FG_DIM, font=MONO_SM,
                     width=10, anchor=tk.CENTER).pack(side=tk.LEFT)

        # leader 馬達 ID：左 1,3,5,...,15  右 2,4,6,...,16
        self.zero_cells = {}
        for row_i in range(8):
            lid, rid = 1 + row_i * 2, 2 + row_i * 2
            row = tk.Frame(parent, bg=BG_ROW if row_i % 2 else BG)
            row.pack(fill=tk.X, pady=1)
            cells = []
            for mid in (lid, rid):
                name = f'J{row_i + 1}' if row_i < 7 else '夾爪'
                tk.Label(row, text=f'{name}(#{mid})', bg=row['bg'], fg=FG_DIM,
                         font=MONO_SM, width=10, anchor=tk.CENTER).pack(side=tk.LEFT)
                ang = tk.Label(row, text='---', bg=row['bg'], fg=FG,
                               font=MONO, width=10, anchor=tk.CENTER)
                ang.pack(side=tk.LEFT)
                ok = tk.Label(row, text='—', bg=row['bg'], fg=FG_DIM,
                              font=MONO, width=10, anchor=tk.CENTER)
                ok.pack(side=tk.LEFT)
                cells.append((mid, ang, ok))
            for mid, ang, ok in cells:
                self.zero_cells[mid] = (ang, ok)

    def _build_zero_action(self, parent):
        # ★ 「設為零點」：緊貼步驟② 下方。leader 連上、但零位還沒通過時會閃爍。
        #   仍然要按兩次才會執行。
        act = tk.Frame(parent, bg='#3a2a00', padx=8, pady=6,
                       highlightthickness=2, highlightbackground=WARN)
        act.pack(fill=tk.X, pady=(0, 6), padx=(28, 0))
        self.zero_act = act
        self.set_zero_btn = tk.Button(
            act, text='⚠  把目前姿態設為零點', font=F(13, 'bold'),
            bg='#5a4a20', fg='#b0a080', state=tk.DISABLED, takefocus=0,
            width=20, height=2, relief=tk.RAISED, bd=3,
            activebackground='#ffd54f', activeforeground='black',
            command=self.on_set_zero)
        self.set_zero_btn.pack(side=tk.LEFT)
        self.zero_hint = ui_scale.auto_wrap(tk.Label(
            act,
            text='只有在 leader 確實擺在收合姿態時才按 —— 這會把當前角度定義為 0。'
                 '要按兩次才會執行。',
            bg='#3a2a00', fg=WARN, font=F(10, 'bold'),
            anchor=tk.W, justify=tk.LEFT))
        self.zero_hint.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(12, 0))
        self._zero_prev_state = None

    def _build_page2_placeholder(self, parent):
        self.page2_holder = parent
        self.page2_msg = tk.Label(
            parent, text='完成第一頁的全部五個步驟後，此頁會自動解鎖。',
            bg=BG, fg=FG_DIM, font=F(13))
        self.page2_msg.pack(expand=True)

    # ==================================================================
    # 步驟動作
    # ==================================================================

    def on_step(self, key):
        step = self.step_by_key[key]
        if step.state == RUNNING:
            return
        step.state = RUNNING
        step.message = '執行中...'
        threading.Thread(target=self._run_step, args=(key,), daemon=True).start()

    def _run_step(self, key):
        try:
            handler = getattr(self, f'_step_{key}')
            ok, msg = handler()
        except Exception as e:
            ok, msg = False, f'例外：{e}'
        step = self.step_by_key[key]
        step.state = DONE if ok else FAILED
        step.message = msg
        self.log_queue.put(('✓' if ok else '✗') + f' {step.title}：{msg}')

    # ---- ① 連接 leader ----

    def _step_leader(self):
        if self.demo:
            time.sleep(1.0)
            self.monitor.demo_set('leader', True)
            n = len(gui_settings.leader_ids(self.settings))
            return True, f'模擬：{n} 顆馬達已連線'

        # 重試時舊的 leader_publisher 可能還在跑（例如上次只掃到 14/16 顆、或逾時），
        # 先關掉再重開。v3 以前少了這一步，重試會一直回「已經在執行」。
        if self.supervisor.is_alive('leader'):
            # 先讓 leader 停止發布，bridge 收不到新指令會原地保持，
            # 之後要重新跑步驟⑤ 對位才會再跟隨
            self.monitor.set_leader_enabled(False)
            for key in ('zero', 'engage'):
                self.step_by_key[key].state = PENDING
                self.step_by_key[key].message = ''
            self.log_queue.put('重試：先關閉目前的 leader_publisher')
            if not self.supervisor.stop('leader'):
                return False, '舊的 leader_publisher 關不掉（看右側輸出），請按「全部停止並斷開」'
            time.sleep(0.5)   # 讓序列埠真的釋放

        ok, msg = self.supervisor.start(
            'leader', 'leader_publisher',
            [sys.executable, _script('leader_publisher.py'), '--headless'])
        if not ok:
            return False, msg

        # 等它掃完並開始發 /leader_status
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if not self.supervisor.is_alive('leader'):
                return False, 'leader_publisher 已結束（看右側輸出找原因）'
            snap = self._snap()
            ld = snap['leader']
            if ld['online'] and ld['motor_count'] >= ld['expected']:
                note = '' if ld['expected'] == 16 else '（單臂，只檢查這一側）'
                return True, f'{ld["motor_count"]}/{ld["expected"]} 顆馬達已連線{note}'
            time.sleep(0.2)

        snap = self._snap()
        ld = snap['leader']
        got = ld['motor_count']
        if got == 0:
            return False, ('掃不到任何馬達 —— 檢查 /dev/u2d2_leader 是否存在'
                           '（跑 setup_u2d2_udev.py）、leader 電源是否開啟')
        missing = [m for m in ld['active_ids'] if not ld['found'].get(m)]
        return False, f'只掃到 {got}/{ld["expected"]} 顆，缺少 ID {missing}'

    # ---- ② 零位確認 ----

    def _step_zero(self):
        if self.demo:
            time.sleep(0.5)
            ld = self._snap()['leader']
            return (True, f'{len(ld["active_ids"])} 顆都在容差內') if ld['zero_ok'] \
                else (False, '有關節超出容差（demo 開場故意讓 #3、#8 偏離）')

        snap = self._snap()
        ld = snap['leader']
        if not ld['online']:
            return False, 'leader 沒有在發布 /leader_status'
        ids = ld['active_ids']

        tol = snap['zero_tolerance_deg']

        # ★ 先擋「讀不到」。leader 讀取失敗時角度一律填 0.0，如果這裡把讀不到的
        #   馬達略過，斷電的 leader 會呈現「16 顆全部剛好在 0°」而直接放行 ——
        #   畫面顯示完美對齊，實際上是完全沒有資料。這種假陽性比超出容差危險得多。
        unreadable = [m for m in ids if not ld['found'].get(m)]
        if unreadable:
            return False, (f'讀不到 {len(unreadable)} 顆馬達（ID {unreadable[:8]}）。\n'
                           f'角度欄位的 0.0° 是讀取失敗的填充值，不是真的在零位。\n'
                           f'檢查 leader 電源是否已送上（總電源 E-STOP 是否還按著）、'
                           f'U2D2 是否鬆脫。')

        bad = [(mid, deg) for mid, deg in sorted(ld['angles_deg'].items())
               if mid in ids and abs(deg) > tol]
        if not bad:
            return True, f'全部 {len(ids)} 顆都在 ±{tol:.0f}° 內'

        detail = '  '.join(f'#{m}:{d:+.1f}°' for m, d in bad[:6]) + \
            (f'  …等 {len(bad)} 顆' if len(bad) > 6 else '')
        return False, (f'{len(bad)} 顆超出 ±{tol:.0f}°：{detail}\n'
                       f'把 leader 擺回收合姿態再按一次；'
                       f'若收合姿態本來就不是 0，請按「把目前姿態設為零點」。')

    # ---- ③ CAN 啟動 ----

    def _step_can_up(self):
        if self.demo:
            time.sleep(0.8)
            cmap, _ = resolve_can_map(gui_settings.active_arms(self.settings))
            self._can_map = cmap
            return True, '模擬：' + ' / '.join(cmap.values()) + ' 已帶起'

        # 每次執行都重新解析：中途插拔或剛跑完 identify_hardware --assign 都能跟上
        arms = gui_settings.active_arms(self.settings)
        cmap, src = resolve_can_map(arms)
        if len(arms) == 2 and cmap['left'] == cmap['right']:
            return False, f'左右解析到同一個介面 {cmap["left"]}，對應表有誤（{src}）'
        self.log_queue.put('CAN：' + '  '.join(
            f'{"左" if a == "left" else "右"}={cmap[a]}' for a in arms) + f'（{src}）')
        results = []
        all_ok = True
        for side in arms:
            ok, msg = bring_up_can(cmap[side], log=self.log_queue.put)
            results.append(msg)
            all_ok = all_ok and ok
        self._can_map = cmap if all_ok else None
        return all_ok, '；'.join(results)

    # ---- ④ CAN 連接 ----

    def _step_can_conn(self):
        use_gripper = not self.settings['bypass']['gripper']
        if self.demo:
            time.sleep(1.5)
            self.monitor.demo_set('arm', True)
            self.monitor.demo_set('gripper', use_gripper)
            snap = self._snap()
            return True, (f'模擬：{snap["arm"]["expected"]} 顆手臂馬達已就緒，'
                          + ('夾爪已就緒' if use_gripper else '夾爪 bypass'))

        # 重跑這一步時先關掉舊的節點再起新的。
        # ⚠ 這會讓手臂在 bridge 收尾後失去支撐，所以只有在手臂已經放回原點、
        #   或已被實體 E-STOP 斷電的情況下才該做 —— 也就是排除問題的流程裡。
        restarting = self.supervisor.is_alive('bridge') or \
            self.supervisor.is_alive('gripper')
        if restarting:
            self.log_queue.put('重新連接：先關閉既有的 bridge / gripper_node...')
            self.monitor.set_leader_enabled(False)
            time.sleep(0.3)
            self.supervisor.stop('gripper')
            self.supervisor.stop('bridge')

        # 參數用環境變數帶進去（第三頁的設定）；CAN 介面用步驟③ 實際帶起的那組
        env = gui_settings.to_env(self.settings, 'bridge')
        cmap = self._can_map or resolve_can_map(gui_settings.active_arms(self.settings))[0]
        if 'left' in cmap:
            env['OPENARM_CAN_LEFT'] = cmap['left']
        if 'right' in cmap:
            env['OPENARM_CAN_RIGHT'] = cmap['right']
        ok, msg = self.supervisor.start(
            'bridge', 'bridge', [sys.executable, _script('bridge.py')], extra_env=env)
        if not ok:
            return False, msg
        if use_gripper:
            ok, msg = self.supervisor.start(
                'gripper', 'gripper_node', [sys.executable, _script('gripper_node.py')],
                extra_env=gui_settings.to_env(self.settings, 'gripper'))
            if not ok:
                return False, msg
        else:
            self.log_queue.put('夾爪 bypass：不啟動 gripper_node')

        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            if not self.supervisor.is_alive('bridge'):
                return False, 'bridge 已結束（看右側輸出找原因）'
            snap = self._snap()
            arm, grip = snap['arm'], snap['gripper']
            if arm['online'] and arm['init_done'] and arm['all_driving'] \
                    and arm['count'] >= arm['expected'] and grip['ready']:
                g = '夾爪 bypass' if not use_gripper else (
                    '夾爪就緒' if len(grip['required']) == 1 else '夾爪雙側就緒')
                return True, (f'手臂 {arm["count"]}/{arm["expected"]} 顆致能，'
                              f'{g}，bridge 狀態 {arm["state"]}')
            time.sleep(0.25)

        snap = self._snap()
        arm, grip = snap['arm'], snap['gripper']
        if not arm['online']:
            return False, 'bridge 沒有發布 /follower_arm_diag（CAN 是不是沒通？）'
        if not arm['all_driving']:
            dead = [f'{s}J{j}' for (s, j), d in sorted(arm['joints'].items())
                    if not d['driving']]
            return False, f'這些馬達未致能：{" ".join(dead) or "（未知）"}'
        if not grip['ready']:
            off = [s for s in grip['required']
                   if not (grip['sides'].get(s) or {}).get('online')]
            return False, f'夾爪未就緒：{off}（檢查 /dev/u2d2_gripper）'
        return False, '逾時，狀態不完整'

    # ---- ⑤ 啟動遙操作 ----

    def _step_engage(self):
        if self.demo:
            self.monitor.demo_set('engaged', True)
            return True, '模擬：已接合'

        if self.monitor.snapshot()['estop']:
            return False, '緊急停止生效中，請先解除'

        self.monitor.set_leader_enabled(True)

        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            if not self.supervisor.is_alive('bridge'):
                return False, 'bridge 已結束'
            snap = self.monitor.snapshot()
            if snap['estop']:
                return False, '過程中觸發了緊急停止'
            if snap['arm']['state'] == 'ENGAGED':
                return True, '已接合，follower 正在跟隨 leader'
            time.sleep(0.25)

        return False, ('60 秒內沒有完成對位。bridge 要求 leader 與 follower 的'
                       '姿態接近才會接合，請看 bridge 輸出的逐關節差值提示。')

    # ---- 其他動作 ----

    def on_set_zero(self):
        if not self._confirm('setzero', self.set_zero_btn, '再按一次確認設零點'):
            return
        if self.demo:
            self.monitor.demo_zero_reset()
        else:
            self.monitor.request_leader_zero()
        self.log_queue.put('已要求 leader 把當前姿態設為零點')

    def on_recover(self):
        if not self._confirm('recover', self.recover_btn,
                             '確認手已離開？再按一次'):
            return
        if self.demo:
            self.monitor.demo_set('recovered', True)
        else:
            self.monitor.request_arm_recover()
        self.log_queue.put('已送出復歸指令 —— 手臂即將致能並鎖在當前姿態')

    def on_estop(self):
        snap = self.monitor.snapshot()
        if snap['estop']:
            return
        self.monitor.set_estop(True)
        self.monitor.set_leader_enabled(False)   # 手臂+夾爪凍結，leader 同時停止發布
        self.step_by_key['engage'].state = FAILED
        self.step_by_key['engage'].message = '緊急停止 —— 解除後需重新啟動遙操作'
        if self.record_page is not None:
            self.record_page.on_estop()
        self._pending.clear()
        self.log_queue.put('🛑 緊急停止：手臂鎖在原地、夾爪凍結、leader 停止發布')

    def on_release(self):
        if not self.monitor.snapshot()['estop']:
            return
        if not self._confirm('release', self.release_btn, '再按一次確認解除'):
            return
        self.monitor.set_estop(False)
        self.log_queue.put('緊急停止已解除。手臂仍在 HOLD，'
                           '需重新執行步驟⑤ 才會恢復跟隨。')

    def on_stop_all(self):
        if not self._confirm('stopall', self.stop_all_btn, '再按一次確認全部停止'):
            return
        self.log_queue.put('關閉中：先停 leader，再停夾爪，最後才停 bridge...')
        threading.Thread(target=self._stop_all_worker, daemon=True).start()

    def _stop_all_worker(self):
        try:
            self.monitor.set_leader_enabled(False)
            time.sleep(0.3)
        except Exception:
            pass
        self.supervisor.stop_all()
        for step in self.steps:
            step.state = PENDING
            step.message = ''
        self.log_queue.put('全部節點已停止。')

    def _confirm(self, key, widget, prompt):
        """二段確認。第一次按改文字，3 秒內再按才真的執行。"""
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
                widget = {'release': self.release_btn,
                          'stopall': self.stop_all_btn,
                          'setzero': self.set_zero_btn,
                          'recover': self.recover_btn}.get(key)
                text = self._pending.pop(key + '_text', None)
                self._pending.pop(key, None)
                if widget is not None and text:
                    widget.config(text=text)

    # ==================================================================
    # 更新
    # ==================================================================

    def _tick(self):
        if not self._alive:
            return
        try:
            # 心跳從這裡送 —— 這是 tkinter 主執行緒，送得出去就代表畫面還活著。
            # 放在 ROS timer 上的話，tkinter 凍住而 executor 還在跑時會送出
            # 假的「一切正常」。
            if not self.demo:
                self.monitor.beat()
            self._drain_log()
            self._expire_confirms()
            snap = self._snap()
        except Exception as e:
            self._render_error('snapshot', e)
            self.root.after(UPDATE_MS, self._tick)
            return

        # ★ 每個面板獨立包 try。
        #   原本是整段共用一個 try：任何一個面板丟例外，後面的面板就全部
        #   停止更新，而且畫面凍結在最後一次成功的狀態 —— 看起來像「有資料
        #   但不會動」，比直接報錯還難查。實際踩到的症狀是：steps 缺一個欄位
        #   → 零位表永遠是 '---'、錄製頁永遠不解鎖，兩個看似無關的問題。
        for name, fn in (
            ('regressions', lambda: self._check_regressions(snap)),
            ('lamps', lambda: self._update_lamps(snap)),
            ('steps', lambda: self._update_steps(snap)),
            ('zero_table', lambda: self._update_zero_table(snap)),
            ('page2_gate', lambda: self._update_page2_gate(snap)),
            ('bypass_bar', lambda: self._update_bypass_bar(snap)),
            ('record_page', lambda: self.record_page and self.record_page.update(snap)),
            ('settings_page', lambda: self._tab_is(self.page3) and
             self.settings_page.update(snap)),
            ('camera_page', lambda: self._tab_is(self.page_cam) and self.camera_page.update()),
            ('bug_page', lambda: self._tab_is(self.page_bug) and self.bug_page.update()),
            ('zoom', lambda: self.zoom.shown and self.zoom.update()),
        ):
            try:
                fn()
            except Exception as e:
                self._render_error(name, e)

        self.root.after(UPDATE_MS, self._tick)

    def _render_error(self, where, exc):
        key = f'{where}:{exc}'
        seen = self._render_errors.get(key, 0) + 1
        self._render_errors[key] = seen
        if seen in (1, 10) or seen % 200 == 0:
            import traceback
            print(f'[GUI] {where} 渲染失敗 x{seen}: {type(exc).__name__}: {exc}')
            if seen == 1:
                traceback.print_exc()

    def _drain_log(self):
        lines = []
        while True:
            try:
                lines.append(str(self.log_queue.get_nowait()))
            except queue.Empty:
                break
        if not lines:
            return
        stamp = time.strftime('%H:%M:%S')
        self.log_history.extend(f'{stamp} {ln}' for ln in lines)
        self.log_text.config(state=tk.NORMAL)
        for line in lines:
            self.log_text.insert(tk.END, line + '\n')
        # 只留最後 500 行，長時間跑不會吃光記憶體
        count = int(self.log_text.index('end-1c').split('.')[0])
        if count > 500:
            self.log_text.delete('1.0', f'{count - 500}.0')
        self.log_text.see(tk.END)
        self.log_text.config(state=tk.DISABLED)

    def _check_regressions(self, snap):
        """已完成的步驟若條件消失，退回 FAILED 並連帶鎖住後面的步驟。

        這是「不能按下一步」的另一半：不只是還沒完成不能按，是**做完之後壞掉了
        也要立刻反映**。leader 掉線、馬達失能、bridge 死掉，都不該讓你還停在
        「一切正常」的畫面上。
        """
        checks = [
            ('leader', snap['leader']['online'] and
             snap['leader']['motor_count'] >= snap['leader']['expected'],
             'leader 失聯或馬達數不足'),
            ('can_conn', snap['arm']['online'] and snap['arm']['all_driving'] and
             snap['gripper']['ready'],
             '手臂或夾爪異常'),
            ('engage', snap['arm']['state'] == 'ENGAGED' and not snap['estop'],
             '已脫離跟隨狀態'),
        ]
        if self.demo:
            return
        broke = False
        for key, ok, why in checks:
            step = self.step_by_key[key]
            if step.state == DONE and not ok:
                step.state = FAILED
                step.message = why
                self.log_queue.put(f'⚠ {step.title} 條件不再成立：{why}')
                broke = True
            if broke:
                # 後面的步驟一律退回未完成
                idx = self.steps.index(step)
                for later in self.steps[idx + 1:]:
                    if later.state == DONE:
                        later.state = PENDING
                        later.message = ''

    def _update_lamps(self, snap):
        ld, arm, grip = snap['leader'], snap['arm'], snap['gripper']

        if not ld['online']:
            self.lamps['leader'].config(text='離線', fg=FG_DIM)
        elif ld['motor_count'] < ld['expected']:
            self.lamps['leader'].config(text=f'{ld["motor_count"]}/{ld["expected"]}', fg=WARN)
        else:
            self.lamps['leader'].config(
                text='發布中' if ld['publishing'] else '待命', fg=OK)

        if not arm['online']:
            self.lamps['arm'].config(text='離線', fg=FG_DIM)
        elif arm['all_driving']:
            self.lamps['arm'].config(text=f'{arm["count"]}/{arm["expected"]}', fg=OK)
        else:
            bad = arm['expected'] - sum(1 for j in arm['joints'].values() if j['driving'])
            self.lamps['arm'].config(text=f'{bad} 顆異常', fg=BAD)

        if not grip.get('required', True):
            self.lamps['gripper'].config(text='BYPASS', fg=WARN)
        elif not grip['online']:
            self.lamps['gripper'].config(text='離線', fg=FG_DIM)
        elif grip['ready']:
            self.lamps['gripper'].config(text='就緒', fg=OK)
        else:
            self.lamps['gripper'].config(text='異常', fg=BAD)

        if snap['estop']:
            self.lamps['state'].config(text='ESTOP', fg=BAD)
        else:
            colors = {'ENGAGED': OK, 'HOLD': INFO, 'INIT': WARN, 'ESTOP': BAD}
            st = arm['state'] if arm['online'] else '—'
            self.lamps['state'].config(text=st, fg=colors.get(st, FG_DIM))

        # 控制迴圈實測頻率 —— 這是「手臂會不會遲緩」的直接指標。
        # 明顯低於目標頻率、或 overrun 比例上升，就是被別的負載排擠了。
        loop = arm.get('loop') or {}
        hz, target = loop.get('hz'), loop.get('target_hz')
        if not arm['online'] or not hz or not target:
            self.lamps['loop'].config(text='—', fg=FG_DIM)
        else:
            over = loop.get('overrun_pct') or 0.0
            ratio = hz / target if target else 0.0
            if ratio < 0.85 or over > 5.0:
                color = BAD
            elif ratio < 0.95 or over > 1.0:
                color = WARN
            else:
                color = OK
            self.lamps['loop'].config(text=f'{hz:.0f}/{target:.0f}Hz', fg=color)

        temps = [t for t in (arm['max_temp'], grip['max_temp']) if t]
        if not temps:
            self.temp_lbl.config(text='—', fg=FG_DIM)
        else:
            t = max(temps)
            a = f'臂{int(arm["max_temp"])}°' if arm['max_temp'] else '臂—'
            g = f'爪{int(grip["max_temp"])}°' if grip['max_temp'] else '爪—'
            self.temp_lbl.config(
                text=f'{a} / {g}',
                fg=BAD if t >= 85 else (WARN if t >= 70 else OK))

        # ★ 緊急停止按鈕顯示的是「回讀確認」，不是「我按了」。
        #   送出後若沒有任何節點回報收到，必須讓人看見 —— 這種時候
        #   顯示一個安心的「已停止」是最糟的做法。
        if snap.get('estop'):
            if snap.get('estop_confirmed'):
                self.estop_btn.config(text='🛑  已停止（已確認）', bg='#7f1010',
                                      state=tk.DISABLED)
            else:
                unconfirmed = [k for k, v in snap.get('estop_confirms', {}).items()
                               if v is False]
                offline = [k for k, v in snap.get('estop_confirms', {}).items()
                           if v is None]
                who = '、'.join(unconfirmed) or '、'.join(offline) or '全部'
                self.estop_btn.config(
                    text=f'⚠ 未確認：{who}', bg='#8a5a00', state=tk.NORMAL)
            self.release_btn.config(state=tk.NORMAL, bg=WARN, fg='black')
        else:
            self.estop_btn.config(text='🛑  緊急停止  (ESC)', bg=BAD, state=tk.NORMAL)
            self.release_btn.config(state=tk.DISABLED, bg='#424242', fg=FG_DIM)

        # 復歸按鈕：只在 bridge 回報需要復歸時出現
        needs = snap.get('arm', {}).get('needs_recovery') or \
            (self.demo and snap.get('arm', {}).get('state') == 'RECOVER')
        if needs and not self.recover_btn.winfo_ismapped():
            self.recover_btn.pack(side=tk.LEFT, padx=(10, 0))
        elif not needs and self.recover_btn.winfo_ismapped():
            self.recover_btn.pack_forget()

    def _update_steps(self, snap):
        prev_done = True
        for step in self.steps:
            w = self.step_widgets[step.key]
            w['mark'].config(text=STEP_MARKS[step.state], fg=STEP_COLORS[step.state])
            w['title'].config(fg=FG if prev_done else '#5a5a5a')
            w['msg'].config(text=step.message,
                            fg=BAD if step.state == FAILED else
                               (OK if step.state == DONE else FG_DIM))

            can_press = prev_done and step.state != RUNNING and not snap['estop']
            if step.state == RUNNING:
                w['btn'].config(text='執行中...', state=tk.DISABLED,
                                bg='#3a3a3a', fg=WARN)
            elif can_press:
                retry = step.state in (DONE, FAILED)
                w['btn'].config(text='重試' if step.state == FAILED else
                                     ('重新執行' if retry else step.button),
                                state=tk.NORMAL, bg=INFO if not retry else '#5a5a5a',
                                fg='white' if not retry else FG)
            else:
                w['btn'].config(text=step.button, state=tk.DISABLED,
                                bg='#2f2f2f', fg='#5a5a5a')

            prev_done = prev_done and step.state == DONE

        self._update_zero_button(snap)

        nxt = next((s for s in self.steps if s.state != DONE), None)
        arm = snap.get('arm', {})
        if arm.get('needs_recovery'):
            self.hint_lbl.config(
                text='⚡ 偵測到斷電後送電。手臂目前只有阻尼、可以徒手移動，'
                     '不會自動變硬。確認所有人的手都離開手臂後，'
                     '按「復歸手臂」讓它致能並鎖在當前姿態。', fg=WARN)
        elif snap['estop']:
            self.hint_lbl.config(text='緊急停止生效中，所有步驟已鎖住。'
                                      '排除問題後按「解除」，再重新執行步驟⑤。', fg=BAD)
        elif arm.get('mismatched'):
            detail = '  '.join(f'{s}J{j}:{d:+.0f}°'
                               for s, j, d in arm['mismatched'][:6])
            self.hint_lbl.config(
                text=f'等待對位（容差 ±{arm.get("match_tol_deg", 15):.0f}°）—— '
                     f'把 leader 往這些方向移動：{detail}', fg=WARN)
        elif nxt is None:
            self.hint_lbl.config(text='全部就緒 —— 可以切到「② 錄製」頁。', fg=OK)
        else:
            self.hint_lbl.config(text=f'下一步：{nxt.title}', fg=FG_DIM)

    def _update_zero_button(self, snap):
        """leader 已連上、零位還沒通過時閃爍；其餘時候維持醒目的黃色。"""
        usable = self.step_by_key['leader'].state == DONE and not snap['estop']
        zero = self.step_by_key['zero']
        if not usable:
            self.set_zero_btn.config(state=tk.DISABLED, bg='#5a4a20', fg='#b0a080')
            self.zero_act.config(highlightbackground='#5a4a20')
            return
        if 'setzero' in self._pending:
            # 第一次按下後等確認：固定亮黃，不閃，免得看不清提示字
            self.set_zero_btn.config(state=tk.NORMAL, bg='#ffd54f', fg='black')
            self.zero_act.config(highlightbackground=BAD)
            return
        needs = zero.state in (PENDING, FAILED)
        if zero.state == FAILED and self._zero_prev_state != FAILED:
            # 零位沒過：確保設零點按鈕在畫面內
            self.page1_scroll.see(self.zero_act)
        self._zero_prev_state = zero.state
        self._blink_n += 1
        on = (self._blink_n // 3) % 2 == 0 if needs else True    # 約 0.45 秒換一次
        self.set_zero_btn.config(state=tk.NORMAL,
                                 bg=WARN if on else '#7a5a00',
                                 fg='black' if on else 'white')
        self.zero_act.config(highlightbackground=(WARN if on else BAD) if needs else WARN)

    def _update_bypass_bar(self, snap):
        items = snap.get('bypass') or []
        diff = gui_settings.diff_from_defaults(self.settings)
        bits = []
        if items:
            bits.append('BYPASS：' + '、'.join(items))
        if diff:
            bits.append('參數已修改：' + '、'.join(diff))
        text = '⚠ ' + '    '.join(bits) if bits else ''
        if text == self._bypass_text:
            return
        self._bypass_text = text
        if text:
            self.bypass_bar.config(text=text, bg='#8a5a00' if items else '#3a4a6a')
            if not self.bypass_bar.winfo_ismapped():
                self.bypass_bar.pack(fill=tk.X, padx=8, pady=(0, 6), before=self.nb)
        elif self.bypass_bar.winfo_ismapped():
            self.bypass_bar.pack_forget()

    def _update_zero_table(self, snap):
        ld = snap['leader']
        tol = snap['zero_tolerance_deg']
        angles, found = ld['angles_deg'], ld['found']
        active = set(ld.get('active_ids') or range(1, 17))
        for mid, (ang_lbl, ok_lbl) in self.zero_cells.items():
            if mid not in active:
                ang_lbl.config(text='bypass', fg=FG_DIM)
                ok_lbl.config(text='—', fg=FG_DIM)
                continue
            if mid not in angles:
                ang_lbl.config(text='---', fg=FG_DIM)
                ok_lbl.config(text='—', fg=FG_DIM)
                continue
            if not found.get(mid, True):
                ang_lbl.config(text='未偵測', fg=BAD)
                ok_lbl.config(text='✗', fg=BAD)
                continue
            deg = angles[mid]
            good = abs(deg) <= tol
            ang_lbl.config(text=f'{deg:+7.1f}°', fg=FG if good else BAD)
            ok_lbl.config(text='✓' if good else f'>{tol:.0f}°',
                          fg=OK if good else BAD)

    def _update_page2_gate(self, snap):
        # 載入中不要碰 notebook：改 tab state 或 select() 都會再觸發一次
        # <<NotebookTabChanged>>，跟正在進行的建構撞在一起。
        if self._loading_page2:
            return
        ready = all(s.state == DONE for s in self.steps) and not snap['estop']
        try:
            current = self.nb.tab(1, 'state')
            want = 'normal' if ready else 'disabled'
            if current != want:
                self.nb.tab(1, state=want)
            if not ready and self.nb.index(self.nb.select()) == 1:
                self.nb.select(0)
        except Exception:
            pass

    def _on_tab_changed(self, _event):
        """★ 這裡絕對不能直接建 widget。

        <<NotebookTabChanged>> 是 ttk::notebook 切換流程「進行到一半」時發出的
        虛擬事件。在這個時間點 destroy 舊 widget、再建立幾十個新 widget，會在
        notebook 尚未收尾的狀態下重入 geometry manager —— 結果是 segfault，
        而且因為崩在 C 層，Python 的 try/except 完全攔不到。

        所以只登記一個 after_idle，等 Tk 把這輪事件處理完、回到 idle 才動手。
        """
        idx = self._current_tab()
        if self.bug_page is not None and self._tab_is(self.page_bug) and \
                not getattr(self, '_shot_taken', False):
            # 切到回報頁的當下畫面還沒重畫，抓到的是切換前那一頁
            self.bug_page.capture_screenshot()
        self._shot_taken = False
        if self.zoom is not None and self.zoom.shown:
            self.root.after_idle(self.zoom.hide)
        # 離開設定頁就上鎖（一樣排到 idle 才動 widget）
        on_settings = self._tab_is(self.page3)
        if not on_settings and self.settings_page is not None and self.settings_page.unlocked:
            self.root.after_idle(lambda: self.settings_page.lock('離開設定頁，自動上鎖'))
        if on_settings and self.settings_page is not None and not self.settings_page.unlocked:
            self.root.after_idle(self.settings_page.pw_entry.focus_set)
        if self._tab_is(self.page_cam):
            self.root.after_idle(self.camera_page.on_show)
        if idx != 1:
            return
        if self.record_page is not None or self._loading_page2:
            return
        self._loading_page2 = True
        self.root.after_idle(self._load_record_page)

    def _current_tab(self):
        try:
            return self.nb.index(self.nb.select())
        except Exception:
            return -1

    def _tab_is(self, frame):
        try:
            return self._current_tab() == self.nb.index(frame)
        except Exception:
            return False

    def show_zoom(self, key):
        if self.zoom is not None:
            self.zoom.show(key)

    def quick_report(self):
        """F12：先截圖目前畫面，再切到回報頁。"""
        if self.bug_page is None:
            return
        self.bug_page.capture_screenshot()
        self._shot_taken = True
        self.nb.select(self.page_bug)

    def _load_record_page(self):
        try:
            # 用 pack_forget 而不是 destroy：留著這個 label，載入失敗時還能拿它報錯。
            self.page2_msg.pack_forget()
            holder = ttk.Frame(self.page2_holder)
            holder.pack(fill=tk.BOTH, expand=True)
            from record_page import RecordPage
            self.record_page = RecordPage(holder, self.monitor,
                                          task=self.task, demo=self.demo,
                                          log=self.log_queue.put,
                                          on_estop=self.on_estop,
                                          allow_missing_cameras=self.settings['bypass']['cameras'],
                                          bypass=gui_settings.bypass_items(self.settings),
                                          hub=self.camera_hub, on_zoom=self.show_zoom)
            self.log_queue.put('錄製頁已載入')
        except Exception as e:
            import traceback
            traceback.print_exc()
            try:
                self.page2_msg.config(text=f'錄製頁載入失敗：\n{e}', fg=BAD)
                self.page2_msg.pack(expand=True)
            except Exception:
                pass
            self.log_queue.put(f'✗ 錄製頁載入失敗：{e}')
        finally:
            self._loading_page2 = False

    # ==================================================================
    # 收尾
    # ==================================================================

    def _on_close(self):
        now = time.monotonic()
        if now - self._pending.get('close', 0.0) < 4.0:
            self._shutdown()
            return
        self._pending['close'] = now
        running = [k for k, v in self.supervisor.status().items() if v['alive']]
        if running:
            self.hint_lbl.config(
                text=f'⚠ 還有 {len(running)} 個節點在執行（{", ".join(running)}）。'
                     f'關閉會停止它們，手臂將在保持指令結束後失去支撐 —— '
                     f'請先扶好手臂，再按一次關閉確認。', fg=BAD)
        else:
            self._shutdown()

    def _shutdown(self):
        self._alive = False
        try:
            if self.record_page is not None:
                self.record_page.shutdown()
        except Exception:
            pass
        try:
            self.camera_hub.close()
        except Exception:
            pass
        try:
            if not self.demo:
                self.monitor.set_leader_enabled(False)
                time.sleep(0.2)
        except Exception:
            pass
        self.supervisor.stop_all()
        if self.ros is not None:
            self.ros.stop()
        try:
            self.root.destroy()
        except Exception:
            pass

    def run(self):
        self.root.mainloop()


# ==========================================
# 任務登記表
# ==========================================

def resolve_task(explicit):
    """決定錄製任務。

    openarm_data.common 在 OPENARM_TASK 未設定時會直接 SystemExit（刻意的設計，
    避免資料寫錯地方）。但它的錯誤訊息裡就帶著可用任務清單，所以這裡先用一個
    不存在的值去問一次，把清單撈出來給使用者選。
    """
    if explicit:
        os.environ['OPENARM_TASK'] = explicit
        return explicit, None
    if os.environ.get('OPENARM_TASK'):
        return os.environ['OPENARM_TASK'], None

    saved = os.environ.get('OPENARM_TASK')
    os.environ['OPENARM_TASK'] = '__probe__'
    names = []
    try:
        from gui_backend import import_common
        import_common()
    except SystemExit as e:
        for line in str(e).splitlines():
            if '可用任務' in line:
                names = [n.strip() for n in line.split('：', 1)[-1].split(',')]
    except Exception:
        pass
    finally:
        if saved is None:
            os.environ.pop('OPENARM_TASK', None)
        else:
            os.environ['OPENARM_TASK'] = saved
    return None, names


def choose_task_dialog(names):
    """開一個小視窗讓使用者選任務。回傳選定的名稱或 None。"""
    result = {'name': None}
    win = tk.Tk()
    win.title('選擇錄製任務')
    win.configure(bg=BG)
    ui_scale.install(win, fit_screen=False)
    win.geometry('420x260')

    tk.Label(win, text='選擇這次要錄製的任務', bg=BG, fg=FG,
             font=F(13, 'bold')).pack(pady=(16, 4))
    tk.Label(win, text='決定資料寫到哪個資料夾與 repo_id，開始後不能中途更換。',
             bg=BG, fg=FG_DIM, font=F(9),
             wraplength=380).pack(pady=(0, 10))

    var = tk.StringVar(value=names[0] if names else '')
    box = ttk.Combobox(win, textvariable=var, values=names,
                       state='readonly', font=F(12))
    box.pack(pady=6, padx=30, fill=tk.X)

    def confirm():
        result['name'] = var.get()
        win.destroy()

    tk.Button(win, text='確定', font=F(12, 'bold'),
              bg=INFO, fg='white', width=12, height=2,
              command=confirm).pack(pady=14)
    tk.Label(win, text='也可以直接用 --task 或 OPENARM_TASK 指定，跳過這一步。',
             bg=BG, fg=FG_DIM, font=F(8)).pack()

    win.mainloop()
    return result['name']


def main():
    # segfault 是 C 層崩潰，Python 的 try/except 攔不到，預設也只會印一行
    # "Segmentation fault"。faulthandler 會在收到 SIGSEGV 時把當下的 Python
    # 堆疊倒出來，直接指出是哪一行 Tk 呼叫炸的 —— 除 GUI 的 bug 非常需要。
    import faulthandler
    faulthandler.enable()

    ap = argparse.ArgumentParser(description='OpenArm 雙臂遙操作主控 GUI')
    ap.add_argument('--task', help='錄製任務名稱（等同 OPENARM_TASK）')
    ap.add_argument('--demo', action='store_true',
                    help='離線模擬，不啟動任何節點、不碰硬體')
    ap.add_argument('--check', action='store_true',
                    help='只檢查相依套件與節點腳本位置，不啟動 GUI')
    args, _ = ap.parse_known_args()

    problems, notes = preflight(demo=args.demo)
    if notes and (args.check or problems):
        print('環境檢查：')
        for n in notes:
            print(f'  {n}')
    if problems:
        print('\n✗ 啟動前檢查沒過：')
        for p in problems:
            print(f'  • {p}')
        sys.exit(1)
    if args.check:
        print('\n✓ 啟動前檢查全部通過')
        return

    task = args.task
    if not args.demo:
        task, names = resolve_task(args.task)
        if task is None:
            if names:
                task = choose_task_dialog(names)
            if not task:
                print('✗ 未指定任務。用 --task <名稱> 或設定 OPENARM_TASK 後重試。')
                sys.exit(1)
            os.environ['OPENARM_TASK'] = task
        print(f'錄製任務：{task}')

    OpenArmGUI(task=task, demo=args.demo).run()


if __name__ == '__main__':
    main()
