#!/usr/bin/env python3
"""
gui_backend.py - openarm_gui 的後端：子程序監管 + 全系統 ROS 監控

這一層刻意不碰 tkinter，也不 import openarm_data.common（後者在 OPENARM_TASK
未設定時會直接 SystemExit）。目的是讓後端可以單獨測試、也可以在還沒選任務時
就先跑起來做硬體連接。

────────────────────────────────────────────────────────────────────────────
Topic 契約
────────────────────────────────────────────────────────────────────────────

GUI 發出：
  /estop            std_msgs/Bool     latched  緊急停止（true=停）
  /leader_enable    std_msgs/Bool     latched  leader 是否發布 /arm_command
  /leader_set_zero  std_msgs/Empty             要求 leader 把當前姿態設為零點
  /gui_heartbeat    std_msgs/Bool     10Hz     GUI 活著的證明

GUI 訂閱：
  /leader_status         sensor_msgs/JointState  16 顆 leader 馬達角度（rad）
  /leader_diag           sensor_msgs/JointState  leader 純量診斷
  /follower_arm_diag     sensor_msgs/JointState  bridge 純量診斷（溫度/狀態碼…）
  /follower_gripper_diag sensor_msgs/JointState  夾爪純量診斷
  /follower_left_state   sensor_msgs/JointState  錄製用 observation
  /follower_right_state  sensor_msgs/JointState
  /follower_gripper_state sensor_msgs/JointState
  /arm_command           sensor_msgs/JointState  錄製用 action（leader 指令）
  /gripper_command       sensor_msgs/JointState

「純量診斷」一律用 JointState 承載：name 是欄位名、position 是數值。這樣不必
新增自訂 msg（不用動 package.xml / CMakeLists），欄位名本身就是文件。

────────────────────────────────────────────────────────────────────────────
心跳與失效
────────────────────────────────────────────────────────────────────────────
GUI 每 0.5 秒送一次 /gui_heartbeat。bridge 若「曾經收過心跳、之後斷了超過
HEARTBEAT_TIMEOUT」，會自動退回 HOLD —— GUI 被 kill、X11 斷線、整台機器卡住
的時候，手臂不會繼續盲目跟著最後一筆指令。

注意這跟 /estop 是兩回事：心跳失聯進 HOLD（可自動恢復），/estop 進 ESTOP
（必須人為解除）。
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
import shutil
import subprocess
import threading
import time

# ROS 相依設成可選：--demo 模式完全不碰 ROS，應該要能在沒裝 rclpy 的筆電上跑。
# 但 ProcessSupervisor、CAN bringup、import_common 這些都不需要 ROS，
# 所以把 ROS 匯入失敗隔離在這裡，其餘功能照常可用。
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                           DurabilityPolicy)
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Empty
    ROS_AVAILABLE = True
except ImportError as _ros_err:
    ROS_AVAILABLE = False
    _ROS_IMPORT_ERROR = _ros_err
    Node = object          # 讓 class 定義不炸；實際使用時才擋

    class _Missing:
        def __init__(self, *a, **k):
            raise RuntimeError(
                f'需要 ROS 2 才能使用這個功能，但 rclpy 匯入失敗：{_ros_err}\n'
                f'請先 source /opt/ros/jazzy/setup.bash')

    QoSProfile = ReliabilityPolicy = HistoryPolicy = DurabilityPolicy = _Missing
    JointState = Bool = Empty = _Missing

# ==========================================
# 常數
# ==========================================

# 解不開 hardware_map.json 時的退路。權威來源是 resolve_can_interfaces()。
CAN_INTERFACES = ('can4', 'can5')
CAN_BITRATE = 1000000


def resolve_can_interfaces():
    """回傳 ((左, 右), 說明)。跟 bridge.py 用同一套對應表，兩邊才不會各認各的。

    ★ 之前 GUI 步驟③ 直接帶起寫死的 can4/can5，bridge 卻會查對應表。
      換到新機器時介面常叫 can0/can1 —— 步驟③ 會因為 can4 不存在而失敗，
      或者更糟：帶起了別的介面，bridge 用的那兩條反而沒被設定。
    """
    try:
        from identify_hardware import resolve_can
        resolved, basis = resolve_can()
        if resolved:
            return ((resolved['left'], resolved['right']),
                    f'對應表（依據 {basis.get("left")}/{basis.get("right")}）')
        return CAN_INTERFACES, '對應表解不開，使用預設編號'
    except Exception as e:
        return CAN_INTERFACES, f'對應表略過（{e}），使用預設編號'

def resolve_can_map(arms=('left', 'right')):
    """回傳 ({'left': 介面, 'right': 介面}, 說明)，只包含 arms 指定的側。

    單臂模式只需要解出一側；解不出的那側退回預設編號（左 can4、右 can5）。
    """
    default = dict(zip(('left', 'right'), CAN_INTERFACES))
    try:
        from identify_hardware import resolve_can
        resolved, basis = resolve_can(partial=True)
        resolved = resolved or {}
    except Exception as e:
        resolved, basis = {}, {}
        note = f'對應表略過（{e}）'
    else:
        note = None
    out, bits = {}, []
    for side in arms:
        if side in resolved:
            out[side] = resolved[side]
            bits.append(f'{"左" if side == "left" else "右"}依 {basis.get(side)}')
        else:
            out[side] = default[side]
            bits.append(f'{"左" if side == "left" else "右"}用預設')
    src = '對應表（' + '、'.join(bits) + '）'
    if note:
        src = note + '，' + src
    return out, src


EXPECTED_LEADER_MOTORS = 16
EXPECTED_ARM_JOINTS = 7          # 每側 J1-J7

HEARTBEAT_PERIOD = 0.5           # 秒
DIAG_STALE_AFTER = 2.0           # 秒，超過視為該來源失聯

# 零位確認容差：leader 每顆馬達與 0° 的最大允許偏差
ZERO_TOLERANCE_DEG = 8.0

# 關閉子程序時，等它自己收尾的時間。bridge 的 shutdown() 會送 1 秒的保持指令，
# 一定要等完 —— 直接 SIGKILL 等於手臂當場落下。
SHUTDOWN_GRACE_S = {'bridge': 6.0, 'gripper': 4.0, 'leader': 3.0}


def import_common():
    """匯入任務設定模組，相容兩種專案佈局。

    你的 repo 可能是：
      (a) 平鋪  —— common.py 就跟其他腳本躺在同一個目錄（目前 openarm_v2 的樣子）
      (b) ROS package —— openarm_data/common.py，需要 colcon build + source

    兩種都試，先試 package 再試平鋪。這樣不管有沒有 build 過都能跑，
    也不用為了跑 GUI 去重組整個 repo 結構。

    ★ common.py 在 OPENARM_TASK 未設定時會 raise SystemExit（它刻意這樣設計，
      避免資料寫到錯的地方）。這裡不攔，讓它往上拋給呼叫端處理。
    """
    import importlib
    errors = []
    try:
        return importlib.import_module('openarm_data.common')
    except ImportError as e:
        errors.append(f'openarm_data.common: {e}')

    # 沒有 source colcon overlay（或根本沒 build）時：直接從原始碼樹找隔壁的
    # openarm_data package。repo 佈局是 src/openarm_teleop/openarm_teleop/本檔 →
    # src/openarm_data/openarm_data/common.py。用 realpath 是因為 --symlink-install
    # 時本檔可能是從 build/ 底下的 symlink 被載入的。
    here = _os.path.realpath(_os.path.dirname(_os.path.abspath(__file__)))
    src_pkg_root = _os.path.normpath(_os.path.join(here, '..', '..', 'openarm_data'))
    if _os.path.isfile(_os.path.join(src_pkg_root, 'openarm_data', 'common.py')):
        if src_pkg_root not in _sys.path:
            _sys.path.append(src_pkg_root)
        try:
            return importlib.import_module('openarm_data.common')
        except ImportError as e:
            errors.append(f'{src_pkg_root}/openarm_data/common.py: {e}')

    # 舊的平鋪佈局（openarm_v2：common.py 跟本檔放在同一個目錄）
    try:
        return importlib.import_module('common')
    except ImportError as e:
        errors.append(f'common: {e}')

    raise ImportError(
        '找不到任務設定模組 common.py。已嘗試：\n  ' + '\n  '.join(errors) +
        '\n請確認 ros2_ws/src/openarm_data 存在，或已 colcon build 並 source 過 workspace。')


def probe_video_encoder(name, size=256):
    """與 common.probe_video_encoder 相同邏輯（common.py 要能獨立給桌機用，所以各留一份）。

    給 openarm_gui --check 用：在還沒選任務、不能 import common 的時候，
    就先告訴你這台機器上哪些影像編碼器真的編得出來。
    """
    if not name or name == 'auto':
        return None
    try:
        import av
        import numpy as np
        from fractions import Fraction
    except Exception:
        return None
    try:
        ctx = av.CodecContext.create(name, 'w')
        ctx.width = size
        ctx.height = size
        ctx.pix_fmt = 'yuv420p'
        ctx.time_base = Fraction(1, 20)
        ctx.framerate = Fraction(20, 1)
        rgb = np.zeros((size, size, 3), dtype=np.uint8)
        for i in range(3):
            frame = av.VideoFrame.from_ndarray(rgb, format='rgb24').reformat(format='yuv420p')
            frame.pts = i
            ctx.encode(frame)
        ctx.encode(None)
        return True
    except Exception:
        return False


def latched_qos(depth=1):
    """給 /estop、/leader_enable 用：晚加入的節點也能立刻拿到最後一筆狀態。

    這對安全很重要 —— bridge 若在緊急停止生效後才重啟，它必須知道現在是停止中，
    而不是傻傻地以為一切正常。
    """
    return QoSProfile(
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
    )


def sensor_qos(depth=1):
    return QoSProfile(
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
    )


# ==========================================
# CAN 介面
# ==========================================

def _sudo_prefix():
    if hasattr(os, 'geteuid') and os.geteuid() == 0:
        return []
    return ['sudo'] if shutil.which('sudo') else []


def can_interface_state(name):
    """回傳 'UP' / 'DOWN' / 'MISSING' / 'UNKNOWN'。"""
    try:
        r = subprocess.run(['ip', 'link', 'show', name],
                           capture_output=True, text=True, timeout=5)
    except FileNotFoundError:
        return 'UNKNOWN'
    except Exception:
        return 'UNKNOWN'
    if r.returncode != 0:
        return 'MISSING'
    if 'state UP' in r.stdout:
        return 'UP'
    return 'DOWN'


def bring_up_can(name, bitrate=CAN_BITRATE, log=None):
    """帶起單一 CAN 介面。回傳 (成功, 訊息)。

    這一步只帶介面，不會讓任何馬達出力 —— 出力是下一步 bridge 啟動才發生的事。
    刻意分成兩個步驟，中間留一個確認點。
    """
    def _log(msg):
        if log:
            log(msg)

    state = can_interface_state(name)
    if state == 'MISSING':
        return False, f'{name} 不存在（USB-CAN 沒接上？`ip link` 看不到這個介面）'
    if state == 'UP':
        return True, f'{name} 已經是 UP'

    sudo = _sudo_prefix()
    cmds = [
        sudo + ['ip', 'link', 'set', name, 'down'],
        sudo + ['ip', 'link', 'set', name, 'type', 'can', 'bitrate', str(bitrate)],
        sudo + ['ip', 'link', 'set', name, 'txqueuelen', '1000'],
        sudo + ['ip', 'link', 'set', name, 'up'],
    ]
    for cmd in cmds:
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        except FileNotFoundError:
            return False, f'找不到指令 {cmd[0]}（缺 iproute2，或非 root 又沒有 sudo）'
        except Exception as e:
            return False, f'{" ".join(cmd)} 執行失敗：{e}'
        if r.returncode != 0 and (r.stderr or '').strip():
            # 對已經 down 的介面下 down 會回非 0，屬正常，只記錄不當成失敗
            _log(f'  {" ".join(cmd[len(sudo):])} → {r.stderr.strip()}')

    time.sleep(0.3)
    if can_interface_state(name) == 'UP':
        return True, f'{name} 已帶起（bitrate {bitrate}）'
    return False, f'{name} 設定後仍非 UP（權限不足？容器要 --privileged）'


# ==========================================
# 子程序監管
# ==========================================

class ManagedProcess:

    def __init__(self, key, label, argv, cwd=None, env=None):
        self.key = key
        self.label = label
        self.argv = argv
        self.cwd = cwd
        self.env = env
        self.proc = None
        self.started_at = None
        self.exit_code = None
        self._reader = None

    def is_alive(self):
        if self.proc is None:
            return False
        code = self.proc.poll()
        if code is not None:
            self.exit_code = code
            return False
        return True


class ProcessSupervisor:
    """啟動 / 停止 / 監看子程序，並把它們的輸出導進 GUI 的 log 區。

    關鍵設計：
      * start_new_session=True —— 子程序自成 process group。這樣在 GUI 的終端機
        按 Ctrl+C 不會直接打到 bridge，關閉順序完全由 GUI 決定。
      * 停止一律先送 SIGINT 並等待，讓 bridge 的 finally 有機會跑完 safe_hold()。
        逾時才升級到 SIGTERM，最後才 SIGKILL。
    """

    def __init__(self, on_log=None):
        self.procs = {}
        self._on_log = on_log
        self._lock = threading.Lock()

    def log(self, text):
        if self._on_log:
            try:
                self._on_log(text)
            except Exception:
                pass
        else:
            print(text)

    # ---- 啟動 ----

    def start(self, key, label, argv, cwd=None, extra_env=None):
        if self.is_alive(key):
            return False, f'{label} 已經在執行'

        env = dict(os.environ)
        if extra_env:
            env.update(extra_env)
        # 讓子程序的 print 立刻吐出來，不然 GUI 的 log 會一直是空的
        env.setdefault('PYTHONUNBUFFERED', '1')

        mp = ManagedProcess(key, label, argv, cwd, env)
        try:
            mp.proc = subprocess.Popen(
                argv, cwd=cwd, env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, start_new_session=True,
            )
        except FileNotFoundError:
            return False, f'找不到 {argv[0]}'
        except Exception as e:
            return False, f'{label} 啟動失敗：{e}'

        mp.started_at = time.monotonic()
        mp._reader = threading.Thread(target=self._pump, args=(mp,), daemon=True)
        mp._reader.start()
        with self._lock:
            self.procs[key] = mp
        self.log(f'▶ 啟動 {label}  (pid {mp.proc.pid})')
        return True, f'{label} 已啟動'

    def _pump(self, mp):
        try:
            for line in mp.proc.stdout:
                self.log(f'[{mp.key}] {line.rstrip()}')
        except Exception:
            pass
        code = mp.proc.wait()
        mp.exit_code = code
        if code == 0:
            self.log(f'■ {mp.label} 已結束')
        else:
            self.log(f'✗ {mp.label} 異常結束（exit {code}）')

    # ---- 查詢 ----

    def is_alive(self, key):
        with self._lock:
            mp = self.procs.get(key)
        return mp.is_alive() if mp else False

    def status(self):
        out = {}
        with self._lock:
            items = list(self.procs.items())
        for key, mp in items:
            out[key] = {
                'label': mp.label,
                'alive': mp.is_alive(),
                'pid': mp.proc.pid if mp.proc else None,
                'exit_code': mp.exit_code,
                'uptime': (time.monotonic() - mp.started_at) if mp.started_at else None,
            }
        return out

    # ---- 停止 ----

    def stop(self, key, grace=None):
        with self._lock:
            mp = self.procs.get(key)
        if mp is None or not mp.is_alive():
            return True

        grace = grace if grace is not None else SHUTDOWN_GRACE_S.get(key, 4.0)
        pgid = None
        try:
            pgid = os.getpgid(mp.proc.pid)
        except Exception:
            pass

        self.log(f'⏹ 停止 {mp.label}（送 SIGINT，最多等 {grace:.0f} 秒讓它收尾）')
        for sig, wait in ((2, grace), (15, 2.0), (9, 1.0)):  # SIGINT, SIGTERM, SIGKILL
            try:
                if pgid is not None:
                    os.killpg(pgid, sig)
                else:
                    mp.proc.send_signal(sig)
            except ProcessLookupError:
                return True
            except Exception as e:
                self.log(f'  送 signal {sig} 失敗：{e}')

            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                if not mp.is_alive():
                    return True
                time.sleep(0.05)
            if sig != 9:
                self.log(f'  {mp.label} 未在時限內結束，升級 signal')
        return not mp.is_alive()

    def stop_all(self, order=('leader', 'gripper', 'bridge')):
        """依序關閉。順序很重要：先讓 leader 停止送指令，最後才收 bridge，
        bridge 才有機會在完全沒有新指令的狀態下平順地做完保持並退出。"""
        ok = True
        for key in order:
            ok = self.stop(key) and ok
        return ok


# ==========================================
# 全系統監控節點
# ==========================================

class SystemMonitorNode(Node):
    """GUI 的唯一 ROS 節點：所有訂閱、所有發布都集中在這裡。

    GUI 執行緒只透過 snapshot() 讀資料、透過 set_* 方法寫命令，
    不直接碰 ROS 物件。
    """

    def __init__(self):
        super().__init__('openarm_gui')

        self._lock = threading.Lock()
        self._data = {
            'leader_status': {},    # motor_id -> deg
            'leader_found': {},     # motor_id -> bool
            'leader_diag': {},
            'arm_diag': {},
            'gripper_diag': {},
            'left_state': None,
            'right_state': None,
            'gripper_state': None,
            'arm_command': None,
            'gripper_command': None,
            'left_command': None,     # bridge 實際送給馬達的目標（錄製 extras 用）
            'right_command': None,
        }
        # 速度 / 力矩另存一份：(_data 的 (name, position) 結構維持不變，舊呼叫端不受影響)
        self._extra = {}
        self._stamps = {}
        self._estop = False
        self._leader_enabled = False
        # bypass：錄製時沒使用的手臂 / 夾爪補 0（由 GUI 依設定頁的 bypass 呼叫 set_fill）
        self._fill_arms = ('left', 'right')
        self._fill_gripper = True

        lat = latched_qos()
        self.estop_pub = self.create_publisher(Bool, '/estop', lat)
        self.leader_enable_pub = self.create_publisher(Bool, '/leader_enable', lat)
        self.leader_zero_pub = self.create_publisher(Empty, '/leader_set_zero', 10)
        self.heartbeat_pub = self.create_publisher(Bool, '/gui_heartbeat', 10)

        sq = sensor_qos()
        self.create_subscription(JointState, '/leader_status', self._on_leader_status, sq)
        self.create_subscription(JointState, '/leader_diag', self._on_leader_diag, sq)
        self.create_subscription(JointState, '/follower_arm_diag', self._on_arm_diag, sq)
        self.create_subscription(JointState, '/follower_gripper_diag', self._on_gripper_diag, sq)

        # 錄製用（observation / action）
        self.create_subscription(JointState, '/follower_left_state',
                                 lambda m: self._store('left_state', m), sq)
        self.create_subscription(JointState, '/follower_right_state',
                                 lambda m: self._store('right_state', m), sq)
        self.create_subscription(JointState, '/follower_gripper_state',
                                 lambda m: self._store('gripper_state', m), sq)
        self.create_subscription(JointState, '/arm_command',
                                 lambda m: self._store('arm_command', m), sq)
        self.create_subscription(JointState, '/gripper_command',
                                 lambda m: self._store('gripper_command', m), sq)
        # 錄製 extras 用：bridge 濾波 / 限速後實際送給馬達的目標
        self.create_subscription(JointState, '/follower_left_command',
                                 lambda m: self._store('left_command', m), sq)
        self.create_subscription(JointState, '/follower_right_command',
                                 lambda m: self._store('right_command', m), sq)

        # ★ 心跳刻意「不」用 create_timer。
        #   timer 跑在 ROS executor 執行緒上，而 GUI 卡死的典型情況是 tkinter
        #   主執行緒凍住、executor 還活得好好的 —— 那樣心跳會繼續送，bridge
        #   以為監控端正常，但畫面早就沒人在看了。
        #   改由 GUI 的 _tick()（跑在 tkinter 主執行緒）呼叫 beat()，
        #   心跳才真的代表「有人看得到畫面、按得到按鈕」。
        self.arm_recover_pub = self.create_publisher(Empty, '/arm_recover', 10)

        # 開機即宣告「未緊急停止、leader 未啟用」，讓晚啟動的節點有明確初始狀態
        self.set_estop(False, announce=False)
        self.set_leader_enabled(False, announce=False)

    def beat(self):
        """由 GUI 主執行緒每一幀呼叫。"""
        m = Bool()
        m.data = True
        self.heartbeat_pub.publish(m)

    def request_arm_recover(self):
        """只送 /arm_recover，不碰 /estop 與 /leader_enable。

        ★ 之前這裡誤帶了 set_estop(False) / set_leader_enabled(False)（本該在
          __init__ 的兩行被編輯時搬錯位置）。結果是按「復歸手臂」會順手把
          軟體緊急停止解除掉，繞過「解除（按兩次）」那道人為確認。
          復歸 = 馬達可以出力；解除 = 可以恢復跟隨。兩件事必須分開由人決定。
        """
        self.arm_recover_pub.publish(Empty())
        self.get_logger().warn('已送出 /arm_recover（人為確認手已離開手臂）')

    # ---- 訂閱 ----

    def _store(self, key, msg):
        with self._lock:
            self._data[key] = (list(msg.name), list(msg.position))
            # 新增：另存速度與力矩（沒填的 topic 會是空 list）
            self._extra[key] = (list(msg.velocity), list(msg.effort))
            self._stamps[key] = time.monotonic()

    def _on_leader_status(self, msg):
        import math
        status, found = {}, {}
        for name, pos, vel in zip(msg.name, msg.position,
                                  list(msg.velocity) + [1.0] * len(msg.name)):
            if not name.startswith('leader_m'):
                continue
            try:
                mid = int(name[len('leader_m'):])
            except ValueError:
                continue
            status[mid] = math.degrees(pos)
            found[mid] = bool(vel)
        with self._lock:
            self._data['leader_status'] = status
            self._data['leader_found'] = found
            self._stamps['leader_status'] = time.monotonic()

    def _on_leader_diag(self, msg):
        self._store_scalars('leader_diag', msg)

    def _on_arm_diag(self, msg):
        self._store_scalars('arm_diag', msg)

    def _on_gripper_diag(self, msg):
        self._store_scalars('gripper_diag', msg)

    def _store_scalars(self, key, msg):
        with self._lock:
            self._data[key] = dict(zip(msg.name, msg.position))
            self._stamps[key] = time.monotonic()

    # ---- 發布 ----

    def set_estop(self, active, announce=True):
        m = Bool()
        m.data = bool(active)
        self.estop_pub.publish(m)
        with self._lock:
            self._estop = bool(active)
        if announce:
            if active:
                self.get_logger().error('🛑 GUI 發出緊急停止')
            else:
                self.get_logger().warn('緊急停止已解除')

    def set_leader_enabled(self, enabled, announce=True):
        m = Bool()
        m.data = bool(enabled)
        self.leader_enable_pub.publish(m)
        with self._lock:
            self._leader_enabled = bool(enabled)
        if announce:
            self.get_logger().info(
                f'leader 發布 {"啟用" if enabled else "停用"}')

    def set_fill(self, arms, gripper_used):
        """告訴錄製路徑哪些硬體有在用。沒在用的那部分在 state / action 裡補 0，
        不會因為少一側的 topic 就整幀丟掉。"""
        with self._lock:
            self._fill_arms = tuple(arms)
            self._fill_gripper = bool(gripper_used)

    def request_leader_zero(self):
        self.leader_zero_pub.publish(Empty())
        self.get_logger().warn('已要求 leader 把當前姿態設為零點')

    # ---- 讀取 ----

    def _age(self, key, now):
        ts = self._stamps.get(key)
        return (now - ts) if ts else None

    def snapshot(self):
        now = time.monotonic()
        with self._lock:
            d = {k: v for k, v in self._data.items()}
            ages = {k: self._age(k, now) for k in self._stamps}
            estop = self._estop
            leader_enabled = self._leader_enabled

        def fresh(key):
            a = ages.get(key)
            return a is not None and a < DIAG_STALE_AFTER

        leader_diag = d['leader_diag']
        arm_diag = d['arm_diag']
        grip_diag = d['gripper_diag']

        # ---- leader ----
        found = d['leader_found']
        leader = {
            'online': fresh('leader_status'),
            'angles_deg': d['leader_status'],
            'found': found,
            'motor_count': int(leader_diag.get('motor_count', sum(1 for v in found.values() if v))),
            'expected': EXPECTED_LEADER_MOTORS,
            'publishing': bool(leader_diag.get('publishing', 0.0)),
            'read_hz': leader_diag.get('read_hz'),
            'age': ages.get('leader_status'),
        }
        angles = d['leader_status']
        if angles:
            worst_id, worst = max(angles.items(), key=lambda kv: abs(kv[1]))
            leader['worst_zero_id'] = worst_id
            leader['worst_zero_deg'] = worst
            leader['zero_ok'] = all(
                abs(v) <= ZERO_TOLERANCE_DEG
                for mid, v in angles.items() if found.get(mid, True))
        else:
            leader['worst_zero_id'] = None
            leader['worst_zero_deg'] = None
            leader['zero_ok'] = False

        # ---- 手臂 ----
        joints = {}
        for side in ('L', 'R'):
            for j in range(1, EXPECTED_ARM_JOINTS + 1):
                p = f'{side}{j}_'
                if f'{p}pos' not in arm_diag:
                    continue
                joints[(side, j)] = {
                    'pos_deg': arm_diag.get(f'{p}pos'),
                    'target_deg': arm_diag.get(f'{p}tgt'),
                    'temp_mos': arm_diag.get(f'{p}tmos'),
                    'temp_rotor': arm_diag.get(f'{p}trot'),
                    'status': arm_diag.get(f'{p}st'),
                    'driving': arm_diag.get(f'{p}st') == 1.0,
                    'mismatch_deg': arm_diag.get(f'{p}mm'),
                }
        arm = {
            'online': fresh('arm_diag'),
            'joints': joints,
            'state': _STATE_NAMES.get(int(arm_diag.get('state', -1)), '?'),
            'init_done': bool(arm_diag.get('init_done', 0.0)),
            'estop': bool(arm_diag.get('estop', 0.0)),
            'needs_recovery': bool(arm_diag.get('needs_recovery', 0.0)),
            'match_tol_deg': arm_diag.get('match_tol_deg', 15.0),
            'match_required': bool(arm_diag.get('match_required', 1.0)),
            'cmd_age_ms': arm_diag.get('cmd_age_ms'),
            'loop': {
                'hz': arm_diag.get('loop_hz'),
                'target_hz': arm_diag.get('loop_target_hz'),
                'worst_ms': arm_diag.get('loop_worst_ms'),
                'work_ms': arm_diag.get('loop_work_ms'),
                'overrun_pct': arm_diag.get('loop_overrun_pct'),
            },
            'tx_drop': (arm_diag.get('L_txdrop_pct', 0.0), arm_diag.get('R_txdrop_pct', 0.0)),
            'all_driving': bool(joints) and all(j['driving'] for j in joints.values()),
            'count': len(joints),
            'expected': EXPECTED_ARM_JOINTS * 2,
            'max_temp': max((max(j['temp_mos'] or 0, j['temp_rotor'] or 0)
                             for j in joints.values()), default=None),
            'age': ages.get('arm_diag'),
        }
        # 對位差值超過容差的關節，供 GUI 顯示「還差幾度」
        arm['mismatched'] = sorted(
            ((s, j, d['mismatch_deg']) for (s, j), d in joints.items()
             if d['mismatch_deg'] is not None and abs(d['mismatch_deg']) < 900.0
             and abs(d['mismatch_deg']) > arm['match_tol_deg']),
            key=lambda x: -abs(x[2]))

        # ---- 夾爪 ----
        gripper = {'online': fresh('gripper_diag'), 'sides': {}}
        both = True
        for side in ('left', 'right'):
            up = bool(grip_diag.get(f'{side}_online', 0.0))
            both = both and up
            gripper['sides'][side] = {
                'online': up,
                'temp_c': grip_diag.get(f'{side}_temp_c'),
                # Present Load（0.1% 單位，滿量程 1000）。舊版 gripper_node 只發
                # current_raw，所以保留退路，但顯示語義一律是「負載」。
                'load_raw': grip_diag.get(f'{side}_load_raw',
                                          grip_diag.get(f'{side}_current_raw')),
                'current_raw': grip_diag.get(f'{side}_current_raw',
                                             grip_diag.get(f'{side}_load_raw')),
                'target_deg': grip_diag.get(f'{side}_target_deg'),
                'hw_error': grip_diag.get(f'{side}_hw_error'),
                'overcurrent': bool(grip_diag.get(f'{side}_overcurrent', 0.0)),
            }
        gripper['both_online'] = gripper['online'] and both
        gripper['pwm_limit'] = grip_diag.get('pwm_limit')
        gripper['load_threshold'] = grip_diag.get('load_threshold')
        gripper['oc_enabled'] = bool(grip_diag.get('oc_enabled', 1.0))
        gripper['load_fullscale'] = grip_diag.get('load_fullscale', 1000.0)
        gripper['max_temp'] = max(
            (s['temp_c'] for s in gripper['sides'].values() if s['temp_c'] is not None),
            default=None)

        # ★ 緊急停止的「回讀確認」。
        #   estop_sent 是 GUI 自己送出去的意圖，estop_confirmed 才是三個節點
        #   真的回報收到。兩者不一致代表訊息沒送到 —— 那正是最需要看見的情況，
        #   絕不能讓按鈕自顧自地顯示「已停止」。
        confirms = {
            'arm': bool(arm_diag.get('estop', 0.0)) if fresh('arm_diag') else None,
            'gripper': bool(grip_diag.get('estop', 0.0)) if fresh('gripper_diag') else None,
            'leader': bool(leader_diag.get('estop', 0.0)) if fresh('leader_diag') else None,
        }
        live = {k: v for k, v in confirms.items() if v is not None}
        estop_confirmed = bool(live) and all(v == estop for v in live.values())

        return {
            'estop': estop,
            'estop_confirmed': estop_confirmed,
            'estop_confirms': confirms,
            'leader_enabled': leader_enabled,
            'leader': leader,
            'arm': arm,
            'gripper': gripper,
            'zero_tolerance_deg': ZERO_TOLERANCE_DEG,
            'ages': ages,
        }

    # ---- 錄製用：取最新一筆 observation / action ----

    def latest_frame(self):
        """回傳 (state_16, action_16) 或 (None, None)。

        state  = [左 J1-J7, 左夾爪, 右 J1-J7, 右夾爪]
        action = 同結構，但取自 leader 指令（/arm_command + /gripper_command）
        """
        with self._lock:
            left = self._data['left_state']
            right = self._data['right_state']
            grip_state = self._data['gripper_state']
            arm_cmd = self._data['arm_command']
            grip_cmd = self._data['gripper_command']
            arms = self._fill_arms

        # 單臂模式：沒使用的那側 bridge 不會發 state，用 0 補
        zero8 = ([], [0.0] * 8)
        if left is None and 'left' not in arms:
            left = zero8
        if right is None and 'right' not in arms:
            right = zero8
        if left is None or right is None or arm_cmd is None:
            return None, None

        def by_name(pair):
            return dict(zip(pair[0], pair[1])) if pair else {}

        lp, rp = left[1], right[1]
        if len(lp) < 8 or len(rp) < 8:
            return None, None

        gs = by_name(grip_state)
        state = list(lp[:7]) + [gs.get('left_gripper', 0.0)] + \
                list(rp[:7]) + [gs.get('right_gripper', 0.0)]

        # /arm_command 是交錯的 [L1,R1,...,L7,R7]
        ap = list(arm_cmd[1])
        if len(ap) < 14:
            return None, None
        # 沒使用的那側 leader 可能沒接，讀值是 0 或雜訊，統一歸 0
        for side, off in (('left', 0), ('right', 1)):
            if side not in arms:
                for i in range(off, 14, 2):
                    ap[i] = 0.0
        gc = by_name(grip_cmd)
        action = [ap[i] for i in range(0, 14, 2)] + \
                 [gc.get('openarm_left_finger_joint1', 0.0)] + \
                 [ap[i] for i in range(1, 14, 2)] + \
                 [gc.get('openarm_right_finger_joint1', 0.0)]

        return state, action

    def arm_effort(self):
        """回傳 {(側, 關節): 力矩 Nm}，給 GUI 即時顯示用。

        與 latest_extras() 分開：那個是錄製路徑，缺一項就整幀丟掉；
        顯示路徑則是有多少畫多少，不該因為夾爪沒資料就整排空白。
        """
        with self._lock:
            l = self._extra.get('left_state')
            r = self._extra.get('right_state')
        out = {}
        for tag, pair in (('L', l), ('R', r)):
            if not pair:
                continue
            _vel, eff = pair
            for j in range(1, 8):
                if j - 1 < len(eff):
                    out[(tag, j)] = eff[j - 1]
        return out

    # 力矩等額外欄位的新鮮度上限：超過就視為缺值（state topic 都是 50Hz）
    EXTRAS_MAX_AGE_S = 0.2

    def latest_extras(self):
        """回傳錄製用的額外欄位 dict，鍵名對齊 Config.EXTRA_FEATURES；任何一項缺值
        或過期就回 None（由呼叫端丟掉這一幀，絕不補 0）。

        effort 順序與 latest_frame() 的 state 相同：
            [左 J1-J7 (Nm), 左夾爪負載 (XL430 raw), 右 J1-J7 (Nm), 右夾爪負載]
        夾爪負載需要 gripper_node 在 /follower_gripper_state 的 effort 欄位發布。
        """
        with self._lock:
            arms, grip_used = self._fill_arms, self._fill_gripper
        # bypass 的部分不要求新鮮度，下面補 0
        keys = [f'{a}_state' for a in arms] + [f'{a}_command' for a in arms]
        if grip_used:
            keys += ['gripper_state', 'gripper_diag']
        now = time.monotonic()
        with self._lock:
            if any(now - self._stamps.get(k, -1e9) > self.EXTRAS_MAX_AGE_S for k in keys):
                return None
            l, r = self._extra.get('left_state'), self._extra.get('right_state')
            g, gs = self._extra.get('gripper_state'), self._data['gripper_state']
            lc, rc = self._data['left_command'], self._data['right_command']
            diag = dict(self._data['gripper_diag'])

        z7 = [0.0] * 7
        if 'left' not in arms:
            l, lc = (z7, z7), ([], z7)
        if 'right' not in arms:
            r, rc = (z7, z7), ([], z7)
        if not (l and r and lc and rc):
            return None
        (lv, le), (rv, re_) = l, r
        if min(len(lv), len(le), len(rv), len(re_), len(lc[1]), len(rc[1])) < 7:
            return None

        if grip_used:
            if not (g and gs):
                return None
            # 夾爪 effort 必須與 name 一一對應（舊版 gripper_node 不發 effort → 這裡擋下）
            if len(g[1]) != len(gs[0]):
                return None
            g_eff = dict(zip(gs[0], g[1]))
            if 'left_gripper' not in g_eff or 'right_gripper' not in g_eff:
                return None
        else:
            g_eff = {'left_gripper': 0.0, 'right_gripper': 0.0}
            diag = {}

        return {
            'observation.effort': list(le[:7]) + [g_eff['left_gripper']] +
                                  list(re_[:7]) + [g_eff['right_gripper']],
            'observation.velocity': list(lv[:7]) + list(rv[:7]),
            'observation.follower_target': list(lc[1][:7]) + list(rc[1][:7]),
            'observation.gripper_overcurrent': [diag.get('left_overcurrent', 0.0),
                                                diag.get('right_overcurrent', 0.0)],
        }


_STATE_NAMES = {0: 'INIT', 1: 'HOLD', 2: 'ENGAGED', 3: 'ESTOP', 4: 'RECOVER'}
STATE_CODES = {v: k for k, v in _STATE_NAMES.items()}


# ==========================================
# ROS 執行緒包裝
# ==========================================

class RosThread:
    """把 rclpy 的 init / spin / shutdown 包成可以在 GUI 旁邊跑的東西。"""

    def __init__(self):
        self.node = None
        self._exec = None
        self._thread = None

    def start(self):
        if not ROS_AVAILABLE:
            raise RuntimeError(
                f'無法啟動 ROS 節點：rclpy 匯入失敗（{_ROS_IMPORT_ERROR}）。'
                f'請先 source /opt/ros/jazzy/setup.bash')
        rclpy.init()
        self.node = SystemMonitorNode()
        from rclpy.executors import SingleThreadedExecutor
        self._exec = SingleThreadedExecutor()
        self._exec.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()
        return self.node

    def _spin(self):
        try:
            self._exec.spin()
        except Exception:
            pass

    def stop(self):
        try:
            if self._exec:
                self._exec.shutdown()
        except Exception:
            pass
        try:
            if self.node:
                self.node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
