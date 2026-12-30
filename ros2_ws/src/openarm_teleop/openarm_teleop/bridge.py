#!/usr/bin/env python3
"""
bridge.py - Leader→Follower 雙臂橋接（DAMIAO CAN / MIT 模式）

訂閱 /arm_command（J1-J7，14 關節，交錯順序 [L1,R1,...,L7,R7]），驅動 CAN 上的
follower 雙臂；發布 /follower_{left,right}_state 與 /follower_{left,right}_command。
夾爪不在此檔（見 gripper_node.py）。

────────────────────────────────────────────────────────────────────────────
本版相對舊版的三類修正（對應實際遇到的症狀）
────────────────────────────────────────────────────────────────────────────

【A】「手臂突然失去動力、直接落到桌上」

  A-1 斷訊崩塌（舊版最嚴重的 bug）
      舊版：指令逾時後，每個 cycle 都把 target 設成 motor.pos。
      → 目標貼齊當前位置 → PD 誤差 0 → 出力 0 → 重力把手臂拉低一點
        → 下個 cycle 目標又貼上新的（更低的）位置 → 遞迴崩塌。
      本版：逾時只「鎖存一次」目標（LATCH），之後完全不再更新，
            馬達內部 PD 會持續撐住該位置。

  A-2 馬達報錯後永久失能
      舊版：parse_feedback 丟掉 data[0] 的狀態碼；enable() 只在初始化叫一次。
      → 馬達一旦因欠壓/過流/過溫自我失能，就再也不會被叫醒，手臂直接落下。
      本版：解析狀態碼，非致能狀態自動送「清錯誤 + 致能」，並強制退回 HOLD
            要求重新對位（因為手臂在失能期間可能已經掉下去了）。

  A-3 啟動瞬間甩到 0 度
      舊版：targets 初值全 0.0，第一個 cycle 就用完整 Kp 命令所有關節去 0°。
      本版：加入 INIT 狀態，先送純阻尼（kp=0）換取回授，拿到真實位置後才
            鎖存為 HOLD 目標。

  A-4 過溫 / 追隨誤差監看
      解析 MOS 溫度與線圈溫度並在門檻上警告；追隨誤差持續過大時也警告
      （代表該關節堵轉、負載超出，或已經悄悄失能）。

【B】「夾爪到 70 度以上時 bridge 卡住」

  B-1 CAN 傳送阻塞
      舊版：bus.send(msg) 是阻塞寫入，socketcan 佇列滿（ENOBUFS）時會把
            單執行緒的控制迴圈整個卡死。
      本版：send 帶 timeout，失敗只計數不阻塞；掉包率過高會警告。

  B-2 電源耦合（真正的元凶可能在這）
      夾爪是獨立行程，不會直接凍結本節點。但 XL430 夾到底時堵轉拉滿電流，
      若與 DM 馬達共用電源軌 → 壓降 → DM 報「欠壓」自我失能（狀態碼 9）。
      本版把欠壓事件明確印出來（含時間戳），可直接對照夾爪動作驗證。
      → 若確認是這個，請降低 gripper_node.py 的 GRIPPER_CURRENT_LIMIT，
        或把夾爪電源與手臂電源分開。

【C】「手臂偶爾突然卡頓一下」

  C-1 executor 爭用
      舊版：200Hz 的 control timer 與 200Hz 的 /arm_command 訂閱跑在同一個
            單執行緒 executor 上，每秒 400 個 callback 在 Python 裡搶 GIL。
      本版：CAN 控制迴圈搬到獨立執行緒自己計時（與 gripper_node.py 相同做法），
            executor 只負責訂閱 callback。

  C-2 舊指令爆發重播
      舊版：/arm_command 的 QoS depth=10，executor 一卡就囤 10 筆舊指令，
            恢復時一次全部湧入。
      本版：depth=1 + BEST_EFFORT，只保留最新一筆。

  C-3 匯流排負載
      CONTROL_RATE 200 → 100。DM 馬達內部 PD 是 kHz 等級，指令 100Hz 綽綽有餘；
      單條匯流排負載從 ~36% 降到 ~18%，jitter 餘裕加倍。

【新增】對位後才接合（position matching）
  啟動、斷訊恢復、或馬達故障恢復後，一律進入 HOLD 並要求操作者把 leader
  移到接近 follower 當前姿態，誤差全部小於 ENGAGE_MATCH_TOL_DEG 才會接合，
  接合後前 ENGAGE_RAMP_S 秒用低速上限緩慢收斂。
  → 這是 leader-follower 系統的標準做法，可根絕「接合瞬間暴衝」。

────────────────────────────────────────────────────────────────────────────
狀態機
────────────────────────────────────────────────────────────────────────────
  INIT     等待第一筆有效回授（送純阻尼，kp=0）
  HOLD     鎖存目標、完整 PD 撐住不動（安全狀態）
  ENGAGED  跟隨 leader

  INIT    → HOLD     取得所有線上馬達的回授
  HOLD    → ENGAGED  leader 指令新鮮 且 全關節對位誤差 < 容差
  ENGAGED → HOLD     leader 斷訊 / 任一馬達故障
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
import math
import os
import shutil
import subprocess
import sys
import threading
import time

import can
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                       DurabilityPolicy)
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty

# ==========================================
# CAN / 馬達配置
# ==========================================

# 這兩個只是「解不開對應表時的退路」，不是權威來源。
# 權威來源是 identify_hardware.py 的 hardware_map.json（綁裝置序號）。
LEFT_CAN_INTERFACE = 'can4'
RIGHT_CAN_INTERFACE = 'can5'
CAN_BITRATE = 1000000

# 回授 ID = 指令 ID + 此 offset（實測：馬達 1→0x11, 7→0x17）
FEEDBACK_ID_OFFSET = 0x10

# Follower 配置：can_id → (型號, 是否啟用)
FOLLOWER_ARM_CONFIG = {
    1: ('DM8009P', True),
    2: ('DM4340P', True),
    3: ('DM4340',  True),
    4: ('DM4340',  True),
    5: ('DM4310',  True),
    6: ('DM4310',  True),
    7: ('DM4310',  True),
    8: ('DM4310',  False),  # 夾爪未安裝（由 gripper_node.py 負責）
}

# PD 增益（沿用你調好的值）
FOLLOWER_GAINS = {
    1: (13, 1.2),
    2: (13, 1.2),
    3: (12, 1.2),
    4: (6,  1.2),
    5: (6,  1.2),
    6: (6,  1.2),
    7: (6,  0.6),
    8: (5,  0.6),
}

# Leader→Follower 映射比例（>1 = follower 動得比 leader 多）
JOINT_MAPPING_SCALE = {
    1: 1.5, 2: 1.5, 3: 1.2, 4: 1.2,
    5: 1.2, 6: 1.2, 7: 1.2, 8: 1.2,
}

# ==========================================
# 控制迴圈參數
# ==========================================

# 100Hz：DM 馬達內部 PD 是 kHz 等級，指令端 100Hz 已遠超需求。
# 200Hz 時單條匯流排負載約 36%（7 馬達 × 2 幀 × 200），降到 100 後約 18%，
# jitter 餘裕加倍 —— 這是「偶發卡頓」的主要對策之一。
CONTROL_RATE = 100          # Hz，CAN 控制迴圈
STATE_PUBLISH_RATE = 50     # Hz，ROS state/command topic 發布頻率
DIAG_PUBLISH_RATE = 10      # Hz，/follower_arm_diag（給 GUI 顯示，不需要快）

# GUI 心跳中斷多久後退回 HOLD。設得比心跳週期（0.5s）寬鬆數倍，
# 免得偶發的排程延遲就誤判 GUI 死亡。
HEARTBEAT_TIMEOUT = 3.0

# 控制執行緒的 SCHED_FIFO 優先權（0 = 不設定，用一般排程）。
# 設這個是為了不被錄製時的相機解碼排擠。20 遠低於核心執行緒，安全。
CONTROL_THREAD_RT_PRIORITY = 20

# 送出指令的最大阻塞時間。舊版用預設（阻塞），佇列滿時會把整個迴圈卡死。
CAN_SEND_TIMEOUT = 0.002    # 秒
MAX_RX_PER_CYCLE = 64       # 單週期最多排空幾幀，避免異常時無限迴圈

COMMAND_SMOOTH_ALPHA = 1.0  # 1.0 = 不濾波（有斜率限制器把關，通常維持 1.0）

# ==========================================
# 安全參數
# ==========================================

# leader 指令超過此秒數未更新 → 鎖存目標、退回 HOLD
# 遙操作時 leader 是 ~100Hz 連續發布，0.3 秒沒消息就代表出事了。
# 部署（openarm_deploy 的 policy client，20Hz）若推論偶爾卡超過 0.3 秒，bridge 會退回
# HOLD 並要求重新對位才再接合 —— 這是刻意的安全行為，但會讓部署中途停下。
# 部署時要放寬就用環境變數，不要改這裡的預設值：
#   OPENARM_CMD_TIMEOUT=1.0 ros2 launch openarm_bringup deploy_smolvla.launch.py ...
def _env_float(name, default, lo, hi):
    """讀環境變數並限制在合理範圍。openarm_gui 第三頁的設定就是用這些變數帶進來的。
    格式錯或超出範圍時用預設值 / 夾在邊界，不會讓 bridge 起不來。"""
    raw = os.environ.get(name)
    if raw is None or raw == '':
        return default
    try:
        v = float(raw)
    except ValueError:
        print(f"⚠ {name}={raw!r} 不是數字，改用預設 {default}")
        return default
    if not (lo <= v <= hi):
        print(f"⚠ {name}={v} 超出範圍 {lo}~{hi}，已夾到邊界")
    return min(max(v, lo), hi)


COMMAND_TIMEOUT = _env_float('OPENARM_CMD_TIMEOUT', 0.3, 0.05, 5.0)

# 單顆馬達超過此秒數沒有回授 → 視為離線（不拿其 pos 當任何依據）
FEEDBACK_TIMEOUT = 0.15

# --- 對位後才接合 ---
REQUIRE_POSITION_MATCH = True   # 設 False 可回到「有指令就直接跟」的舊行為
ENGAGE_MATCH_TOL_DEG = _env_float('OPENARM_MATCH_TOL', 15.0, 2.0, 45.0)  # 每個關節的對位容差（follower 座標系）
ENGAGE_RAMP_S = 1.0             # 接合後前幾秒使用低速上限

# --- 速度上限（斜率限制器）---
# 正常上限設得寬鬆，只攔截真正的異常跳變（丟包後的爆發、leader 讀值錯誤）；
# 接合期間用低速上限，讓收斂過程是「緩慢移動」而不是「彈過去」。
MAX_JOINT_SPEED_DEG_S = _env_float('OPENARM_MAX_SPEED', 400.0, 20.0, 800.0)
ENGAGE_SPEED_DEG_S = _env_float('OPENARM_ENGAGE_SPEED', 30.0, 5.0, 120.0)
JOINT_SPEED_OVERRIDE_DEG_S = {
    # 需要個別放慢的關節寫在這裡，例如：
    # 1: 200.0,
}

# --- 馬達故障自動復歸 ---
MOTOR_REENABLE_INTERVAL = 0.2   # 秒，兩次重新致能嘗試的最小間隔
MOTOR_REENABLE_MAX_TRIES = 5    # 同一次故障最多嘗試幾次（過溫時避免無限重試）

# 同時失去回授的馬達比例超過這個值 → 判定為「整條匯流排斷電」而非單顆故障，
# 走人為復歸流程而不是自動致能。0.5 = 一半以上。
POWER_LOSS_RATIO = 0.5

# --- 溫度監看（DM 回授 data[6]=MOS, data[7]=線圈）---
TEMP_WARN_C = 70
TEMP_CRITICAL_C = 85

# --- 追隨誤差監看 ---
TRACKING_ERROR_WARN_DEG = 20.0  # 目標與實際差距超過此值
TRACKING_ERROR_WARN_S = 0.3     # 且持續超過此秒數 → 警告

# ==========================================
# 軟體角度極限
# ==========================================
# ★ 這跟 DamMotor 的 P_MIN/P_MAX (±12.5) 是兩回事！
#   P_MIN/P_MAX 是 MIT 協議的「編碼範圍」，不是安全極限。
#   這裡是獨立的軟體極限：leader 指令超過範圍時目標被夾住，PD 持續出力撐住
#   → 停在原地、不會下落，退回範圍內自動恢復跟隨。
ENABLE_JOINT_LIMITS = True

JOINT_LIMITS_DEG = {
    1: (-90.0, 130.0),   # J1 基座
    2: (-45.0, 150.0),   # J2 肩部
    3: (-90.0,  90.0),   # J3
    4: (-10.0, 150.0),   # J4 肘部（ROM 最大）
    5: (-100.0, 100.0),  # J5
    6: (-60.0,  60.0),   # J6
    7: (-100.0, 100.0),  # J7
    8: (-90.0,  90.0),   # J8 夾爪（未安裝）
}

ARM_JOINT_IDS = tuple(range(1, 8))   # 本節點負責 J1-J7


def _active_arms():
    """OPENARM_ARMS=both|left|right。單臂模式只開一條 CAN、只控制那一側。"""
    v = (os.environ.get('OPENARM_ARMS') or 'both').strip().lower()
    if v in ('left', 'l'):
        return ('left',)
    if v in ('right', 'r'):
        return ('right',)
    if v not in ('both', ''):
        print(f"⚠ OPENARM_ARMS={v!r} 無效（應為 both / left / right），使用 both")
    return ('left', 'right')


ACTIVE_ARMS = _active_arms()

# ==========================================
# DAMIAO 狀態碼（回授 data[0] 的高 4 bit）
# ==========================================

DM_STATUS_TEXT = {
    0x0: '失能',
    0x1: '致能',
    0x8: '超壓',
    0x9: '欠壓',
    0xA: '過流',
    0xB: 'MOS 過溫',
    0xC: '線圈過溫',
    0xD: '通訊遺失',
    0xE: '過載',
}
DM_STATUS_ENABLED = 0x1
# 這幾種是「熱」相關，重試無益且可能加劇損壞 → 只重試一次就放棄並大聲警告
DM_STATUS_THERMAL = (0xB, 0xC)


# ==========================================
# CAN 介面自動設定
# ==========================================

def _sudo_prefix():
    """以 root 執行（如 privileged 容器內）就不加 sudo；非 root 且有 sudo 才加。"""
    if hasattr(os, 'geteuid') and os.geteuid() == 0:
        return []
    return ['sudo'] if shutil.which('sudo') else []


def setup_can_interface(interface_name):
    """自動設定 CAN 介面（bitrate 1M）。容器內以 root 執行、無 sudo 也可用。"""
    print(f"檢查 {interface_name} 狀態...")
    try:
        result = subprocess.run(['ip', 'link', 'show', interface_name],
                                capture_output=True, text=True, timeout=5)
        if result.returncode == 0 and 'state UP' in result.stdout:
            print(f"✓ {interface_name} 已經啟動")
            return True
    except Exception as e:
        print(f"⚠ 無法檢查 {interface_name}: {e}")

    print(f"設定 {interface_name}...")
    sudo = _sudo_prefix()
    commands = [
        sudo + ['ip', 'link', 'set', interface_name, 'down'],
        sudo + ['ip', 'link', 'set', interface_name, 'type', 'can',
                'bitrate', str(CAN_BITRATE)],
        sudo + ['ip', 'link', 'set', interface_name, 'txqueuelen', '1000'],
        sudo + ['ip', 'link', 'set', interface_name, 'up'],
    ]
    for cmd in commands:
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            if r.returncode != 0 and (r.stderr or '').strip():
                # 'down' 對已 down 的介面可能回非 0，屬正常；其餘印出助除錯
                print(f"  ⚠ {' '.join(cmd)} → {r.stderr.strip()}")
        except FileNotFoundError:
            print(f"✗ 找不到指令 {cmd[0]}（容器缺 iproute2？或非 root 又無 sudo）")
            return False
        except Exception as e:
            print(f"⚠ 執行錯誤: {e}")
            return False

    time.sleep(0.3)
    try:
        result = subprocess.run(['ip', 'link', 'show', interface_name],
                                capture_output=True, text=True, timeout=5)
        if 'state UP' in result.stdout:
            print(f"✓ {interface_name} 設定成功\n")
            return True
    except Exception:
        pass

    print(f"✗ {interface_name} 帶起後仍非 UP")
    return False


# ==========================================
# DAMIAO 馬達
# ==========================================

class DamMotor:
    # MIT 模式特殊指令幀
    ENABLE_FRAME    = [0xFF] * 7 + [0xFC]
    DISABLE_FRAME   = [0xFF] * 7 + [0xFD]
    CLEAR_ERR_FRAME = [0xFF] * 7 + [0xFB]
    # ⚠⚠ 絕對不要送 [0xFF]*7 + [0xFE] —— 那是「設定零點」，
    #     會把馬達當下的位置永久寫成 0，整支手臂的座標系當場報廢。

    def __init__(self, can_id, motor_type, bus):
        self.can_id = can_id
        self.motor_type = motor_type
        self.bus = bus

        # 回授
        self.pos = 0.0
        self.vel = 0.0
        self.torque = 0.0
        self.temp_mos = 0
        self.temp_rotor = 0
        self.status = None          # data[0] 高 4 bit；None = 從未收到回授
        self.last_fb_time = 0.0
        self.fb_count = 0

        # 故障復歸狀態
        self.enable_tries = 0
        self.last_enable_try = 0.0

        # 追隨誤差監看
        self.tracking_bad_since = None

        # 傳送統計：window_* 每 10 秒歸零供 log 使用，all_* 累計供 GUI 顯示
        self.tx_drops = 0
        self.tx_total = 0
        self.tx_drops_all = 0
        self.tx_total_all = 0

        if motor_type == 'DM8009P':
            self.P_MIN, self.P_MAX = -12.5, 12.5
            self.V_MIN, self.V_MAX = -45.0, 45.0
            self.T_MIN, self.T_MAX = -54.0, 54.0
        elif motor_type in ('DM4340P', 'DM4340'):
            self.P_MIN, self.P_MAX = -12.5, 12.5
            self.V_MIN, self.V_MAX = -30.0, 30.0
            self.T_MIN, self.T_MAX = -15.0, 15.0
        else:  # DM4310
            self.P_MIN, self.P_MAX = -12.5, 12.5
            self.V_MIN, self.V_MAX = -30.0, 30.0
            self.T_MIN, self.T_MAX = -10.0, 10.0

        self.KP_MIN, self.KP_MAX = 0.0, 500.0
        self.KD_MIN, self.KD_MAX = 0.0, 5.0

    # ---------- 傳送 ----------

    def _send_raw(self, data):
        """非阻塞送出一幀。回傳是否成功。

        舊版直接 bus.send(msg)（阻塞），socketcan 送出佇列滿時會把整個控制
        迴圈卡住 —— 這是「bridge 突然卡住」的候選機制之一。
        """
        msg = can.Message(arbitration_id=self.can_id, data=data, is_extended_id=False)
        self.tx_total += 1
        self.tx_total_all += 1
        try:
            self.bus.send(msg, timeout=CAN_SEND_TIMEOUT)
            return True
        except Exception:
            self.tx_drops += 1
            self.tx_drops_all += 1
            return False

    def enable(self):
        """送出「清除錯誤 + 致能」。清錯誤幀在舊韌體上會被忽略，無副作用。"""
        self._send_raw(self.CLEAR_ERR_FRAME)
        time.sleep(0.001)
        return self._send_raw(self.ENABLE_FRAME)

    def send_command(self, pos, vel, kp, kd, torque):
        pos_int = int(np.clip((pos - self.P_MIN) / (self.P_MAX - self.P_MIN) * 65535, 0, 65535))
        vel_int = int(np.clip((vel - self.V_MIN) / (self.V_MAX - self.V_MIN) * 4095, 0, 4095))
        kp_int = int(np.clip((kp - self.KP_MIN) / (self.KP_MAX - self.KP_MIN) * 4095, 0, 4095))
        kd_int = int(np.clip((kd - self.KD_MIN) / (self.KD_MAX - self.KD_MIN) * 4095, 0, 4095))
        tq_int = int(np.clip((torque - self.T_MIN) / (self.T_MAX - self.T_MIN) * 4095, 0, 4095))

        data = [
            (pos_int >> 8) & 0xFF,
            pos_int & 0xFF,
            (vel_int >> 4) & 0xFF,
            ((vel_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F),
            kp_int & 0xFF,
            (kd_int >> 4) & 0xFF,
            ((kd_int & 0x0F) << 4) | ((tq_int >> 8) & 0x0F),
            tq_int & 0xFF,
        ]
        return self._send_raw(data)

    # ---------- 回授 ----------

    def parse_feedback(self, msg, now):
        """解析 DAMIAO 回授幀。回傳是否成功。

        格式：
          data[0] = (狀態 << 4) | id     ← 舊版整個丟掉了，這是故障偵測的唯一來源
          data[1..2] = 位置 16bit
          data[3] + data[4] 高 4bit = 速度 12bit
          data[4] 低 4bit + data[5] = 力矩 12bit
          data[6] = MOS 溫度   data[7] = 線圈溫度
        """
        if len(msg.data) != 8:
            return False

        self.status = (msg.data[0] >> 4) & 0x0F

        pos_int = (msg.data[1] << 8) | msg.data[2]
        vel_int = (msg.data[3] << 4) | (msg.data[4] >> 4)
        tq_int = ((msg.data[4] & 0x0F) << 8) | msg.data[5]

        self.pos = pos_int / 65535.0 * (self.P_MAX - self.P_MIN) + self.P_MIN
        self.vel = vel_int / 4095.0 * (self.V_MAX - self.V_MIN) + self.V_MIN
        self.torque = tq_int / 4095.0 * (self.T_MAX - self.T_MIN) + self.T_MIN
        self.temp_mos = msg.data[6]
        self.temp_rotor = msg.data[7]

        self.last_fb_time = now
        self.fb_count += 1
        return True

    # ---------- 健康狀態 ----------

    def is_fresh(self, now):
        return self.fb_count > 0 and (now - self.last_fb_time) <= FEEDBACK_TIMEOUT

    def is_driving(self):
        """馬達是否真的在出力。status 為 None 代表尚未收到任何回授。"""
        return self.status == DM_STATUS_ENABLED

    def status_text(self):
        if self.status is None:
            return '無回授'
        return DM_STATUS_TEXT.get(self.status, f'未知(0x{self.status:X})')


# ==========================================
# 濾波器 / 斜率限制器
# ==========================================

class LowPassFilter:
    def __init__(self, alpha=1.0):
        self.alpha = alpha
        self.value = None

    def reset(self, value=None):
        self.value = value

    def update(self, new_value):
        if self.value is None:
            self.value = new_value
            return new_value
        self.value = self.alpha * new_value + (1 - self.alpha) * self.value
        return self.value


class SlewLimiter:
    """限制目標的每週期變化量，把任何跳變轉成有界的移動。

    存在理由：丟包後的爆發式重播、leader 讀值瞬間錯誤、接合瞬間的位置差，
    都會表現為單一週期內的巨大目標跳變。馬達會忠實地用完整 Kp 去執行它。
    """

    def __init__(self):
        self.value = None

    def reset(self, value=None):
        self.value = value

    def update(self, target, max_step):
        if self.value is None:
            self.value = target
            return target
        delta = target - self.value
        if delta > max_step:
            delta = max_step
        elif delta < -max_step:
            delta = -max_step
        self.value += delta
        return self.value


# ==========================================
# 單側手臂
# ==========================================

class ArmSide:
    """把左右臂的重複狀態收成一個物件，避免每段邏輯都寫兩遍。"""

    def __init__(self, name, tag, bus, joint_ids):
        self.name = name          # 'left' / 'right'
        self.tag = tag            # 'L' / 'R'
        self.bus = bus
        self.joint_ids = joint_ids

        self.motors = {}
        self.targets = {i: 0.0 for i in joint_ids}         # 實際下發的目標（rad）
        self.leader_targets = {}                            # 來自 leader、已 scale+clamp
        self.filters = {i: LowPassFilter(COMMAND_SMOOTH_ALPHA) for i in joint_ids}
        self.slew = {i: SlewLimiter() for i in joint_ids}
        self.at_limit = {i: False for i in joint_ids}
        self.rx_errors = 0

    def init_motors(self, interface_name):
        print(f"\n初始化{'左' if self.name == 'left' else '右'}臂 ({interface_name})...")
        for can_id, (motor_type, enabled) in FOLLOWER_ARM_CONFIG.items():
            if not enabled or can_id not in self.joint_ids:
                continue
            motor = DamMotor(can_id, motor_type, self.bus)
            motor.enable()
            self.motors[can_id] = motor
        print(f"  {self.name}: {len(self.motors)} 個馬達 "
              f"(ID {sorted(self.motors)})")

    def snapshot_to_current(self):
        """把目標、濾波器、斜率限制器全部貼齊當前實測位置（進 HOLD 用）。"""
        for can_id, motor in self.motors.items():
            self.targets[can_id] = motor.pos
            self.filters[can_id].reset(motor.pos)
            self.slew[can_id].reset(motor.pos)


# ==========================================
# Bridge 節點
# ==========================================

STATE_INIT = 'INIT'
STATE_HOLD = 'HOLD'
STATE_ENGAGED = 'ENGAGED'
STATE_ESTOP = 'ESTOP'
STATE_RECOVER = 'RECOVER'

# ⚠⚠ 關於 STATE_RECOVER（等待人為復歸）⚠⚠
#
#   進入條件：偵測到「整條匯流排同時失去回授、之後帶著失能狀態回來」
#   —— 也就是實體 E-STOP 斷電再送電。
#
#   為什麼不自動致能：斷電後手臂是癱軟的，現場的人幾乎一定會用手去搬它。
#   如果送電瞬間就自動致能，手臂會在人手上毫無預警變成剛體，用完整 Kp 撐住，
#   夾傷或撞擊都有可能。
#
#   RECOVER 期間只送純阻尼（kp=0），手臂維持可以徒手移動、但不會自由落體。
#   要等現場的人確認手已離開、按下 GUI 的「復歸手臂」（送 /arm_recover）
#   才會致能變硬。決定權在人，不在電源開關。
#
#   ★ 單顆馬達故障不走這條路。那代表手臂正在掉，越快接住越好，
#     仍然維持原本的自動重新致能。兩者用「同時失去回授的馬達比例」區分。

# ⚠⚠ 關於軟體緊急停止（STATE_ESTOP）⚠⚠
#
#   這是「軟體停止」，不是安全等級的緊急停止。它依賴：CPU 沒當、Python 沒卡、
#   CAN 匯流排還通、馬達還聽指令。任何一個環節壞掉，它就沒有作用。
#
#   → 它的定位是「讓現場的人有時間去按實體 E-STOP」，不是取代實體 E-STOP。
#   → 動作是「用完整 PD 撐在原地」而不是「切扭矩」。切扭矩會讓手臂直接落下，
#     那是比繼續動更危險的失效模式。
#   → 真正要斷電、要讓馬達卸力，必須靠實體 E-STOP 切電源。


class DualArmBridge(Node):

    def __init__(self, enable_gui=False):
        super().__init__('dual_arm_bridge')
        self.enable_gui = enable_gui

        # ---- 決定左右各是哪條 CAN ----
        # canN 的編號是 Linux 依 USB probe 順序給的，插拔順序或開機時序一變就會
        # 對調 —— 症狀是「動 leader 右手，follower 左手在動」。所以優先查
        # identify_hardware 的對應表（綁裝置序號），解不開才退回寫死的編號。
        left_iface, right_iface = LEFT_CAN_INTERFACE, RIGHT_CAN_INTERFACE
        env_l = os.environ.get('OPENARM_CAN_LEFT')
        env_r = os.environ.get('OPENARM_CAN_RIGHT')
        if env_l or env_r:
            # openarm_gui 會把它在步驟③ 帶起的介面直接傳進來，兩邊保證用同一組
            left_iface = env_l or left_iface
            right_iface = env_r or right_iface
            print(f"✓ CAN 介面由啟動者指定：左={left_iface}  右={right_iface}")
        else:
            try:
                from identify_hardware import resolve_can
                resolved, basis = resolve_can()
                if resolved:
                    left_iface, right_iface = resolved['left'], resolved['right']
                    print(f"✓ CAN 對應表：左={left_iface} (依據 {basis['left']})  "
                          f"右={right_iface} (依據 {basis['right']})")
                    if 'port' in basis.values():
                        print("  ⚠ 有一側是靠 USB 實體埠比對的，換孔或換電腦會失效。"
                              "跑 identify_hardware.py --check 看細節。")
                else:
                    print(f"ｉ 沒有可用的 CAN 對應表，使用預設 {left_iface}/{right_iface}")
                    print("  建議跑：python3 identify_hardware.py --assign")
            except Exception as e:
                print(f"ｉ 對應表解析略過（{e}），使用預設 {left_iface}/{right_iface}")

        ifaces = {'left': left_iface, 'right': right_iface}
        if ACTIVE_ARMS != ('left', 'right'):
            print(f"★ 單臂模式：只使用{'左' if ACTIVE_ARMS == ('left',) else '右'}臂"
                  f"（OPENARM_ARMS）")

        print("\n步驟 1: 自動設定 CAN 介面")
        print("-" * 70)
        for side in ACTIVE_ARMS:
            if not setup_can_interface(ifaces[side]):
                print(f"\n✗ {ifaces[side]} 設定失敗")
                sys.exit(1)

        print("=" * 70)
        print("步驟 2: 啟動 Bridge")
        print("-" * 70)

        buses = {}
        try:
            for side in ACTIVE_ARMS:
                buses[side] = can.interface.Bus(channel=ifaces[side], interface='socketcan')
            print("✓ CAN 介面已開啟")
        except Exception as e:
            print(f"✗ CAN 介面開啟失敗: {e}")
            for b in buses.values():
                try:
                    b.shutdown()
                except Exception:
                    pass
            raise

        self.left_iface, self.right_iface = left_iface, right_iface

        # 沒使用的那一側是 None；所有迴圈都走 self.arms，只有少數地方需要判斷
        self.left = ArmSide('left', 'L', buses['left'], ARM_JOINT_IDS) \
            if 'left' in buses else None
        self.right = ArmSide('right', 'R', buses['right'], ARM_JOINT_IDS) \
            if 'right' in buses else None
        self.arms = tuple(a for a in (self.left, self.right) if a is not None)

        for arm in self.arms:
            arm.init_motors(ifaces[arm.name])

        # 軟體極限（轉弧度）
        self.joint_limits_rad = {
            cid: (math.radians(lo), math.radians(hi))
            for cid, (lo, hi) in JOINT_LIMITS_DEG.items()
        }

        # 狀態機
        self.state = STATE_INIT
        self.init_done = False      # 是否曾取得完整回授（決定能不能安全出力）
        self.engage_time = 0.0
        self.last_command_time = 0.0
        self._lock = threading.Lock()
        self._running = True

        # 軟體緊急停止
        self.estop = False
        self.estop_reason = ''
        self.estop_time = 0.0

        # leader 送過來的「原始」角度（rad，未乘 scale、未夾限），只給 GUI 顯示用。
        # 診斷時很重要：能一眼分辨「leader 讀值就已經跳了」還是「bridge 這邊處理壞了」。
        self.leader_raw = {'left': {}, 'right': {}}

        # 夾爪狀態（僅 --gui 時訂閱，見下方；沒有資料就顯示 n/a）
        self.gripper_cmd_rad = {}     # 來自 /gripper_command（leader 原始值）
        self.gripper_state_rad = {}   # 來自 /follower_gripper_state（實測）
        self.gripper_diag = {}        # 來自 /follower_gripper_diag（溫度/電流/錯誤）
        self.gripper_cmd_time = 0.0
        self.gripper_state_time = 0.0

        # 節流用的計時器
        self._next_state_pub = 0.0
        self._last_match_hint = 0.0
        self._last_tx_report = 0.0

        # --- ROS 介面 ---
        # depth=1 + BEST_EFFORT：executor 若短暫卡住，只保留最新一筆指令，
        # 不會囤 10 筆舊指令然後在恢復時爆發式重播（舊版卡頓的成因之一）。
        cmd_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.command_sub = self.create_subscription(
            JointState, '/arm_command', self.leader_command_callback, cmd_qos)

        self.left_state_pub = self.create_publisher(JointState, '/follower_left_state', 10)
        self.right_state_pub = self.create_publisher(JointState, '/follower_right_state', 10)
        self.left_command_pub = self.create_publisher(JointState, '/follower_left_command', 10)
        self.right_command_pub = self.create_publisher(JointState, '/follower_right_command', 10)

        # 夾爪狀態只在開 GUI 時才訂閱：/gripper_command 是 200Hz，平時掛著只是
        # 白白給 executor 增加負載（而 executor 爭用正是卡頓的成因之一）。
        if enable_gui:
            self.create_subscription(JointState, '/gripper_command',
                                     self._on_gripper_cmd, cmd_qos)
            self.create_subscription(JointState, '/follower_gripper_state',
                                     self._on_gripper_state, cmd_qos)
            self.create_subscription(JointState, '/follower_gripper_diag',
                                     self._on_gripper_diag, cmd_qos)

        # ---- 與 openarm_gui 的介面 ----
        # /follower_arm_diag：溫度、狀態碼、角度全部帶出去給 GUI 顯示。
        self.arm_diag_pub = self.create_publisher(JointState, '/follower_arm_diag', 10)
        self._next_diag_pub = 0.0

        # /estop 用 TRANSIENT_LOCAL：本節點若在緊急停止生效後才重啟，
        # 一上線就會立刻收到「現在是停止中」，而不是傻傻地以為一切正常。
        estop_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(Bool, '/estop', self._on_estop_msg, estop_qos)
        self.create_subscription(Bool, '/gui_heartbeat', self._on_heartbeat, 10)
        self.create_subscription(Empty, '/arm_recover', self._on_recover_msg, 10)
        self.last_heartbeat = 0.0
        self.heartbeat_seen = False

        # 斷電復歸
        self.needs_recovery = False
        self.power_loss_seen = False

        # 控制迴圈時序量測（「會不會遲緩」用數字回答，不用感覺）
        self._cycle_gaps = []
        self._cycle_works = []
        self._cycle_overruns = 0
        self._cycle_total = 0
        self._last_cycle_start = None

        # --- 控制執行緒 ---
        # 刻意不用 rclpy timer：timer 與同頻率的訂閱跑在同一個單執行緒 executor 上
        # 會互相搶 GIL 造成週期性卡頓（gripper_node.py 已經踩過同一個坑）。
        self._thread = threading.Thread(target=self._control_thread, daemon=True)
        self._thread.start()

        self._print_banner()

    def _print_banner(self):
        print("\n" + "=" * 70)
        print("Bridge 已啟動")
        print("=" * 70)
        print(f"訂閱          : /arm_command (J1-J7 交錯順序)")
        print(f"CAN 介面      : " + "  ".join(
            f"{'左' if a.name == 'left' else '右'}={self.left_iface if a.name == 'left' else self.right_iface}"
            for a in self.arms))
        print(f"控制頻率      : {CONTROL_RATE} Hz    狀態發布: {STATE_PUBLISH_RATE} Hz")
        print(f"PD 增益範例   : J1 Kp={FOLLOWER_GAINS[1][0]} Kd={FOLLOWER_GAINS[1][1]}")
        print(f"指令逾時      : {COMMAND_TIMEOUT}s → 鎖存目標並退回 HOLD")
        print(f"速度上限      : {MAX_JOINT_SPEED_DEG_S:.0f}°/s（接合期 {ENGAGE_SPEED_DEG_S:.0f}°/s）")
        if REQUIRE_POSITION_MATCH:
            print(f"接合條件      : 全關節對位誤差 < {ENGAGE_MATCH_TOL_DEG:.0f}°")
        else:
            print("接合條件      : 無（REQUIRE_POSITION_MATCH=False）")
        print("夾爪          : 由 gripper_node.py 負責，不在本節點")
        if self.enable_gui:
            print("除錯 GUI      : 已啟用（含軟體緊急停止；不能取代實體 E-STOP）")
        print("=" * 70)
        print("\n目前狀態：INIT —— 等待馬達回授...\n")

    # ------------------------------------------------------------------
    # Leader 指令（executor 執行緒）
    # ------------------------------------------------------------------

    def leader_command_callback(self, msg):
        try:
            self._leader_command_body(msg)
        except Exception as e:
            n = getattr(self, '_cb_err', 0) + 1
            self._cb_err = n
            if n <= 5 or n % 200 == 0:
                self.get_logger().warn(f'leader callback 例外（已忽略）#{n}: {e}')

    def _leader_command_body(self, msg):
        # /arm_command：J1-J7，14 關節，交錯順序 [L1,R1,...,L7,R7]
        if len(msg.position) < 14:
            return

        left_pos = [msg.position[i] for i in range(0, 14, 2)]
        right_pos = [msg.position[i] for i in range(1, 14, 2)]

        left_targets, right_targets = {}, {}
        for can_id in ARM_JOINT_IDS:
            cfg = FOLLOWER_ARM_CONFIG.get(can_id)
            if not cfg or not cfg[1]:
                continue
            scale = JOINT_MAPPING_SCALE.get(can_id, 1.0)
            if self.left is not None:
                left_targets[can_id] = self._clamp(
                    can_id, left_pos[can_id - 1] * scale, self.left)
            if self.right is not None:
                right_targets[can_id] = self._clamp(
                    can_id, right_pos[can_id - 1] * scale, self.right)

        # callback 只更新「leader 想要的目標」；濾波、斜率限制、實際下發
        # 全部留給控制執行緒，確保它們以固定週期執行（速度計算才有意義）。
        with self._lock:
            if self.left is not None:
                self.left.leader_targets = left_targets
            if self.right is not None:
                self.right.leader_targets = right_targets
            if self.enable_gui:
                self.leader_raw['left'] = {
                    cid: left_pos[cid - 1] for cid in ARM_JOINT_IDS}
                self.leader_raw['right'] = {
                    cid: right_pos[cid - 1] for cid in ARM_JOINT_IDS}
            self.last_command_time = time.monotonic()

    # ---- 夾爪 topic（只在 --gui 時訂閱，純顯示用，不影響控制）----

    def _on_gripper_cmd(self, msg):
        with self._lock:
            self.gripper_cmd_rad = dict(zip(msg.name, msg.position))
            self.gripper_cmd_time = time.monotonic()

    def _on_gripper_state(self, msg):
        with self._lock:
            self.gripper_state_rad = dict(zip(msg.name, msg.position))
            self.gripper_state_time = time.monotonic()

    def _on_gripper_diag(self, msg):
        with self._lock:
            self.gripper_diag = dict(zip(msg.name, msg.position))

    # ---- 與 openarm_gui 的介面 ----

    def _on_estop_msg(self, msg):
        if msg.data:
            if not self.is_estopped():
                self.trigger_estop(reason='收到 /estop（GUI 或其他節點觸發）')
        else:
            if self.is_estopped():
                self.clear_estop()
                self.get_logger().warn('收到 /estop=false，緊急停止已解除')

    def _on_heartbeat(self, _msg):
        self.last_heartbeat = time.monotonic()
        self.heartbeat_seen = True

    def _on_recover_msg(self, _msg):
        self.recover_arm()

    def recover_arm(self):
        """人為復歸：確認手已離開後，把馬達致能並鎖在當前實際位置。

        關鍵是「先貼齊當前位置再致能」。斷電期間手臂被搬動過，舊目標已經
        完全不適用；若先致能再送舊目標，就是一次高速甩動。
        """
        if not self.needs_recovery:
            self.get_logger().info('目前不需要復歸')
            return False

        now = time.monotonic()
        fresh = [m for arm in self.arms for m in arm.motors.values() if m.is_fresh(now)]
        if not fresh:
            self.get_logger().error('✗ 沒有任何馬達回授，無法復歸（電源是否已送上？）')
            return False

        for arm in self.arms:
            for can_id, motor in arm.motors.items():
                arm.targets[can_id] = motor.pos
                arm.filters[can_id].reset(motor.pos)
                arm.slew[can_id].reset(motor.pos)
                motor.enable_tries = 0
                motor.last_enable_try = 0.0
                motor.enable()

        self.needs_recovery = False
        self.power_loss_seen = False
        self.init_done = True
        self.state = STATE_ESTOP if self.is_estopped() else STATE_HOLD
        self.get_logger().warn(
            f'✓ 已復歸：馬達致能並鎖在當前姿態 → {self.state}')
        self._print_current_pose()
        return True

    def _check_heartbeat(self, now):
        """GUI 曾經在線、之後心跳斷了 → 退回 HOLD。

        這跟 /estop 是兩件事：心跳失聯代表「監控端不見了」，可能只是 GUI 被關掉，
        所以進 HOLD（之後可自動恢復）；/estop 代表「有人判斷情況危險」，進 ESTOP
        並且必須人為解除。

        GUI 從來沒上線過就不管 —— 直接用 CLI 跑 bridge 是完全合法的用法。
        """
        if not self.heartbeat_seen or self.state != STATE_ENGAGED:
            return
        age = now - self.last_heartbeat
        if age > HEARTBEAT_TIMEOUT:
            self._enter_hold(now, reason=f'GUI 心跳中斷 {age:.1f}s（監控端已離線）')
            self.heartbeat_seen = False   # 避免每個 cycle 重複觸發

    def _publish_arm_diag(self, now):
        """把溫度、狀態碼、角度發給 GUI。純量塞進 JointState 的 name/position。"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        names, values = [], []
        with self._lock:
            leader_targets = {arm.name: dict(arm.leader_targets) for arm in self.arms}
        for arm in self.arms:
            for can_id in sorted(arm.motors):
                m = arm.motors[can_id]
                p = f'{arm.tag}{can_id}_'
                # 對位差值：leader 目標與目前保持目標的差。GUI 拿它直接顯示
                # 「還差幾度」，不必去 log 裡翻 bridge 的文字輸出。
                want = leader_targets.get(arm.name, {}).get(can_id)
                mm = math.degrees(want - arm.targets.get(can_id, 0.0)) \
                    if want is not None else 999.0
                # ★ 狀態碼必須反映「新鮮度」。斷電時馬達不會回授，m.status 會
                #   停在斷電前的最後一個值（通常是 1=致能），如果照抄出去，
                #   GUI 會在整條手臂已經沒電的情況下顯示「14/14 正常」。
                #   -2 = 無回授，讓監控端立刻看見。
                st = float(m.status) if m.status is not None else -1.0
                if not m.is_fresh(now):
                    st = -2.0
                names += [p + 'pos', p + 'tgt', p + 'tmos', p + 'trot', p + 'st', p + 'mm']
                values += [
                    math.degrees(m.pos),
                    math.degrees(arm.targets.get(can_id, 0.0)),
                    float(m.temp_mos),
                    float(m.temp_rotor),
                    st,
                    mm,
                ]

        with self._lock:
            cmd_age = now - self.last_command_time if self.last_command_time else 99.0
            estop = self.estop
        state_code = {STATE_INIT: 0, STATE_HOLD: 1, STATE_ENGAGED: 2,
                      STATE_ESTOP: 3, STATE_RECOVER: 4}.get(self.state, -1)

        drops = {'L': 0.0, 'R': 0.0}
        for arm in self.arms:
            d = sum(m.tx_drops_all for m in arm.motors.values())
            t = sum(m.tx_total_all for m in arm.motors.values())
            drops[arm.tag] = 100.0 * d / t if t else 0.0

        cyc = self.cycle_stats(1.0 / CONTROL_RATE)
        names += ['state', 'init_done', 'estop', 'cmd_age_ms',
                  'L_txdrop_pct', 'R_txdrop_pct', 'needs_recovery',
                  'match_tol_deg', 'match_required',
                  'loop_hz', 'loop_worst_ms', 'loop_work_ms', 'loop_overrun_pct',
                  'loop_target_hz', 'arm_left', 'arm_right']
        values += [float(state_code),
                   1.0 if self.init_done else 0.0,
                   1.0 if estop else 0.0,
                   cmd_age * 1000.0,
                   drops['L'], drops['R'],
                   1.0 if self.needs_recovery else 0.0,
                   float(ENGAGE_MATCH_TOL_DEG),
                   1.0 if REQUIRE_POSITION_MATCH else 0.0,
                   cyc['hz'], cyc['worst_gap_ms'], cyc['work_ms'],
                   cyc['overrun_pct'], float(CONTROL_RATE),
                   1.0 if self.left is not None else 0.0,
                   1.0 if self.right is not None else 0.0]

        msg.name = names
        msg.position = values
        self.arm_diag_pub.publish(msg)

    def _clamp(self, can_id, value, arm):
        """軟體角度極限：超過範圍就夾在極限值（停在原地、不下落）。"""
        if not ENABLE_JOINT_LIMITS or can_id not in self.joint_limits_rad:
            return value
        lo, hi = self.joint_limits_rad[can_id]
        clamped = min(max(value, lo), hi)
        hit = (clamped != value)
        if hit and not arm.at_limit[can_id]:
            edge = '下限' if value < lo else '上限'
            self.get_logger().warn(
                f'{arm.tag}臂 J{can_id} 觸及{edge} ({math.degrees(clamped):.1f}°)，停在原地')
        arm.at_limit[can_id] = hit
        return clamped

    # ------------------------------------------------------------------
    # 控制執行緒
    # ------------------------------------------------------------------

    def _raise_thread_priority(self):
        """把控制執行緒提升到即時排程，避免被相機解碼之類的負載排擠。

        為什麼需要：bridge 已經是獨立行程（不跟夾爪搶 GIL），但 Orin 的核心
        數有限，錄製時三路相機解碼是 CPU 大戶。一般排程下，控制迴圈可能被
        延後幾毫秒才輪到 —— 表現出來就是「手臂偶爾遲緩一下」。

        sched_setscheduler(0, ...) 的 0 代表「呼叫端執行緒」，所以在控制執行緒
        裡呼叫就只會影響它自己，不會把整個行程變成 RT。

        ⚠ SCHED_FIFO 的執行緒若陷入不睡覺的迴圈會吃死一顆核心。本迴圈每圈
          都有 time.sleep，而且優先權刻意設得不高（20，遠低於核心執行緒），
          真的出事還搶得回來。不想要就把 CONTROL_THREAD_RT_PRIORITY 設成 0。
        """
        if CONTROL_THREAD_RT_PRIORITY <= 0:
            return
        try:
            param = os.sched_param(CONTROL_THREAD_RT_PRIORITY)
            os.sched_setscheduler(0, os.SCHED_FIFO, param)
            self.get_logger().info(
                f'控制執行緒已設為 SCHED_FIFO 優先權 {CONTROL_THREAD_RT_PRIORITY}')
            return
        except Exception as e:
            first = e
        try:
            os.nice(-10)
            self.get_logger().warn(
                f'無法設定即時排程（{first}），改用 nice -10')
        except Exception:
            self.get_logger().warn(
                f'無法提升控制執行緒優先權（{first}）。'
                f'錄製時若出現卡頓，用 chrt -f 20 啟動 bridge，'
                f'或確認容器有 --privileged。')

    def _control_thread(self):
        self._raise_thread_priority()
        period = 1.0 / CONTROL_RATE
        next_t = time.monotonic()
        while self._running and rclpy.ok():
            cycle_start = time.monotonic()
            try:
                self._control_cycle(cycle_start)
            except Exception as e:
                n = getattr(self, '_loop_err', 0) + 1
                self._loop_err = n
                if n <= 5 or n % 200 == 0:
                    self.get_logger().error(f'control loop 例外（迴圈繼續）#{n}: {e}')
            self._record_cycle(cycle_start, time.monotonic(), period)
            next_t += period
            now = time.monotonic()
            if next_t > now:
                time.sleep(next_t - now)
            else:
                next_t = now  # 落後就重新對齊，不追趕（避免補償性爆發）

    def _record_cycle(self, start, end, period):
        """量測實際週期與工作時間。

        「手臂會不會遲緩」不該用感覺判斷 —— 這裡直接記下來，經由
        /follower_arm_diag 送到 GUI 顯示。看得到數字才知道調整有沒有效。
        """
        work = end - start
        if self._last_cycle_start is not None:
            gap = start - self._last_cycle_start
            self._cycle_gaps.append(gap)
            if gap > period * 1.5:
                self._cycle_overruns += 1
        self._last_cycle_start = start
        self._cycle_works.append(work)
        if len(self._cycle_gaps) > 500:
            del self._cycle_gaps[:-500]
            del self._cycle_works[:-500]
        self._cycle_total += 1

    def cycle_stats(self, period):
        gaps = list(self._cycle_gaps)
        works = list(self._cycle_works)
        if not gaps:
            return {'hz': 0.0, 'worst_gap_ms': 0.0, 'work_ms': 0.0, 'overrun_pct': 0.0}
        return {
            'hz': len(gaps) / sum(gaps) if sum(gaps) else 0.0,
            'worst_gap_ms': max(gaps) * 1000.0,
            'work_ms': (sum(works) / len(works)) * 1000.0,
            'overrun_pct': 100.0 * self._cycle_overruns / max(1, self._cycle_total),
        }

    def _control_cycle(self, now):
        self._read_feedback(now)
        self._check_motor_health(now)
        self._check_heartbeat(now)
        self._update_state(now)
        self._drive(now)
        if now >= self._next_state_pub:
            self._next_state_pub = now + 1.0 / STATE_PUBLISH_RATE
            self._publish_states()
        if now >= self._next_diag_pub:
            self._next_diag_pub = now + 1.0 / DIAG_PUBLISH_RATE
            self._publish_arm_diag(now)
        self._report_tx_health(now)

    # ---------- 回授 ----------

    def _read_feedback(self, now):
        for arm in self.arms:
            for _ in range(MAX_RX_PER_CYCLE):
                try:
                    msg = arm.bus.recv(timeout=0.0)
                except Exception:
                    # 舊版用裸 except 包住整個 while，一次錯誤就靜默吞掉整輪回授。
                    arm.rx_errors += 1
                    break
                if msg is None:
                    break
                can_id = msg.arbitration_id - FEEDBACK_ID_OFFSET
                motor = arm.motors.get(can_id)
                if motor is not None and msg.arbitration_id >= FEEDBACK_ID_OFFSET:
                    motor.parse_feedback(msg, now)

    # ---------- 健康監看 ----------

    def _check_motor_health(self, now):
        """偵測失能/故障/過溫/追隨誤差。任一馬達故障 → 強制退回 HOLD。"""
        fault_found = False

        # ---- 先判斷是「單顆故障」還是「整條匯流排斷電」----
        # 這個區分決定了要自動接住（單顆掉了，手臂正在落下）還是等人為復歸
        # （斷電了，現場的人多半正用手扶著手臂）。
        known = [m for arm in self.arms for m in arm.motors.values() if m.fb_count > 0]
        if known:
            dead = [m for m in known if not m.is_fresh(now)]
            ratio = len(dead) / len(known)
            if ratio >= POWER_LOSS_RATIO:
                if not self.power_loss_seen:
                    self.power_loss_seen = True
                    self.get_logger().error(
                        f'⚡ {len(dead)}/{len(known)} 顆馬達同時失去回授 —— '
                        f'研判為電源中斷（實體 E-STOP？）。'
                        f'送電後將等待人為復歸，不會自動致能。')
            elif ratio == 0.0 and self.power_loss_seen and not self.needs_recovery:
                # 全部回來了但還沒判定 needs_recovery（例如全部都還是致能狀態）
                self.power_loss_seen = False
                self.get_logger().warn('全部馬達回授已恢復，且仍在致能狀態')

        for arm in self.arms:
            for can_id, motor in arm.motors.items():
                # --- 回授中斷 ---
                if motor.fb_count > 0 and not motor.is_fresh(now):
                    self._warn_throttled(
                        f'fbdead_{arm.tag}{can_id}',
                        f'{arm.tag}臂 J{can_id} 已 {now - motor.last_fb_time:.1f}s 無回授'
                        f'（線路鬆脫或馬達斷電？）', now, 2.0)
                    continue

                if motor.status is None:
                    continue

                # --- 馬達自我失能 / 故障 ---
                if not motor.is_driving():
                    fault_found = True
                    self._handle_motor_fault(arm, can_id, motor, now)
                    continue

                # 恢復正常 → 重置重試計數
                if motor.enable_tries:
                    self.get_logger().warn(
                        f'✓ {arm.tag}臂 J{can_id} 已重新致能成功')
                    motor.enable_tries = 0

                # --- 溫度 ---
                t = max(motor.temp_mos, motor.temp_rotor)
                if t >= TEMP_CRITICAL_C:
                    self._warn_throttled(
                        f'temp_{arm.tag}{can_id}',
                        f'🔥 {arm.tag}臂 J{can_id} 溫度 {t}°C（MOS {motor.temp_mos} / '
                        f'線圈 {motor.temp_rotor}）—— 即將自我保護關斷，請立刻停機降溫',
                        now, 5.0, level='error')
                elif t >= TEMP_WARN_C:
                    self._warn_throttled(
                        f'temp_{arm.tag}{can_id}',
                        f'{arm.tag}臂 J{can_id} 溫度偏高 {t}°C', now, 15.0)

                # --- 追隨誤差 ---
                err = abs(arm.targets.get(can_id, motor.pos) - motor.pos)
                if err > math.radians(TRACKING_ERROR_WARN_DEG):
                    if motor.tracking_bad_since is None:
                        motor.tracking_bad_since = now
                    elif now - motor.tracking_bad_since > TRACKING_ERROR_WARN_S:
                        self._warn_throttled(
                            f'track_{arm.tag}{can_id}',
                            f'{arm.tag}臂 J{can_id} 追隨誤差 {math.degrees(err):.1f}° '
                            f'持續 {now - motor.tracking_bad_since:.1f}s'
                            f'（堵轉、負載過重，或 Kp 不足以抗重力）', now, 3.0)
                else:
                    motor.tracking_bad_since = None

        if fault_found and self.state == STATE_ENGAGED:
            # 馬達失能期間手臂可能已經掉下去了，絕不能直接接回 leader 目標。
            self._enter_hold(now, reason='馬達故障')

    def _handle_motor_fault(self, arm, can_id, motor, now):
        text = motor.status_text()

        # ★ 斷電復電後的失能：不自動致能，等現場的人按「復歸手臂」。
        #   理由見 STATE_RECOVER 的說明 —— 手臂癱軟時人多半正扶著它，
        #   自動致能會讓它在人手上突然變成剛體。
        if self.power_loss_seen or self.estop:
            if not self.needs_recovery:
                self.needs_recovery = True
                self.get_logger().error('=' * 60)
                self.get_logger().error(
                    '⚠ 馬達已送電但處於失能狀態，且先前偵測到斷電或緊急停止。')
                self.get_logger().error(
                    '  手臂目前只有阻尼、可以徒手移動，不會自動變硬。')
                self.get_logger().error(
                    '  確認手已離開手臂後，在 GUI 按「復歸手臂」（或送 /arm_recover）。')
                self.get_logger().error('=' * 60)
            return

        thermal = motor.status in DM_STATUS_THERMAL
        max_tries = 1 if thermal else MOTOR_REENABLE_MAX_TRIES

        if motor.enable_tries == 0:
            hint = ''
            if motor.status == 0x9:
                hint = ('  ← 欠壓！若這與夾爪夾緊同時發生，就是電源軌壓降：'
                        '請降低夾爪電流上限或分離電源')
            elif motor.status == 0xA:
                hint = '  ← 過流（撞擊或堵轉）'
            elif motor.status == 0xE:
                hint = '  ← 過載（持續超出扭矩能力）'
            self.get_logger().error(
                f'⚠ {arm.tag}臂 J{can_id} 馬達狀態「{text}」—— 已停止出力{hint}')

        if motor.enable_tries >= max_tries:
            self._warn_throttled(
                f'giveup_{arm.tag}{can_id}',
                f'✗ {arm.tag}臂 J{can_id} 「{text}」重試 {motor.enable_tries} 次仍失敗，'
                f'停止自動復歸' + ('（過溫必須等冷卻）' if thermal else '（請檢查電源與接線）'),
                now, 10.0, level='error')
            return

        if now - motor.last_enable_try < MOTOR_REENABLE_INTERVAL:
            return

        motor.last_enable_try = now
        motor.enable_tries += 1
        # 先把目標貼齊當前位置再致能，否則致能瞬間會用完整 Kp 去追一個舊目標 → 暴衝
        arm.targets[can_id] = motor.pos
        arm.filters[can_id].reset(motor.pos)
        arm.slew[can_id].reset(motor.pos)
        motor.enable()
        self.get_logger().warn(
            f'{arm.tag}臂 J{can_id} 嘗試重新致能 ({motor.enable_tries}/{max_tries})，'
            f'目標貼齊 {math.degrees(motor.pos):.1f}°')

    # ---------- 狀態機 ----------

    def _update_state(self, now):
        with self._lock:
            cmd_fresh = (now - self.last_command_time) < COMMAND_TIMEOUT
            estop = self.estop

        # 等待人為復歸的位階最高：連 ESTOP 都要讓位，因為此時馬達根本沒致能，
        # 「撐住原地」是做不到的事，顯示成 ESTOP 會給人錯誤的安全感。
        if self.needs_recovery:
            self.state = STATE_RECOVER
            return

        # ESTOP 優先於一切。目標已在 trigger_estop() 鎖存，這裡什麼都不做，
        # 讓 _drive() 持續用完整 PD 把手臂撐在原地。
        # 注意：故障復歸（_check_motor_health）在 ESTOP 期間仍然作用 ——
        # 現場按下實體 E-STOP 斷電後再送電，馬達會是失能狀態，此時自動
        # 重新致能並貼齊「當下的實際位置」，手臂才不會一直癱著。
        if estop:
            self.state = STATE_ESTOP
            return
        if self.state == STATE_ESTOP:
            # 剛解除 → 一律回 HOLD，重新走對位流程才能接合
            self.state = STATE_HOLD if self._any_fresh(now) else STATE_INIT
            for arm in self.arms:
                arm.snapshot_to_current()
            self.get_logger().warn('緊急停止已解除 → HOLD（需重新對位才會接合）')
            return

        if self.state == STATE_INIT:
            online = [m for arm in self.arms for m in arm.motors.values()]
            if online and all(m.fb_count > 0 for m in online):
                for arm in self.arms:
                    arm.snapshot_to_current()
                self.state = STATE_HOLD
                self.init_done = True
                self.get_logger().info(
                    '✓ 已取得全部馬達回授 → HOLD（撐住當前姿態）')
                self._print_current_pose()
            return

        if self.state == STATE_HOLD:
            if cmd_fresh and self._can_engage(now):
                self.state = STATE_ENGAGED
                self.engage_time = now
                # 從當前保持位置開始平滑收斂，不從 leader 位置硬跳
                for arm in self.arms:
                    for can_id in arm.motors:
                        arm.slew[can_id].reset(arm.targets[can_id])
                        arm.filters[can_id].reset(arm.targets[can_id])
                self.get_logger().info('▶ 已接合 → ENGAGED（開始跟隨 leader）')
            return

        if self.state == STATE_ENGAGED and not cmd_fresh:
            self._enter_hold(now, reason=f'leader 指令逾時 >{COMMAND_TIMEOUT}s')

    def _any_fresh(self, now):
        return any(m.is_fresh(now) for arm in self.arms for m in arm.motors.values())

    # ---------- 軟體緊急停止 ----------

    def trigger_estop(self, reason='手動觸發'):
        """立即把目標鎖存在「當下實際位置」，並鎖住狀態機。

        鎖存 motor.pos 而不是當前指令目標，是刻意的：
          - 鎖 motor.pos → 位置誤差歸零，同時 kd 項對著 v_des=0 產生制動力矩，
            手臂會被主動煞停在原地。
          - 鎖當前指令目標 → 目標還在手臂前方，手臂會「繼續走完」才停。
        """
        now = time.monotonic()
        for arm in self.arms:
            for can_id, motor in arm.motors.items():
                if motor.is_fresh(now):
                    arm.targets[can_id] = motor.pos
                arm.filters[can_id].reset(arm.targets[can_id])
                arm.slew[can_id].reset(arm.targets[can_id])
        with self._lock:
            self.estop = True
            self.estop_reason = reason
            self.estop_time = now
        self.get_logger().error('=' * 60)
        self.get_logger().error(f'🛑 軟體緊急停止：{reason}')
        self.get_logger().error('   手臂已鎖在當前位置。這不是安全等級的停止 ——')
        self.get_logger().error('   若情況危險，請立刻按下現場的實體 E-STOP 斷電。')
        self.get_logger().error('=' * 60)

    def clear_estop(self):
        with self._lock:
            if not self.estop:
                return False
            self.estop = False
            self.estop_reason = ''
        return True

    def is_estopped(self):
        with self._lock:
            return self.estop

    def _enter_hold(self, now, reason):
        """退回 HOLD。★ 目標鎖存在當下的值、之後完全不再更新。

        舊版是 target = motor.pos 且每個 cycle 重做一次 —— 那會讓目標一路
        跟著重力下垂的實際位置走，形成漸進崩塌（手臂「像斷電一樣」落到桌上）。
        這裡什麼都不做才是正確的：馬達內部 PD 會撐住鎖存的目標。
        """
        if self.state in (STATE_ESTOP, STATE_RECOVER):
            return  # ESTOP / RECOVER 位階最高，不被任何理由降級
        self.state = STATE_HOLD
        self.get_logger().error(
            f'■ {reason} → HOLD（目標已鎖存，馬達持續撐住當前姿態）')
        if REQUIRE_POSITION_MATCH:
            self.get_logger().warn(
                '  恢復跟隨前，請把 leader 移回接近 follower 的姿態')

    def _can_engage(self, now):
        if not REQUIRE_POSITION_MATCH:
            return True
        bad = self._mismatched_joints()
        if not bad:
            return True
        if now - self._last_match_hint > 1.0:
            self._last_match_hint = now
            detail = '  '.join(f'{tag}J{cid}:{d:+.0f}°' for tag, cid, d in bad[:6])
            self.get_logger().warn(
                f'等待對位（容差 {ENGAGE_MATCH_TOL_DEG:.0f}°）—— 尚未對齊: {detail}')
        return False

    def _mismatched_joints(self):
        """回傳 [(臂, 關節, leader 減 follower 的度數差)]，全部對齊時為空。"""
        tol = math.radians(ENGAGE_MATCH_TOL_DEG)
        out = []
        with self._lock:
            snapshots = [(arm, dict(arm.leader_targets)) for arm in self.arms]
        for arm, leader in snapshots:
            if not leader:
                # 還沒收到任何 leader 目標 → 視為未對位
                return [(arm.tag, 0, 0.0)]
            for can_id, want in leader.items():
                held = arm.targets.get(can_id)
                if held is None:
                    continue
                if abs(want - held) > tol:
                    out.append((arm.tag, can_id, math.degrees(want - held)))
        return out

    # ---------- 下發 ----------

    def _drive(self, now):
        # ★ 還沒完成 INIT 就出力是絕對禁止的：此時 targets 全是 0.0，用完整 Kp
        #   送出去等於命令每個關節立刻甩到 0 度。ESTOP 也適用同一條規則 ——
        #   在拿到真實位置之前，「撐住」根本無從談起，只能先阻尼。
        #   RECOVER 同理，而且是刻意維持可徒手移動的狀態直到人按下復歸。
        if self.state in (STATE_INIT, STATE_RECOVER) or not self.init_done:
            # 純阻尼（kp=0）：既不會把手臂甩向任何目標，又能誘出回授幀
            # （DM 馬達只在收到 MIT 指令時才回傳狀態）。
            for arm in self.arms:
                for can_id, motor in arm.motors.items():
                    kd = min(FOLLOWER_GAINS.get(can_id, (5, 1.0))[1], 0.5)
                    motor.send_command(motor.pos, 0.0, 0.0, kd, 0.0)
            return

        if self.state == STATE_ENGAGED:
            # 接合後前 ENGAGE_RAMP_S 秒用低速上限緩慢收斂
            ramping = (now - self.engage_time) < ENGAGE_RAMP_S
            with self._lock:
                leader_snapshot = [(arm, dict(arm.leader_targets)) for arm in self.arms]
            for arm, leader in leader_snapshot:
                for can_id in arm.motors:
                    want = leader.get(can_id)
                    if want is None:
                        continue
                    want = arm.filters[can_id].update(want)
                    speed = ENGAGE_SPEED_DEG_S if ramping else \
                        JOINT_SPEED_OVERRIDE_DEG_S.get(can_id, MAX_JOINT_SPEED_DEG_S)
                    max_step = math.radians(speed) / CONTROL_RATE
                    arm.targets[can_id] = arm.slew[can_id].update(want, max_step)

        # STATE_HOLD / STATE_ESTOP：targets 保持鎖存值，這裡刻意不做任何更新，
        # 下面照樣用完整 PD 送出去 —— 撐住不動，而不是卸力落下。

        for arm in self.arms:
            for can_id, motor in arm.motors.items():
                kp, kd = FOLLOWER_GAINS.get(can_id, (5, 1.0))
                motor.send_command(arm.targets[can_id], 0.0, kp, kd, 0.0)

    # ---------- 發布 ----------

    def _publish_states(self):
        stamp = self.get_clock().now().to_msg()
        for arm, state_pub, cmd_pub in (
                (self.left, self.left_state_pub, self.left_command_pub),
                (self.right, self.right_state_pub, self.right_command_pub)):
            if arm is None:
                continue

            names = [f'follower_{arm.name}_joint{i}' for i in range(1, 9)]

            state = JointState()
            state.header.stamp = stamp
            state.name = names
            # J8（夾爪）不由本節點管理，固定補 0；真實值在 /follower_gripper_state
            state.position = [float(arm.motors[i].pos) if i in arm.motors else 0.0
                              for i in range(1, 9)]
            state.velocity = [float(arm.motors[i].vel) if i in arm.motors else 0.0
                              for i in range(1, 9)]
            state.effort = [float(arm.motors[i].torque) if i in arm.motors else 0.0
                            for i in range(1, 9)]
            state_pub.publish(state)

            cmd = JointState()
            cmd.header.stamp = stamp
            cmd.name = names
            cmd.position = [float(arm.targets.get(i, 0.0)) for i in range(1, 9)]
            cmd_pub.publish(cmd)

    # ---------- 給 GUI 的唯讀快照 ----------

    def snapshot(self):
        """回傳一份純資料的狀態快照（全部已轉成「度」）。

        GUI 執行緒只讀這個，絕不直接碰 motor 物件或狀態機 —— 顯示層的任何
        錯誤都不可能影響控制迴圈。
        """
        now = time.monotonic()
        with self._lock:
            state = self.state
            estop = self.estop
            estop_reason = self.estop_reason
            cmd_age = now - self.last_command_time if self.last_command_time else None
            leader_raw = {k: dict(v) for k, v in self.leader_raw.items()}
            leader_targets = {arm.name: dict(arm.leader_targets) for arm in self.arms}
            grip_cmd = dict(self.gripper_cmd_rad)
            grip_state = dict(self.gripper_state_rad)
            grip_diag = dict(self.gripper_diag)
            grip_cmd_age = now - self.gripper_cmd_time if self.gripper_cmd_time else None
            grip_state_age = now - self.gripper_state_time if self.gripper_state_time else None

        arms = {}
        for arm in self.arms:
            joints = {}
            for can_id in sorted(arm.motors):
                m = arm.motors[can_id]
                target = arm.targets.get(can_id, 0.0)
                raw = leader_raw.get(arm.name, {}).get(can_id)
                want = leader_targets.get(arm.name, {}).get(can_id)
                joints[can_id] = {
                    'leader_raw_deg': math.degrees(raw) if raw is not None else None,
                    'leader_scaled_deg': math.degrees(want) if want is not None else None,
                    'target_deg': math.degrees(target),
                    'pos_deg': math.degrees(m.pos),
                    'error_deg': math.degrees(target - m.pos),
                    'vel_deg_s': math.degrees(m.vel),
                    'torque_nm': m.torque,
                    'temp_mos': m.temp_mos,
                    'temp_rotor': m.temp_rotor,
                    'status': m.status,
                    'status_text': m.status_text(),
                    'driving': m.is_driving(),
                    'fresh': m.is_fresh(now),
                    'fb_age': (now - m.last_fb_time) if m.fb_count else None,
                    'at_limit': arm.at_limit.get(can_id, False),
                    'enable_tries': m.enable_tries,
                    'scale': JOINT_MAPPING_SCALE.get(can_id, 1.0),
                    'limit_deg': JOINT_LIMITS_DEG.get(can_id),
                }
            drops = sum(m.tx_drops_all for m in arm.motors.values())
            total = sum(m.tx_total_all for m in arm.motors.values())
            arms[arm.name] = {
                'tag': arm.tag,
                'joints': joints,
                'tx_drop_pct': (100.0 * drops / total) if total else 0.0,
                'tx_drops': drops,
                'rx_errors': arm.rx_errors,
            }

        # 夾爪：/gripper_command 的 name 是 openarm_{side}_finger_joint1，
        # /follower_gripper_state 的 name 是 {side}_gripper。名稱對不上是正常的，
        # 前者是 leader 側關節名、後者是 follower 側。
        gripper = {}
        for side in ('left', 'right'):
            cmd = grip_cmd.get(f'openarm_{side}_finger_joint1')
            st = grip_state.get(f'{side}_gripper')
            gripper[side] = {
                'leader_deg': math.degrees(cmd) if cmd is not None else None,
                'follower_deg': math.degrees(st) if st is not None else None,
                'temp_c': grip_diag.get(f'{side}_temp_c'),
                'current_raw': grip_diag.get(f'{side}_current_raw'),
                'target_deg': grip_diag.get(f'{side}_target_deg'),
                'hw_error': grip_diag.get(f'{side}_hw_error'),
                'overcurrent': grip_diag.get(f'{side}_overcurrent'),
                'online': grip_diag.get(f'{side}_online'),
                'cmd_age': grip_cmd_age,
                'state_age': grip_state_age,
                'has_diag': bool(grip_diag),
            }

        return {
            'state': state,
            'init_done': self.init_done,
            'estop': estop,
            'estop_reason': estop_reason,
            'command_age': cmd_age,
            'command_timeout': COMMAND_TIMEOUT,
            'control_rate': CONTROL_RATE,
            'match_required': REQUIRE_POSITION_MATCH,
            'match_tol_deg': ENGAGE_MATCH_TOL_DEG,
            'mismatched': self._mismatched_joints() if state == STATE_HOLD else [],
            'temp_warn': TEMP_WARN_C,
            'temp_critical': TEMP_CRITICAL_C,
            'arms': arms,
            'gripper': gripper,
        }

    # ---------- 診斷輔助 ----------

    def _warn_throttled(self, key, message, now, interval, level='warn'):
        store = getattr(self, '_warn_times', None)
        if store is None:
            store = {}
            self._warn_times = store
        if now - store.get(key, -1e9) < interval:
            return
        store[key] = now
        (self.get_logger().error if level == 'error' else self.get_logger().warn)(message)

    def _report_tx_health(self, now):
        """CAN 送出掉包率：持續非零代表匯流排壅塞，應再降低 CONTROL_RATE。"""
        if now - self._last_tx_report < 10.0:
            return
        self._last_tx_report = now
        for arm in self.arms:
            drops = sum(m.tx_drops for m in arm.motors.values())
            total = sum(m.tx_total for m in arm.motors.values())
            if drops and total:
                self.get_logger().warn(
                    f'{arm.tag}臂 CAN 送出掉包 {drops}/{total} '
                    f'({100.0 * drops / total:.2f}%)，匯流排可能壅塞 '
                    f'→ 考慮降低 CONTROL_RATE')
            for m in arm.motors.values():
                m.tx_drops = 0
                m.tx_total = 0
            if arm.rx_errors:
                self.get_logger().warn(f'{arm.tag}臂 CAN 接收錯誤 {arm.rx_errors} 次')
                arm.rx_errors = 0

    def _print_current_pose(self):
        for arm in self.arms:
            vals = '  '.join(
                f'J{cid}:{math.degrees(m.pos):+6.1f}°'
                for cid, m in sorted(arm.motors.items()))
            print(f'  {arm.tag}臂  {vals}')
        print()

    # ---------- 收尾 ----------

    def shutdown(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

        print("\n" + "=" * 70)
        print("⚠ 程式即將結束：持續發送『保持當前位置』約 1 秒")
        print("★★ 請先用手扶住手臂！指令一旦停止，承重關節會因重力下落。")
        print("=" * 70)
        try:
            for _ in range(CONTROL_RATE):
                for arm in self.arms:
                    for can_id, motor in arm.motors.items():
                        kp, kd = FOLLOWER_GAINS.get(can_id, (5, 1.0))
                        motor.send_command(motor.pos, 0.0, kp, kd, 0.0)
                time.sleep(1.0 / CONTROL_RATE)
        except Exception as e:
            print(f"保持指令送出時發生錯誤: {e}")

        for arm in self.arms:
            try:
                arm.bus.shutdown()
            except Exception:
                pass


def _load_gui_class():
    """延遲匯入 GUI —— 不加 --gui 時完全不碰 tkinter，headless 環境照樣能跑。"""
    try:
        from openarm_teleop.bridge_gui import BridgeDebugGUI
    except ImportError:
        from bridge_gui import BridgeDebugGUI  # 直接執行本檔時的後備路徑
    return BridgeDebugGUI


def main(argv=None):
    ap = argparse.ArgumentParser(
        description='Leader→Follower 雙臂橋接（DAMIAO CAN / MIT 模式）')
    ap.add_argument('--gui', action='store_true',
                    help='開啟即時除錯 GUI（溫度 / 錯誤碼 / 角度 / 軟體緊急停止）')
    # ros2 run 會夾帶 --ros-args 等參數，用 parse_known_args 讓它們原樣傳給 rclpy
    args, ros_args = ap.parse_known_args(sys.argv[1:] if argv is None else argv)

    gui_cls = None
    if args.gui:
        # 在碰硬體之前先確認 GUI 起得來，免得手臂都致能了才發現沒有 DISPLAY
        try:
            gui_cls = _load_gui_class()
        except Exception as e:
            print(f"✗ 無法載入除錯 GUI：{e}")
            print("  （檢查 DISPLAY 是否有設、run.sh 是否掛了 /tmp/.X11-unix）")
            sys.exit(1)

    rclpy.init(args=ros_args)
    bridge = None
    executor = None
    spin_thread = None
    try:
        bridge = DualArmBridge(enable_gui=args.gui)
        executor = SingleThreadedExecutor()
        executor.add_node(bridge)

        if gui_cls is None:
            executor.spin()
        else:
            # tkinter 的 mainloop 必須在主執行緒，所以 executor 改跑背景執行緒。
            # 控制迴圈本來就有自己的執行緒，不受這兩者影響。
            spin_thread = threading.Thread(target=executor.spin, daemon=True)
            spin_thread.start()
            gui_cls(bridge).run()
            print("\nGUI 已關閉，bridge 一併結束。")
    except KeyboardInterrupt:
        print("\n關閉中...")
    except Exception as e:
        print(f"\n✗ 發生未預期例外，程式結束: {e}")
    finally:
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass
        if bridge is not None:
            bridge.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
