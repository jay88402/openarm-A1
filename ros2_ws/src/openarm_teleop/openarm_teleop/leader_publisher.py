#!/usr/bin/env python3
"""
Dual-Arm Leader → Isaac Sim 完整控制系統 V7
===========================================

雙手臂版本 - 支援 16 個馬達（左右各 8 個）

修復：
- J1 馬達掃描問題（增加延遲和重試）
- Linux 鍵盤輸入問題（修正非阻塞讀取）
- 雙手臂支援（16 馬達）

馬達配置（ID 1~16）：
┌─────────────────────────────────────────────────────────────┐
│  Motor ID │  Joint Name                    │  Type         │
├───────────┼────────────────────────────────┼───────────────┤
│  【左手臂】                                                  │
│  ID 1     │  openarm_left_joint1 (base)    │  MX-64        │
│  ID 3     │  openarm_left_joint2           │  MX-64        │
│  ID 5     │  openarm_left_joint3           │  MX-64        │
│  ID 7     │  openarm_left_joint4           │  MX-64        │
│  ID 9     │  openarm_left_joint5           │  MX-28        │
│  ID 11    │  openarm_left_joint6           │  MX-28        │
│  ID 13    │  openarm_left_joint7           │  MX-28        │
│  ID 15    │  openarm_left_finger_joint1    │  MX-28 Gripper│
│  【右手臂】                                                  │
│  ID 2     │  openarm_right_joint1 (base)   │  MX-64        │
│  ID 4     │  openarm_right_joint2          │  MX-64        │
│  ID 6     │  openarm_right_joint3          │  MX-64        │
│  ID 8     │  openarm_right_joint4          │  MX-64        │
│  ID 10    │  openarm_right_joint5          │  MX-28        │
│  ID 12    │  openarm_right_joint6          │  MX-28        │
│  ID 14    │  openarm_right_joint7          │  MX-28        │
│  ID 16    │  openarm_right_finger_joint1   │  MX-28 Gripper│
└───────────┴────────────────────────────────┴───────────────┘
"""

import time
import math
import sys
import os
import threading

# ========================================
# 設定區
# ========================================

PORT = '/dev/u2d2_leader'    # Linux
# PORT = 'COM3'          # Windows
BAUDRATE = 1000000
PROTOCOL = 1.0

ARM_COMMAND_TOPIC    = '/arm_command'     # J1-J7，14 關節，200Hz
GRIPPER_COMMAND_TOPIC = '/gripper_command'  # J8（夾爪），2 關節，50Hz
PUBLISH_RATE         = 200  # Hz（手臂，可調整：50/60/100/120）
GRIPPER_PUBLISH_RATE = 50   # Hz（夾爪，獨立頻率）

# ========================================
# 馬達配置 (ID 1~16, 左右手臂)
# ========================================

MOTOR_CONFIG = {
    # 左手臂 (奇數 ID)
    1:  {'name': 'L-J1 基座',    'joint': 'openarm_left_joint1',          'type': 'MX-64',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'left'},
    3:  {'name': 'L-J2 肩部',    'joint': 'openarm_left_joint2',          'type': 'MX-64',   'direction':  -1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'left'},
    5:  {'name': 'L-J3 上臂旋轉', 'joint': 'openarm_left_joint3',          'type': 'MX-64',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'left'},
    7:  {'name': 'L-J4 肘部',    'joint': 'openarm_left_joint4',          'type': 'MX-64',   'direction': -1, 'offset_deg': 0, 'limit_deg': (-175, 175), 'arm': 'left'},
    9:  {'name': 'L-J5 前臂旋轉', 'joint': 'openarm_left_joint5',          'type': 'MX-28',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'left'},
    11: {'name': 'L-J6 腕部俯仰', 'joint': 'openarm_left_joint6',          'type': 'MX-28',   'direction':  -1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'left'},
    13: {'name': 'L-J7 腕部旋轉', 'joint': 'openarm_left_joint7',          'type': 'MX-28',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'left'},
    15: {'name': 'L-J8 夾爪',    'joint': 'openarm_left_finger_joint1',   'type': 'MX-28',   'direction': -1, 'offset_deg': 0, 'limit_deg': (-60, 0),    'arm': 'left'},  # 實測: -53° ~ -2°

    
    # 右手臂 (偶數 ID)
    2:  {'name': 'R-J1 基座',    'joint': 'openarm_right_joint1',         'type': 'MX-64',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'right'},
    4:  {'name': 'R-J2 肩部',    'joint': 'openarm_right_joint2',         'type': 'MX-64',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'right'},
    6:  {'name': 'R-J3 上臂旋轉', 'joint': 'openarm_right_joint3',         'type': 'MX-64',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'right'},
    8:  {'name': 'R-J4 肘部',    'joint': 'openarm_right_joint4',         'type': 'MX-64',   'direction': -1, 'offset_deg': 0, 'limit_deg': (-175, 175), 'arm': 'right'},
    10: {'name': 'R-J5 前臂旋轉', 'joint': 'openarm_right_joint5',         'type': 'MX-28',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'right'},
    12: {'name': 'R-J6 腕部俯仰', 'joint': 'openarm_right_joint6',         'type': 'MX-28',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'right'},
    14: {'name': 'R-J7 腕部旋轉', 'joint': 'openarm_right_joint7',         'type': 'MX-28',   'direction':  1, 'offset_deg': 0, 'limit_deg': (-180, 180), 'arm': 'right'},
    16: {'name': 'R-J8 夾爪',    'joint': 'openarm_right_finger_joint1',  'type': 'MX-28',   'direction': -1, 'offset_deg': 0, 'limit_deg': (20, 90),    'arm': 'right'},  # 實測: +26° ~ +85°
}

# 馬達 ID 列表
LEFT_MOTOR_IDS = [1, 3, 5, 7, 9, 11, 13, 15]
RIGHT_MOTOR_IDS = [2, 4, 6, 8, 10, 12, 14, 16]
ALL_MOTOR_IDS = LEFT_MOTOR_IDS + RIGHT_MOTOR_IDS

LEFT_ARM_IDS = [1, 3, 5, 7, 9, 11, 13]
LEFT_GRIPPER_ID = 15
RIGHT_ARM_IDS = [2, 4, 6, 8, 10, 12, 14]
RIGHT_GRIPPER_ID = 16

# 是否啟用軟體限位
ENABLE_SOFT_LIMITS = False  # 關閉限位，測試真實角度範圍

# 重力補償 TL（左右手臂可能不同，根據實際情況調整）
TL_GRAVITY = {
    # 左手臂
    1: 60,  3: 140, 5: 30,  7: 80,
    9: 30, 11: 40, 13: 30, 15: 30,
    # 右手臂
    2: 60,  4: 140, 6: 30,  8: 80,
    10: 30, 12: 40, 14: 30, 16: 30,
}

# Dynamixel Control Table (Protocol 1.0)
ADDR_CW_ANGLE_LIMIT = 6      # 順時針角度限制 (2 bytes)
ADDR_CCW_ANGLE_LIMIT = 8     # 逆時針角度限制 (2 bytes)
ADDR_TORQUE_ENABLE = 24
ADDR_LED = 25
ADDR_CW_COMPLIANCE_MARGIN = 26
ADDR_CCW_COMPLIANCE_MARGIN = 27
ADDR_CW_COMPLIANCE_SLOPE = 28
ADDR_CCW_COMPLIANCE_SLOPE = 29
ADDR_GOAL_POSITION = 30
ADDR_TORQUE_LIMIT = 34
ADDR_PRESENT_POSITION = 36
ADDR_PRESENT_LOAD = 40

# ========================================
# 全域變數
# ========================================

port = None
packet = None
found_motors = []
group_bulk_read = None  # BulkRead：一次同步讀完所有馬達
read_ok = set()         # 最近一次讀取「實際成功」的馬達（區分真的 0° 與讀不到）

# ========================================
# 位置平滑濾波器（減少抖動）
# ========================================

class PositionSmoother:
    """
    低通濾波器，平滑位置變化減少抖動
    
    使用指數移動平均 (EMA)：
    smoothed = alpha * new_value + (1 - alpha) * old_value
    
    alpha 越小，越平滑但延遲越大
    alpha 越大，越靈敏但可能抖動
    
    ⚠️ 特別處理角度的 wrap-around（跨越 ±180° 邊界）
    """
    
    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.values = {}
    
    def update(self, motor_id, new_value):
        if motor_id not in self.values:
            self.values[motor_id] = new_value
            return new_value
        
        old_value = self.values[motor_id]
        
        # 計算角度差（處理 wrap-around）
        delta = new_value - old_value
        
        # 正規化 delta 到 -180~180
        while delta > 180:
            delta -= 360
        while delta < -180:
            delta += 360
        
        # 指數移動平均（用 delta 而非絕對值）
        smoothed = old_value + self.alpha * delta
        
        # 正規化結果到 -180~180
        smoothed = normalize_angle(smoothed)
        
        self.values[motor_id] = smoothed
        return smoothed
    
    def set_alpha(self, alpha):
        """調整平滑係數 (0.1~1.0)"""
        self.alpha = max(0.1, min(1.0, alpha))
    
    def reset(self):
        """重置所有值"""
        self.values = {}


# 全域平滑器
position_smoother = PositionSmoother(alpha=1.0)


# ========================================
# Gripper 專用濾波器（簡化版：EMA + 死區）
# ========================================

class GripperFilter:
    """
    Gripper 專用濾波器（簡化版）
    
    只有兩個功能：
    1. 死區：忽略小於閾值的雜訊
    2. EMA 平滑：減少抖動
    
    移除了 max_rate 限制，避免響應變慢
    """
    
    def __init__(self, alpha=0.5, deadzone_m=0.0005):
        self.alpha = alpha              # 平滑係數（0.5 = 中等響應）
        self.deadzone_m = deadzone_m    # 死區：0.5mm
        self.output_value = None
        self.enabled = False             # 可以關閉濾波
    
    def update(self, new_value):
        if not self.enabled:
            return new_value
        
        # 初始化
        if self.output_value is None:
            self.output_value = new_value
            return new_value
        
        # 計算變化量
        delta = new_value - self.output_value
        
        # 死區：小變化忽略（減少雜訊抖動）
        if abs(delta) < self.deadzone_m:
            return self.output_value
        
        # EMA 平滑
        self.output_value = self.alpha * new_value + (1 - self.alpha) * self.output_value
        
        return self.output_value
    
    def reset(self):
        self.output_value = None
    
    def set_params(self, alpha=None, deadzone_m=None):
        if alpha is not None:
            self.alpha = max(0.1, min(1.0, alpha))
        if deadzone_m is not None:
            self.deadzone_m = max(0.0, deadzone_m)


# 全域 Gripper 濾波器（左右各一個）
left_gripper_filter = GripperFilter(alpha=0.5, deadzone_m=0.0005)
right_gripper_filter = GripperFilter(alpha=0.5, deadzone_m=0.0005)


# ========================================
# 角度追蹤器
# ========================================

class AngleTracker:
    def __init__(self):
        self.prev_raw = {}
        self.accumulated = {}
        self.offset = {}
        self.initialized = {}
    
    def init_motor(self, motor_id, raw_angle):
        self.prev_raw[motor_id] = raw_angle
        self.accumulated[motor_id] = raw_angle
        self.offset[motor_id] = 0.0
        self.initialized[motor_id] = True
    
    def update(self, motor_id, raw_angle):
        if motor_id not in self.initialized:
            self.init_motor(motor_id, raw_angle)
            return raw_angle
        
        prev = self.prev_raw[motor_id]
        delta = raw_angle - prev
        
        if delta > 180:
            delta -= 360
        elif delta < -180:
            delta += 360
        
        self.accumulated[motor_id] += delta
        self.prev_raw[motor_id] = raw_angle
        
        return self.accumulated[motor_id] - self.offset[motor_id]
    
    def set_zero(self, motor_id):
        if motor_id in self.accumulated:
            self.offset[motor_id] = self.accumulated[motor_id]
    
    def set_all_zero(self, motor_ids):
        for mid in motor_ids:
            self.set_zero(mid)
    
    def get_angle(self, motor_id):
        if motor_id in self.accumulated:
            return self.accumulated[motor_id] - self.offset[motor_id]
        return 0.0

angle_tracker = AngleTracker()

# ========================================
# 工具函數
# ========================================

def deg_to_raw(deg):
    """角度轉 Dynamixel 原始值 (0~4095)"""
    return int((deg + 180.0) / 360.0 * 4095)

def raw_to_deg(raw):
    """Dynamixel 原始值轉角度 (-180~180)"""
    return (raw / 4095.0 * 360.0) - 180.0

def normalize_angle(angle):
    """正規化角度到 -180~180"""
    while angle > 180:
        angle -= 360
    while angle < -180:
        angle += 360
    return angle

def gripper_width_to_joint_angle(width_m):
    """
    夾爪寬度（米）→ 關節角度（度）
    
    根據 OpenArm 夾爪規格：
    - 0.08m (80mm) → 25° (全開)
    - 0.01m (10mm) → 43° (全閉)
    """
    # 線性映射
    angle = 25.0 + (0.08 - width_m) / (0.08 - 0.01) * (43.0 - 25.0)
    return max(25.0, min(43.0, angle))

# ========================================
# Dynamixel 通訊
# ========================================

def set_ftdi_latency_to_1ms():
    """嘗試把 FTDI USB latency timer 設為 1ms（這是消除 leader 1 秒延遲的關鍵）。
    若沒權限，提示使用 udev rule 或 sudo 手動設定。"""
    basename = os.path.basename(PORT)
    sysfs_path = f"/sys/bus/usb-serial/devices/{basename}/latency_timer"
    try:
        with open(sysfs_path, 'r') as f:
            current = f.read().strip()
    except FileNotFoundError:
        return  # 不是 FTDI/USB-Serial 介面，略過
    if current == '1':
        print(f"✓ FTDI latency_timer 已是 1ms")
        return
    try:
        with open(sysfs_path, 'w') as f:
            f.write('1')
        print(f"✓ FTDI latency_timer: {current}ms → 1ms（顯著降低延遲）")
    except PermissionError:
        print(f"⚠ FTDI latency_timer 目前 {current}ms（建議 1ms，否則延遲嚴重）")
        print(f"   手動執行： sudo sh -c 'echo 1 > {sysfs_path}'")
        print(f"   或安裝 udev rule 一勞永逸（程式結束時會提示）")


def _patch_protocol1_bulkread():
    """修補 dynamixel-sdk 對 Protocol 1.0 的 BulkRead 不相容 bug。
    新版 SDK 的 GroupBulkRead.txPacket() 用 4 參數呼叫 bulkReadTx，
    但 Protocol 1.0 版只接 3 個 → TypeError。
    Wrap 讓 Protocol 1.0 接受並忽略多餘參數即可。"""
    try:
        from dynamixel_sdk.protocol1_packet_handler import Protocol1PacketHandler
        _original = Protocol1PacketHandler.bulkReadTx
        if getattr(_original, '_dxl_patched', False):
            return
        def _patched(self, port, param, param_length, *args, **kwargs):
            return _original(self, port, param, param_length)
        _patched._dxl_patched = True
        Protocol1PacketHandler.bulkReadTx = _patched
        print("✓ Protocol 1.0 BulkRead 相容性補丁已套用")
    except Exception as e:
        print(f"⚠ Protocol 1.0 BulkRead 補丁套用失敗: {e}")


def init_dynamixel():
    """初始化 Dynamixel"""
    global port, packet
    
    try:
        from dynamixel_sdk import PortHandler, PacketHandler
    except ImportError:
        print("\n❌ 無法導入 dynamixel_sdk")
        print("   請安裝：pip3 install dynamixel-sdk")
        sys.exit(1)
    
    # 修補 SDK 對 Protocol 1.0 的 BulkRead bug
    _patch_protocol1_bulkread()
    
    # 先嘗試把 FTDI latency 降到 1ms（沒做這個，BulkRead 也救不回來）
    set_ftdi_latency_to_1ms()
    
    port = PortHandler(PORT)
    packet = PacketHandler(PROTOCOL)
    
    if not port.openPort():
        print(f"\n❌ 無法開啟 Port: {PORT}")
        print("   請檢查：")
        print("   1. U2D2 是否連接")
        print("   2. USB 裝置權限：sudo chmod 666 /dev/ttyUSB0")
        print("   3. Port 名稱是否正確")
        sys.exit(1)
    
    if not port.setBaudRate(BAUDRATE):
        print(f"\n❌ 無法設定 Baudrate: {BAUDRATE}")
        sys.exit(1)
    
    print(f"✓ Dynamixel Port 已開啟: {PORT}")
    print(f"✓ Baudrate: {BAUDRATE}")

def scan_motors():
    """掃描所有馬達"""
    global found_motors
    found_motors = []
    
    print("\n掃描馬達 (ID 1~16)...")
    print("-" * 50)
    
    for motor_id in ALL_MOTOR_IDS:
        # 嘗試讀取 Model Number (地址 0)
        model, comm_result, error = packet.read2ByteTxRx(port, motor_id, 0)
        
        if comm_result == 0:  # COMM_SUCCESS
            found_motors.append(motor_id)
            cfg = MOTOR_CONFIG.get(motor_id, {})
            name = cfg.get('name', f'ID{motor_id}')
            mtype = cfg.get('type', 'Unknown')
            arm = cfg.get('arm', '?')
            
            print(f"  ✓ ID {motor_id:2d} - {name:15s} ({mtype}) [{arm}]")
        else:
            # 靜默失敗（不顯示未連接的馬達）
            pass
    
    print("-" * 50)
    print(f"共找到 {len(found_motors)} 個馬達")
    
    # 檢查是否找到所有預期的馬達
    left_found = [m for m in found_motors if m in LEFT_MOTOR_IDS]
    right_found = [m for m in found_motors if m in RIGHT_MOTOR_IDS]
    
    print(f"左手臂: {len(left_found)}/8 個馬達")
    print(f"右手臂: {len(right_found)}/8 個馬達")
    
    if len(found_motors) < 16:
        missing = [m for m in ALL_MOTOR_IDS if m not in found_motors]
        print(f"\n⚠️  缺少馬達 ID: {missing}")
        print("   可以繼續執行，但缺少的馬達將顯示為 0°")
    
    # 建立 BulkRead 物件，一次同步讀完所有馬達（取代逐顆 16 次來回）
    global group_bulk_read
    try:
        from dynamixel_sdk import GroupBulkRead
        group_bulk_read = GroupBulkRead(port, packet)
        for motor_id in found_motors:
            ok = group_bulk_read.addParam(motor_id, ADDR_PRESENT_POSITION, 2)
            if not ok:
                print(f"  ⚠ BulkRead addParam 失敗：ID {motor_id}")
        print(f"✓ BulkRead 已註冊 {len(found_motors)} 個馬達（一次同步讀取）")
    except Exception as e:
        print(f"⚠ BulkRead 初始化失敗，將退回逐顆讀取（會慢很多）：{e}")
        group_bulk_read = None
    
    return found_motors

def setup_motors():
    """設定馬達參數"""
    if not found_motors:
        print("⚠️  請先掃描馬達")
        return
    
    print("\n設定馬達參數...")
    
    for motor_id in found_motors:
        try:
            cfg = MOTOR_CONFIG.get(motor_id, {})
            
            # 關閉 Torque（設定參數前必須關閉）
            packet.write1ByteTxRx(port, motor_id, ADDR_TORQUE_ENABLE, 0)
            time.sleep(0.01)
            
            # 設定 Compliance（柔順度）
            margin = 1
            slope = 32
            packet.write1ByteTxRx(port, motor_id, ADDR_CW_COMPLIANCE_MARGIN, margin)
            packet.write1ByteTxRx(port, motor_id, ADDR_CCW_COMPLIANCE_MARGIN, margin)
            packet.write1ByteTxRx(port, motor_id, ADDR_CW_COMPLIANCE_SLOPE, slope)
            packet.write1ByteTxRx(port, motor_id, ADDR_CCW_COMPLIANCE_SLOPE, slope)
            time.sleep(0.01)
            
            # 設定 Torque Limit（重力補償）
            tl = TL_GRAVITY.get(motor_id, 100)
            packet.write2ByteTxRx(port, motor_id, ADDR_TORQUE_LIMIT, tl)
            time.sleep(0.01)
            
            # 開啟 LED
            packet.write1ByteTxRx(port, motor_id, ADDR_LED, 1)
            
        except Exception as e:
            print(f"  ⚠️  ID {motor_id} 設定失敗: {e}")
    
    print("✓ 馬達參數設定完成")

def _apply_position_processing(motor_id, raw_pos):
    """共用後處理：方向校正、offset、正規化、軟體限位。"""
    angle = raw_to_deg(raw_pos)
    cfg = MOTOR_CONFIG.get(motor_id, {})
    angle = angle * cfg.get('direction', 1)
    angle = angle + cfg.get('offset_deg', 0)
    angle = normalize_angle(angle)
    if ENABLE_SOFT_LIMITS:
        limit_min, limit_max = cfg.get('limit_deg', (-180, 180))
        if limit_min != -180 or limit_max != 180:
            angle = max(limit_min, min(limit_max, angle))
    return angle


def read_all_positions():
    """讀取所有馬達位置 —— 優先用 BulkRead（一次同步讀完），失敗時退回逐顆讀。

    ★ 同時記錄「這個週期實際讀成功了哪些馬達」到全域 read_ok。
      原因：讀取失敗時本函式一律填 0.0。如果 leader 的電源也接在總電源
      E-STOP 上，斷電後每顆都讀不到 → 全部回傳 0.0 → GUI 的零位確認會
      看到「16 顆全部剛好在 0°」而直接放行。那是最糟的假陽性：畫面顯示
      完美對齊，實際上是完全沒有資料。
      有了 read_ok，GUI 才分得出「真的在 0°」和「根本讀不到」。
    """
    global read_ok
    read_ok = set()

    # 沒 BulkRead 物件就走 fallback
    if group_bulk_read is None:
        return _read_all_positions_individual()
    
    # 一次同步讀完
    comm_result = group_bulk_read.txRxPacket()
    if comm_result != 0:
        # 整批失敗，退回逐顆讀（少見，例如剛拔插線後第一次）
        return _read_all_positions_individual()
    
    positions = {}
    for motor_id in found_motors:
        try:
            if group_bulk_read.isAvailable(motor_id, ADDR_PRESENT_POSITION, 2):
                raw_pos = group_bulk_read.getData(motor_id, ADDR_PRESENT_POSITION, 2)
                positions[motor_id] = _apply_position_processing(motor_id, raw_pos)
                read_ok.add(motor_id)
            else:
                positions[motor_id] = 0.0
        except Exception:
            positions[motor_id] = 0.0
    
    # 補上缺失的馬達
    for motor_id in ALL_MOTOR_IDS:
        if motor_id not in positions:
            positions[motor_id] = 0.0
    return positions


def _read_all_positions_individual():
    """Fallback：逐顆讀（原版邏輯，慢但可靠）"""
    global read_ok
    read_ok = set()
    positions = {}
    for motor_id in found_motors:
        try:
            raw_pos, comm_result, error = packet.read2ByteTxRx(port, motor_id, ADDR_PRESENT_POSITION)
            if comm_result == 0:
                positions[motor_id] = _apply_position_processing(motor_id, raw_pos)
                read_ok.add(motor_id)
            else:
                positions[motor_id] = 0.0
        except Exception:
            positions[motor_id] = 0.0
    for motor_id in ALL_MOTOR_IDS:
        if motor_id not in positions:
            positions[motor_id] = 0.0
    return positions

# ========================================
# ROS2 初始化與發布
# ========================================

def init_ros2():
    """初始化 ROS2"""
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
    except ImportError:
        print("\n❌ 無法導入 ROS2 模組")
        print("   請確認已安裝 ROS2 Humble")
        sys.exit(1)
    
    rclpy.init()
    
    class LeaderPublisher(Node):
        def __init__(self):
            super().__init__('dual_leader_publisher')
            self.arm_pub     = self.create_publisher(JointState, ARM_COMMAND_TOPIC, 10)
            self.gripper_pub = self.create_publisher(JointState, GRIPPER_COMMAND_TOPIC, 10)
            self.get_logger().info(f"Arm topic:     {ARM_COMMAND_TOPIC}")
            self.get_logger().info(f"Gripper topic: {GRIPPER_COMMAND_TOPIC}")
    
    return rclpy, LeaderPublisher()

def publish_arm_states(node, positions):
    """發布手臂關節狀態（J1-J7，14 關節，交錯順序）→ /arm_command"""
    from sensor_msgs.msg import JointState

    # 交錯：L1,R1,L2,R2,...,L7,R7（不含 J8 夾爪）
    left_ids  = [1, 3, 5, 7, 9, 11, 13]
    right_ids = [2, 4, 6, 8, 10, 12, 14]

    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    for l_id, r_id in zip(left_ids, right_ids):
        msg.name.append(MOTOR_CONFIG[l_id]['joint'])
        msg.position.append(math.radians(positions.get(l_id, 0.0)))
        msg.name.append(MOTOR_CONFIG[r_id]['joint'])
        msg.position.append(math.radians(positions.get(r_id, 0.0)))
    node.arm_pub.publish(msg)


def publish_gripper_states(node, positions):
    """發布夾爪關節狀態（L-J8, R-J8，2 關節）→ /gripper_command"""
    from sensor_msgs.msg import JointState

    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.name     = [MOTOR_CONFIG[15]['joint'], MOTOR_CONFIG[16]['joint']]
    msg.position = [math.radians(positions.get(15, 0.0)),
                    math.radians(positions.get(16, 0.0))]
    node.gripper_pub.publish(msg)

def run_publisher():
    """執行發布器主迴圈"""
    rclpy_module, node = init_ros2()
    
    print("\n" + "=" * 60)
    print("  雙手臂 Leader Arm 發布中...")
    print("=" * 60)
    print(f"  手臂 Topic:  {ARM_COMMAND_TOPIC} @ {PUBLISH_RATE}Hz")
    print(f"  夾爪 Topic: {GRIPPER_COMMAND_TOPIC} @ {GRIPPER_PUBLISH_RATE}Hz")
    print(f"  馬達:  {len(found_motors)}/16 個")
    print("=" * 60)
    print("\n  按 Ctrl+C 停止\n")

    rate_sleep = 1.0 / PUBLISH_RATE

    try:
        while rclpy_module.ok():
            positions = read_all_positions()

            publish_arm_states(node, positions)
            publish_gripper_states(node, positions)

            time.sleep(rate_sleep)
            
    except KeyboardInterrupt:
        print("\n\n停止發布...")
    finally:
        node.destroy_node()
        rclpy_module.shutdown()

# ========================================
# 選單功能
# ========================================

def run_headless():
    """Headless 模式：給 openarm_gui 驅動，沒有任何互動選單。

        python3 leader_publisher.py --headless

    與互動模式最大的差別：**開機不發布**。
    流程是「開埠 → 掃描 → 設定 → 持續讀取並發布 /leader_status → 等 GUI 授權」，
    只有收到 /leader_enable=true 才開始送 /arm_command 與 /gripper_command。

    這修掉了互動模式的一個安全漏洞：原本按下 7 就直接開始發布，不管 bridge
    起來了沒、CAN 通了沒。現在發布權在 GUI 手上，而 GUI 只會在 CAN 連上、
    馬達全部致能之後才授權。

    Topic：
      發布  /leader_status  16 顆角度（rad），velocity=1 表示該顆有掃到
            /leader_diag    純量診斷（motor_count / publishing / read_hz）
            /arm_command    僅在授權後
            /gripper_command 僅在授權後
      訂閱  /leader_enable   Bool  是否授權發布
            /estop           Bool  緊急停止（強制停止發布，且優先於 enable）
            /leader_set_zero Empty 把當前姿態設為零點
    """
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                           DurabilityPolicy)
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Empty

    print("=" * 60)
    print("  Leader Publisher — headless 模式")
    print("=" * 60)

    init_dynamixel()
    scan_motors()
    if not found_motors:
        print("\n✗ 掃不到任何馬達，結束。")
        print("  檢查：/dev/u2d2_leader 是否存在（跑 setup_u2d2_udev.py）、")
        print("        leader 電源是否開啟、USB 線是否鬆脫")
        sys.exit(1)
    setup_motors()

    rclpy.init()

    class HeadlessLeader(Node):
        def __init__(self):
            super().__init__('dual_leader_publisher')
            self.enabled = False
            self.estop = False
            self._zero_request = False
            self._lock = threading.Lock()

            self.arm_pub = self.create_publisher(JointState, ARM_COMMAND_TOPIC, 10)
            self.gripper_pub = self.create_publisher(JointState, GRIPPER_COMMAND_TOPIC, 10)
            self.status_pub = self.create_publisher(JointState, '/leader_status', 10)
            self.diag_pub = self.create_publisher(JointState, '/leader_diag', 10)

            # latched：GUI 若先於本節點啟動，這裡一上線就會收到最後一筆授權狀態
            lat = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Bool, '/leader_enable', self._on_enable, lat)
            self.create_subscription(Bool, '/estop', self._on_estop, lat)
            self.create_subscription(Empty, '/leader_set_zero', self._on_zero, 10)

        def _on_enable(self, msg):
            with self._lock:
                changed = self.enabled != bool(msg.data)
                self.enabled = bool(msg.data)
            if changed:
                self.get_logger().info(
                    f'發布 {"啟用" if self.enabled else "停用"}')

        def _on_estop(self, msg):
            with self._lock:
                changed = self.estop != bool(msg.data)
                self.estop = bool(msg.data)
            if changed:
                if self.estop:
                    self.get_logger().error('🛑 收到緊急停止 —— 立刻停止發布指令')
                else:
                    self.get_logger().warn('緊急停止已解除（仍需 /leader_enable 才會發布）')

        def _on_zero(self, _msg):
            with self._lock:
                self._zero_request = True

        def take_zero_request(self):
            with self._lock:
                v, self._zero_request = self._zero_request, False
            return v

        def should_publish(self):
            with self._lock:
                return self.enabled and not self.estop

    node = HeadlessLeader()
    spin_thread = threading.Thread(
        target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    print(f"\n✓ 就緒：{len(found_motors)}/16 顆馬達")
    print(f"  /leader_status 發布中，等待 /leader_enable 授權後才送指令")
    print(f"  （由 openarm_gui.py 的第一頁驅動）\n")

    rate_sleep = 1.0 / PUBLISH_RATE
    status_period = 0.1          # /leader_status 10Hz 就夠 GUI 用
    next_status = 0.0
    hz_window, hz_count, hz_value = time.monotonic(), 0, 0.0
    was_publishing = False

    try:
        while rclpy.ok():
            loop_start = time.monotonic()

            if node.take_zero_request():
                positions = read_all_positions()
                for motor_id in found_motors:
                    MOTOR_CONFIG[motor_id]['offset_deg'] = \
                        MOTOR_CONFIG[motor_id].get('offset_deg', 0) \
                        - positions.get(motor_id, 0.0)
                node.get_logger().warn(
                    f'已把當前姿態設為零點（{len(found_motors)} 顆）。'
                    f'注意：僅本次執行有效，要永久保存請改 MOTOR_CONFIG。')

            positions = read_all_positions()

            publishing = node.should_publish()
            if publishing != was_publishing:
                node.get_logger().info(
                    '▶ 開始發布 /arm_command' if publishing else '■ 停止發布 /arm_command')
                was_publishing = publishing
            if publishing:
                publish_arm_states(node, positions)
                publish_gripper_states(node, positions)

            hz_count += 1
            now = time.monotonic()
            if now - hz_window >= 1.0:
                hz_value = hz_count / (now - hz_window)
                hz_window, hz_count = now, 0

            if now >= next_status:
                next_status = now + status_period
                _publish_leader_status(node, positions)
                _publish_leader_diag(node, publishing, hz_value)

            elapsed = time.monotonic() - loop_start
            time.sleep(max(0.0, rate_sleep - elapsed))

    except KeyboardInterrupt:
        print("\n停止中...")
    finally:
        try:
            for motor_id in range(1, 17):
                try:
                    packet.write1ByteTxRx(port, motor_id, ADDR_LED, 0)
                except Exception:
                    pass
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
        if port:
            port.closePort()
        print("已關閉。")


def _publish_leader_status(node, positions):
    """發布 16 顆的角度給 GUI 做零位確認。velocity=1 表示該顆有掃到。"""
    from sensor_msgs.msg import JointState
    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    for motor_id in ALL_MOTOR_IDS:
        msg.name.append(f'leader_m{motor_id}')
        msg.position.append(math.radians(positions.get(motor_id, 0.0)))
        # velocity 欄位語義：1 = 這個週期真的讀到了；0 = 讀不到（沒掃到或沒電）
        msg.velocity.append(1.0 if motor_id in read_ok else 0.0)
    node.status_pub.publish(msg)


def _publish_leader_diag(node, publishing, read_hz):
    from sensor_msgs.msg import JointState
    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.name = ['motor_count', 'publishing', 'read_hz', 'estop', 'scanned_count']
    msg.position = [float(len(read_ok)),
                    1.0 if publishing else 0.0,
                    float(read_hz),
                    1.0 if node.estop else 0.0,
                    float(len(found_motors))]
    node.diag_pub.publish(msg)


# ========================================
# 選單功能
# ========================================

def set_zero_position():
    """設定當前位置為零點（透過 offset）"""
    if not found_motors:
        print("⚠️  請先掃描馬達")
        return
    
    print("\n" + "-" * 55)
    print("  設定零點")
    print("-" * 55)
    print("\n  選項：")
    print("  1. 全部馬達（16 個）")
    print("  2. 僅左手臂（8 個）")
    print("  3. 僅右手臂（8 個）")
    print("  4. 單一馬達")
    print("  5. 返回")
    
    choice = input("\n  選擇 [1]：").strip() or "1"
    
    # 先讀取當前角度
    current_positions = read_all_positions()
    
    if choice == '1':
        # 設定所有馬達的 offset
        for motor_id in found_motors:
            current_angle = current_positions.get(motor_id, 0.0)
            MOTOR_CONFIG[motor_id]['offset_deg'] = -current_angle
        print("  ✓ 已設定所有馬達零點")
        
    elif choice == '2':
        # 左手臂
        left_found = [m for m in found_motors if m in LEFT_MOTOR_IDS]
        for motor_id in left_found:
            current_angle = current_positions.get(motor_id, 0.0)
            MOTOR_CONFIG[motor_id]['offset_deg'] = -current_angle
        print(f"  ✓ 已設定左手臂 {len(left_found)} 個馬達零點")
        
    elif choice == '3':
        # 右手臂
        right_found = [m for m in found_motors if m in RIGHT_MOTOR_IDS]
        for motor_id in right_found:
            current_angle = current_positions.get(motor_id, 0.0)
            MOTOR_CONFIG[motor_id]['offset_deg'] = -current_angle
        print(f"  ✓ 已設定右手臂 {len(right_found)} 個馬達零點")
        
    elif choice == '4':
        try:
            motor_id = int(input("  輸入馬達 ID：").strip())
            if motor_id in found_motors:
                current_angle = current_positions.get(motor_id, 0.0)
                MOTOR_CONFIG[motor_id]['offset_deg'] = -current_angle
                cfg = MOTOR_CONFIG.get(motor_id, {})
                name = cfg.get('name', f'ID{motor_id}')
                print(f"  ✓ 已設定 ID {motor_id} ({name}) 零點")
                print(f"    當前角度: {current_angle:.2f}° → 零點")
            else:
                print(f"  ❌ ID {motor_id} 未連接")
        except ValueError:
            print("  ❌ 請輸入有效的 ID")
    
    print("\n  注意：零點設定僅在本次執行有效")
    print("  如需永久保存，請修改程式碼中的 MOTOR_CONFIG")

def show_current_angles():
    """顯示當前角度"""
    if not found_motors:
        print("⚠️  請先掃描馬達")
        return
    
    positions = read_all_positions()
    
    print("\n" + "=" * 70)
    print("  當前角度")
    print("=" * 70)
    
    # 左手臂
    print("\n【左手臂】")
    print("-" * 70)
    for motor_id in LEFT_MOTOR_IDS:
        if motor_id in found_motors:
            cfg = MOTOR_CONFIG[motor_id]
            name = cfg['name']
            angle = positions.get(motor_id, 0.0)
            print(f"  ID {motor_id:2d} ({name:15s}): {angle:+7.2f}°")
    
    # 右手臂
    print("\n【右手臂】")
    print("-" * 70)
    for motor_id in RIGHT_MOTOR_IDS:
        if motor_id in found_motors:
            cfg = MOTOR_CONFIG[motor_id]
            name = cfg['name']
            angle = positions.get(motor_id, 0.0)
            print(f"  ID {motor_id:2d} ({name:15s}): {angle:+7.2f}°")
    
    print("=" * 70)

def toggle_direction():
    """切換馬達方向"""
    print("\n" + "-" * 55)
    print("  切換馬達方向")
    print("-" * 55)
    print("\n  當前方向設定：")
    
    for mid in ALL_MOTOR_IDS:
        if mid in found_motors:
            cfg = MOTOR_CONFIG[mid]
            name = cfg['name']
            direction = cfg['direction']
            d_str = "+1" if direction == 1 else "-1"
            arm = cfg.get('arm', '?')
            print(f"    ID {mid:2d} ({name:15s}): {d_str} [{arm}]")
    
    print("\n  輸入馬達 ID 切換方向（輸入 'q' 返回）")
    
    while True:
        try:
            cmd = input("\n  ID：").strip()
            if cmd.lower() == 'q':
                break
            
            motor_id = int(cmd)
            if motor_id in MOTOR_CONFIG:
                # 切換方向
                MOTOR_CONFIG[motor_id]['direction'] *= -1
                new_dir = MOTOR_CONFIG[motor_id]['direction']
                name = MOTOR_CONFIG[motor_id]['name']
                print(f"  ✓ ID {motor_id} ({name}) 方向 → {'+1' if new_dir == 1 else '-1'}")
            else:
                print(f"  ❌ ID {motor_id} 不在配置中")
        except ValueError:
            print("  ❌ 請輸入有效的 ID")

def adjust_smoothing():
    """調整平滑度"""
    print("\n" + "-" * 55)
    print("  調整平滑度")
    print("-" * 55)
    
    print(f"\n【所有關節（統一平滑器）】")
    print(f"  alpha = {position_smoother.alpha:.2f}")
    
    print("\n  alpha 說明（越大越靈敏）：")
    print("  ├─ 1.0 = 無平滑（最靈敏，可能抖動）")
    print("  ├─ 0.5 = 中等平滑")
    print("  └─ 0.3 = 較平滑（預設）")
    
    print("\n  指令：")
    print("  ├─ 數字 (0.1~1.0) : 設定 alpha")
    print("  └─ q              : 返回")
    
    while True:
        cmd = input("\n指令：").strip().lower()
        
        if cmd == 'q' or cmd == '':
            break
        
        else:
            try:
                new_alpha = float(cmd)
                if 0.1 <= new_alpha <= 1.0:
                    position_smoother.set_alpha(new_alpha)
                    print(f"  ✓ alpha = {position_smoother.alpha:.2f}")
                    print(f"    （所有關節統一使用此設定）")
                else:
                    print("  ❌ 範圍：0.1 ~ 1.0")
            except ValueError:
                print("  ❌ 請輸入有效的數字（0.1 ~ 1.0）")

# ========================================
# 主選單
# ========================================

def main_menu():
    """主選單"""
    print("\n" + "=" * 60)
    print("  雙手臂 Leader Arm 控制系統")
    print("=" * 60)
    print("\n  1. 掃描馬達（16 個）")
    print("  2. 設定馬達參數")
    print("  3. 顯示當前角度")
    print("  4. 設定零點")
    print("  5. 切換馬達方向")
    print("  6. 調整平滑度")
    print("  7. 開始發布 ROS2")
    print("  0. 退出")
    print("=" * 60)
    
    choice = input("\n選擇：").strip()
    return choice

def main():
    """主程式"""
    if '--headless' in sys.argv:
        run_headless()
        return

    init_dynamixel()
    
    while True:
        choice = main_menu()
        
        if choice == '1':
            scan_motors()
        elif choice == '2':
            setup_motors()
        elif choice == '3':
            show_current_angles()
        elif choice == '4':
            set_zero_position()
        elif choice == '5':
            toggle_direction()
        elif choice == '6':
            adjust_smoothing()
        elif choice == '7':
            run_publisher()
        elif choice == '0':
            print("\n退出...")
            # 關閉所有馬達 LED
            for motor_id in range(1, 17):
                try:
                    packet.write1ByteTxRx(port, motor_id, ADDR_LED, 0)
                except:
                    pass
            # 提示：永久保留 FTDI 低延遲設定
            print("\n小提示：FTDI latency 設定重開機會跑掉。若要永久生效，執行：")
            print("  sudo tee /etc/udev/rules.d/99-ftdi-low-latency.rules > /dev/null << 'EOF'")
            print('  ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"')
            print("  EOF")
            print("  sudo udevadm control --reload-rules && sudo udevadm trigger")
            break
        else:
            print("\n❌ 無效的選項")
    
    if port:
        port.closePort()

if __name__ == "__main__":
    main()
