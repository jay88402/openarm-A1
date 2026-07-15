#!/usr/bin/env python3
"""
dual_arm_leader_follower_bridge_fixed.py - 修正版

修正問題：
1. Leader 順序設為 interleaved（左手 ID 1,3,5,...,15 / 右手 ID 2,4,6,...,16）
2. 保留你調整好的 PD 增益（Kp=個位數, Kd=1.多）
3. 保留平滑控制設定

使用：
  確認 Leader 發布順序後，選擇正確版本使用
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import can
import struct
import time
import numpy as np
import subprocess
import sys
import os
import shutil

# ==========================================
# 配置參數
# ==========================================

LEFT_CAN_INTERFACE = 'can4'
RIGHT_CAN_INTERFACE = 'can5'
CAN_BITRATE = 1000000

# 回授 ID = 指令 ID + 此 offset（實測：馬達 1→0x11, 7→0x17）
FEEDBACK_ID_OFFSET = 0x10

# Follower 配置
FOLLOWER_ARM_CONFIG = {
    1: ('DM8009P', True),
    2: ('DM4340P', True),
    3: ('DM4340', True),
    4: ('DM4340', True),
    5: ('DM4310', True),
    6: ('DM4310', True),
    7: ('DM4310', True),
    8: ('DM4310', False),  # 夾爪未安裝
}

# ===== 你調整好的 PD 增益 =====
FOLLOWER_GAINS = {
    1: (13, 1.2),   # 你說 Kp 個位數，Kd 1.多
    2: (13, 1.2),
    3: (12, 1.2),
    4: (6, 1.2),
    5: (6, 1.2),
    6: (6, 1.2),
    7: (6, 0.6),
    8: (5, 0.6)
}

# 平滑控制參數
POSITION_DEADZONE = 0.005     # rad
VELOCITY_FEEDFORWARD = 0    # 0→0.3：加入預判，減少延遲（可再往 0.5 試）
COMMAND_SMOOTH_ALPHA = 1.0    # 0.5→0.7：減少濾波延遲（越接近 1 越即時但越不平滑）

CONTROL_RATE = 200  # Hz（120→50：降低 CAN 負載、避免 ENOBUFS）

# ===== 關鍵修正：映射比例 =====
# Follower 移動是 Leader 的 2 倍 → 設 0.5。
# ★ 這是「起始假設：所有關節都 2 倍」。請逐關節驗證！
#   某關節若其實是 1:1，就把那顆改回 1.0；若是 1.5 倍就設 0.667，依此類推。
JOINT_MAPPING_SCALE = {
    1: 1.5,
    2: 1.5,
    3: 1.2,
    4: 1.2,
    5: 1.2,
    6: 1.2,
    7: 1.2,
    8: 1.2
}

# /arm_command 固定使用交錯順序 [L1,R1,L2,R2,...,L7,R7]（由 leader publisher 決定）

# ==========================================
# 軟體角度極限（安全保護）
# ==========================================
# ★ 注意：這跟 DamMotor 的 P_MIN/P_MAX (±12.5) 是兩回事！
#   P_MIN/P_MAX 是 MIT 協議的「編碼範圍」，不可拿來當安全極限。
#   這裡是獨立的軟體極限：Leader 指令超過範圍時，目標被夾在極限值，
#   PD 持續出力撐住 → 停在原地、不會下落，退回範圍內自動恢復跟隨。
#
# 單位：度（deg）。請依「實際機械極限」填寫！
# 下方為依 25 集示範 ROM 加裕度的「保守起始值」，務必先用手動慢慢試確認安全。
ENABLE_JOINT_LIMITS = True

JOINT_LIMITS_DEG = {
    1: (-90.0, 130.0),    # J1 基座
    2: (-45.0, 150.0),    # J2 肩部
    3: (-90.0, 90.0),    # J3
    4: (-10.0, 150.0),   # J4 肘部（ROM 最大）
    5: (-100.0, 100.0),  # J5
    6: (-60.0, 60.0),    # J6
    7: (-100.0, 100.0),  # J7
    8: (-90.0, 90.0),    # J8 夾爪（未安裝）
}
# 左右臂若機械結構鏡像、範圍不同，可改成分開兩份字典並在 callback 各自套用。

# 夾爪已移至獨立節點 follower_gripper_node.py

# ==========================================
# CAN 自動設定
# ==========================================

def _sudo_prefix():
    """需不需要 sudo：以 root 執行（如 privileged 容器內）就不加；
    非 root 且系統有 sudo 才加。避免容器內因沒裝 sudo 而整個帶不起 CAN。"""
    if hasattr(os, 'geteuid') and os.geteuid() == 0:
        return []
    return ['sudo'] if shutil.which('sudo') else []


def setup_can_interface(interface_name):
    """自動設定 CAN 介面（bitrate 1M）。容器內以 root 執行、無 sudo 也可用。"""
    print(f"檢查 {interface_name} 狀態...")

    try:
        result = subprocess.run(
            ['ip', 'link', 'show', interface_name],
            capture_output=True,
            text=True,
            timeout=5
        )

        if result.returncode == 0:
            if 'state UP' in result.stdout:
                print(f"✓ {interface_name} 已經啟動")
                return True
    except Exception as e:
        print(f"⚠ 無法檢查 {interface_name}: {e}")

    print(f"設定 {interface_name}...")

    sudo = _sudo_prefix()
    commands = [
        sudo + ['ip', 'link', 'set', interface_name, 'down'],
        sudo + ['ip', 'link', 'set', interface_name, 'type', 'can', 'bitrate', str(CAN_BITRATE)],
        sudo + ['ip', 'link', 'set', interface_name, 'txqueuelen', '1000'],  # 解決 ENOBUFS
        sudo + ['ip', 'link', 'set', interface_name, 'up']
    ]

    for cmd in commands:
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            if r.returncode != 0 and (r.stderr or '').strip():
                # 'down' 對已 down 介面可能回非 0，屬正常；其餘印 stderr 助除錯
                print(f"  ⚠ {' '.join(cmd)} → {r.stderr.strip()}")
        except FileNotFoundError:
            print(f"✗ 找不到指令 {cmd[0]}（容器缺 iproute2？或非 root 又無 sudo）")
            return False
        except Exception as e:
            print(f"⚠ 執行錯誤: {e}")
            return False

    time.sleep(0.3)
    try:
        result = subprocess.run(
            ['ip', 'link', 'show', interface_name],
            capture_output=True,
            text=True,
            timeout=5
        )
        if 'state UP' in result.stdout:
            print(f"✓ {interface_name} 設定成功\n")
            return True
    except:
        pass

    print(f"✗ {interface_name} 帶起後仍非 UP")
    return False

# ==========================================
# DAMIAO 馬達類別
# ==========================================

class DamMotor:
    def __init__(self, can_id, motor_type, bus):
        self.can_id = can_id
        self.motor_type = motor_type
        self.bus = bus
        
        self.pos = 0.0
        self.vel = 0.0
        self.torque = 0.0
        
        if motor_type == 'DM8009P':
            self.P_MIN, self.P_MAX = -12.5, 12.5
            self.V_MIN, self.V_MAX = -45.0, 45.0
            self.T_MIN, self.T_MAX = -54.0, 54.0
        elif motor_type in ['DM4340P', 'DM4340']:
            self.P_MIN, self.P_MAX = -12.5, 12.5
            self.V_MIN, self.V_MAX = -30.0, 30.0
            self.T_MIN, self.T_MAX = -15.0, 15.0
        else:  # DM4310
            self.P_MIN, self.P_MAX = -12.5, 12.5
            self.V_MIN, self.V_MAX = -30.0, 30.0
            self.T_MIN, self.T_MAX = -10.0, 10.0
        
        self.KP_MIN, self.KP_MAX = 0.0, 500.0
        self.KD_MIN, self.KD_MAX = 0.0, 5.0
    
    def enable(self):
        msg = can.Message(
            arbitration_id=self.can_id,
            data=[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC],
            is_extended_id=False
        )
        try:
            self.bus.send(msg)
            time.sleep(0.01)
        except Exception as e:
            print(f"Error enabling motor {self.can_id}: {e}")
    
    def send_command(self, pos, vel, kp, kd, torque):
        pos_int = int(np.clip((pos - self.P_MIN) / (self.P_MAX - self.P_MIN) * 65535, 0, 65535))
        vel_int = int(np.clip((vel - self.V_MIN) / (self.V_MAX - self.V_MIN) * 4095, 0, 4095))
        kp_int = int(np.clip((kp - self.KP_MIN) / (self.KP_MAX - self.KP_MIN) * 4095, 0, 4095))
        kd_int = int(np.clip((kd - self.KD_MIN) / (self.KD_MAX - self.KD_MIN) * 4095, 0, 4095))
        torque_int = int(np.clip((torque - self.T_MIN) / (self.T_MAX - self.T_MIN) * 4095, 0, 4095))
        
        data = [
            (pos_int >> 8) & 0xFF,
            pos_int & 0xFF,
            (vel_int >> 4) & 0xFF,
            ((vel_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F),
            kp_int & 0xFF,
            (kd_int >> 4) & 0xFF,
            ((kd_int & 0x0F) << 4) | ((torque_int >> 8) & 0x0F),
            torque_int & 0xFF
        ]
        
        msg = can.Message(arbitration_id=self.can_id, data=data, is_extended_id=False)
        
        try:
            self.bus.send(msg)
        except Exception as e:
            print(f"Error sending to motor {self.can_id}: {e}")
    
    def parse_feedback(self, msg):
        if len(msg.data) != 8:
            return

        # DAMIAO 回授格式（data[0] 是 ID/狀態 byte）：
        #   data[0] = (err<<4)|id
        #   data[1..2] = 位置 16bit
        #   data[3] + data[4] 高 4bit = 速度 12bit
        #   data[4] 低 4bit + data[5] = 力矩 12bit
        #   data[6]=MOS溫度  data[7]=轉子溫度
        pos_int = (msg.data[1] << 8) | msg.data[2]
        vel_int = (msg.data[3] << 4) | (msg.data[4] >> 4)
        torque_int = ((msg.data[4] & 0x0F) << 8) | msg.data[5]

        self.pos = pos_int / 65535.0 * (self.P_MAX - self.P_MIN) + self.P_MIN
        self.vel = vel_int / 4095.0 * (self.V_MAX - self.V_MIN) + self.V_MIN
        self.torque = torque_int / 4095.0 * (self.T_MAX - self.T_MIN) + self.T_MIN

# ==========================================
# 低通濾波器
# ==========================================

class LowPassFilter:
    def __init__(self, alpha=0.5):
        self.alpha = alpha
        self.value = None
    
    def update(self, new_value):
        if self.value is None:
            self.value = new_value
            return new_value
        
        self.value = self.alpha * new_value + (1 - self.alpha) * self.value
        return self.value

# ==========================================
# Bridge 節點
# ==========================================

class DualArmBridgeFixed(Node):
    """雙臂 Leader-Follower 橋接器 + 夾爪整合"""

    def __init__(self):
        super().__init__('dual_arm_bridge_fixed')
        
        # 自動設定 CAN
        print("\n步驟 1: 自動設定 CAN 介面")
        print("-" * 70)
        
        if not setup_can_interface(LEFT_CAN_INTERFACE):
            print(f"\n✗ {LEFT_CAN_INTERFACE} 設定失敗")
            sys.exit(1)
        
        if not setup_can_interface(RIGHT_CAN_INTERFACE):
            print(f"\n✗ {RIGHT_CAN_INTERFACE} 設定失敗")
            sys.exit(1)
        
        print("=" * 70)
        print("步驟 2: 啟動 Bridge")
        print("-" * 70)
        
        # 開啟 CAN
        try:
            self.left_bus = can.interface.Bus(channel=LEFT_CAN_INTERFACE, interface='socketcan')
            self.right_bus = can.interface.Bus(channel=RIGHT_CAN_INTERFACE, interface='socketcan')
            print(f"✓ CAN 介面已開啟")
        except Exception as e:
            print(f"✗ CAN 介面開啟失敗: {e}")
            raise
        
        # 馬達
        self.left_motors = {}
        self.right_motors = {}
        self._init_motors()
        
        # 目標位置
        self.left_targets = {i: 0.0 for i in range(1, 9)}
        self.right_targets = {i: 0.0 for i in range(1, 9)}
        
        # 濾波器
        self.left_filters = {i: LowPassFilter(COMMAND_SMOOTH_ALPHA) for i in range(1, 9)}
        self.right_filters = {i: LowPassFilter(COMMAND_SMOOTH_ALPHA) for i in range(1, 9)}
        
        # 速度估計
        self.left_prev_targets = {i: 0.0 for i in range(1, 9)}
        self.right_prev_targets = {i: 0.0 for i in range(1, 9)}
        self.left_target_vel = {i: 0.0 for i in range(1, 9)}
        self.right_target_vel = {i: 0.0 for i in range(1, 9)}
        
        # 訂閱/發布
        self.command_sub = self.create_subscription(
            JointState, '/arm_command', self.leader_command_callback, 10
        )
        
        self.left_state_pub = self.create_publisher(JointState, '/follower_left_state', 10)
        self.right_state_pub = self.create_publisher(JointState, '/follower_right_state', 10)

        # 發布「轉換後的控制器目標」（= scale×clamp(+濾波) 後、真正送進馬達的命令）
        # 供 VLA 資料蒐集當 action label 用（見 follower_data_collect_lerobot_gui.py）。
        # 與 state topic 同索引順序（左 1..8 / 右 1..8）。
        self.left_command_pub = self.create_publisher(JointState, '/follower_left_command', 10)
        self.right_command_pub = self.create_publisher(JointState, '/follower_right_command', 10)
        
        # 定時器
        self.control_timer = self.create_timer(1.0 / CONTROL_RATE, self.control_loop)
        self.last_command_time = time.time()

        # 軟體角度極限（轉成弧度）+ 限位狀態追蹤（用於印警告）
        self.joint_limits_rad = {
            cid: (np.deg2rad(lo), np.deg2rad(hi))
            for cid, (lo, hi) in JOINT_LIMITS_DEG.items()
        }
        self.left_at_limit = {i: False for i in range(1, 9)}
        self.right_at_limit = {i: False for i in range(1, 9)}
        
        print("\n" + "="*70)
        print("Bridge 已啟動！")
        print("="*70)
        print(f"訂閱 topic: /arm_command  (J1-J7 交錯順序)")
        print(f"控制頻率: {CONTROL_RATE} Hz")
        print(f"PD 增益示例: Kp={FOLLOWER_GAINS[1][0]}, Kd={FOLLOWER_GAINS[1][1]}")
        print("夾爪：請另外啟動 follower_gripper_node.py")
        print("="*70)
    
    def _init_motors(self):
        """初始化馬達"""
        print(f"\n初始化左臂 ({LEFT_CAN_INTERFACE})...")
        for can_id, (motor_type, enabled) in FOLLOWER_ARM_CONFIG.items():
            if enabled:
                motor = DamMotor(can_id, motor_type, self.left_bus)
                motor.enable()
                self.left_motors[can_id] = motor
        print(f"左臂: {len(self.left_motors)} 個馬達")
        
        print(f"\n初始化右臂 ({RIGHT_CAN_INTERFACE})...")
        for can_id, (motor_type, enabled) in FOLLOWER_ARM_CONFIG.items():
            if enabled:
                motor = DamMotor(can_id, motor_type, self.right_bus)
                motor.enable()
                self.right_motors[can_id] = motor
        print(f"右臂: {len(self.right_motors)} 個馬達")
    
    def leader_command_callback(self, msg):
        """接收 Leader 指令 - 關鍵修正點"""
        try:
            self._leader_command_body(msg)
        except Exception as e:
            self._cb_err_count = getattr(self, '_cb_err_count', 0) + 1
            if self._cb_err_count <= 5 or self._cb_err_count % 200 == 0:
                print(f"⚠ leader callback 例外（已忽略）#{self._cb_err_count}: {e}")

    def _leader_command_body(self, msg):
        self.last_command_time = time.time()
        
        # /arm_command：J1-J7，14 關節，交錯順序 [L1,R1,...,L7,R7]
        if len(msg.position) < 14:
            return

        left_positions  = [msg.position[i] for i in range(0, 14, 2)]   # 0,2,...,12
        right_positions = [msg.position[i] for i in range(1, 14, 2)]   # 1,3,...,13

        # 更新目標（J1-J7；J8 已移至 follower_gripper_node）
        for can_id in range(1, 8):
            if can_id in FOLLOWER_ARM_CONFIG and FOLLOWER_ARM_CONFIG[can_id][1]:
                scale = JOINT_MAPPING_SCALE.get(can_id, 1.0)

                # 左臂（先夾限再濾波 → 目標永遠不超過極限）
                raw_target = self._clamp(can_id, left_positions[can_id - 1] * scale,
                                         self.left_at_limit, 'L')
                self.left_targets[can_id] = self.left_filters[can_id].update(raw_target)

                target_vel = (self.left_targets[can_id] - self.left_prev_targets[can_id]) * CONTROL_RATE
                self.left_target_vel[can_id] = target_vel
                self.left_prev_targets[can_id] = self.left_targets[can_id]

                # 右臂
                raw_target = self._clamp(can_id, right_positions[can_id - 1] * scale,
                                         self.right_at_limit, 'R')
                self.right_targets[can_id] = self.right_filters[can_id].update(raw_target)

                target_vel = (self.right_targets[can_id] - self.right_prev_targets[can_id]) * CONTROL_RATE
                self.right_target_vel[can_id] = target_vel
                self.right_prev_targets[can_id] = self.right_targets[can_id]
        
    def _clamp(self, can_id, value, at_limit_dict, side):
        """軟體角度極限：超過範圍就夾在極限值（停在原地、不下落）。"""
        if not ENABLE_JOINT_LIMITS or can_id not in self.joint_limits_rad:
            return value
        lo, hi = self.joint_limits_rad[can_id]
        clamped = min(max(value, lo), hi)
        hit = (clamped != value)
        # 只在「剛碰到極限」那一刻印一次警告，避免洗版
        if hit and not at_limit_dict[can_id]:
            edge = '下限' if value < lo else '上限'
            print(f"⚠ {side}臂 J{can_id} 觸及{edge} "
                  f"({np.rad2deg(clamped):.1f}°)，停在原地")
        at_limit_dict[can_id] = hit
        return clamped
    
    def control_loop(self):
        """控制迴圈"""
        try:
            self._control_loop_body()
        except Exception as e:
            self._loop_err_count = getattr(self, '_loop_err_count', 0) + 1
            if self._loop_err_count <= 5 or self._loop_err_count % 200 == 0:
                print(f"⚠ control_loop 例外（已忽略，迴圈繼續）#{self._loop_err_count}: {e}")

    def _control_loop_body(self):
        if time.time() - self.last_command_time > 1.0:
            for can_id, motor in self.left_motors.items():
                self.left_targets[can_id] = motor.pos
            for can_id, motor in self.right_motors.items():
                self.right_targets[can_id] = motor.pos
        
        # 左臂 —— 只用馬達內部 PD（外部力矩=0，避免雙重 PD 振盪）
        #   馬達內部會做 kp*(target-pos)+kd*(v_des-vel)，高頻又穩定。
        #   速度前饋透過 v_des 傳入，而非外部力矩。
        for can_id, motor in self.left_motors.items():
            target = self.left_targets[can_id]
            kp, kd = FOLLOWER_GAINS.get(can_id, (5, 1.0))
            v_des = self.left_target_vel[can_id] * VELOCITY_FEEDFORWARD
            motor.send_command(target, v_des, kp, kd, 0.0)

        # 右臂
        for can_id, motor in self.right_motors.items():
            target = self.right_targets[can_id]
            kp, kd = FOLLOWER_GAINS.get(can_id, (5, 1.0))
            v_des = self.right_target_vel[can_id] * VELOCITY_FEEDFORWARD
            motor.send_command(target, v_des, kp, kd, 0.0)
        
        self._read_feedback()
        self._publish_states()
    
    def _read_feedback(self):
        """讀取回饋"""
        try:
            while True:
                msg = self.left_bus.recv(timeout=0.0)
                if msg is None:
                    break
                can_id = msg.arbitration_id - FEEDBACK_ID_OFFSET
                if msg.arbitration_id >= FEEDBACK_ID_OFFSET and can_id in self.left_motors:
                    self.left_motors[can_id].parse_feedback(msg)
        except:
            pass
        
        try:
            while True:
                msg = self.right_bus.recv(timeout=0.0)
                if msg is None:
                    break
                can_id = msg.arbitration_id - FEEDBACK_ID_OFFSET
                if msg.arbitration_id >= FEEDBACK_ID_OFFSET and can_id in self.right_motors:
                    self.right_motors[can_id].parse_feedback(msg)
        except:
            pass
    
    def _publish_states(self):
        """發布狀態"""
        left_msg = JointState()
        left_msg.header.stamp = self.get_clock().now().to_msg()
        left_msg.name = [f'follower_left_joint{i}' for i in range(1, 9)]
        left_msg.position = [self.left_motors.get(i, type('obj', (), {'pos': 0.0})()).pos for i in range(1, 9)]
        self.left_state_pub.publish(left_msg)
        
        right_msg = JointState()
        right_msg.header.stamp = self.get_clock().now().to_msg()
        right_msg.name = [f'follower_right_joint{i}' for i in range(1, 9)]
        right_msg.position = [self.right_motors.get(i, type('obj', (), {'pos': 0.0})()).pos for i in range(1, 9)]
        self.right_state_pub.publish(right_msg)

        # 發布轉換後的控制器目標（action label）。control_loop 中的 watchdog 會在斷訊時
        # 把 left/right_targets 設成當前 motor.pos，所以這裡發的永遠是「實際下發的目標」。
        left_cmd = JointState()
        left_cmd.header.stamp = left_msg.header.stamp
        left_cmd.name = [f'follower_left_joint{i}' for i in range(1, 9)]
        left_cmd.position = [float(self.left_targets.get(i, 0.0)) for i in range(1, 9)]
        self.left_command_pub.publish(left_cmd)

        right_cmd = JointState()
        right_cmd.header.stamp = right_msg.header.stamp
        right_cmd.name = [f'follower_right_joint{i}' for i in range(1, 9)]
        right_cmd.position = [float(self.right_targets.get(i, 0.0)) for i in range(1, 9)]
        self.right_command_pub.publish(right_cmd)

    def safe_hold(self):
        """程式結束時主動發送『保持當前位置』，而不是放著讓馬達失控。"""
        print("\n" + "=" * 70)
        print("⚠ 程式即將結束：連續發送『保持當前位置』指令")
        print("★★ 請先用手扶住手臂！指令一旦停止，承重關節可能因重力下落。")
        print("=" * 70)
        try:
            for _ in range(15):
                for motors in (self.left_motors, self.right_motors):
                    for can_id, motor in motors.items():
                        kp, kd = FOLLOWER_GAINS.get(can_id, (5, 1.0))
                        motor.send_command(motor.pos, 0.0, kp, kd, 0.0)
                time.sleep(0.02)
        except Exception as e:
            print(f"保持指令送出時發生錯誤: {e}")


def main():
    rclpy.init()
    bridge = None
    try:
        bridge = DualArmBridgeFixed()
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        print("\n關閉中...")
    except Exception as e:
        print(f"\n✗ 發生未預期例外，程式結束: {e}")
    finally:
        if bridge is not None:
            bridge.safe_hold()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
