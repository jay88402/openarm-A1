#!/usr/bin/env python3
"""
follower_gripper_node.py

獨立的 Follower 夾爪控制節點（XL430-W250-T, Protocol 2.0）。
訂閱 /gripper_command，將 Leader 夾爪角度映射到 Follower XL430，
並發布 /follower_gripper_state。

與 dual_arm_leader_follower_bridge_fixed.py 分離執行，互不干擾。
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
import threading
import time
import math
import os

# ==========================================
# 配置參數（與 bridge 保持一致）
# ==========================================

GRIPPER_PORT = '/dev/u2d2_gripper'
GRIPPER_BAUD = 115_200
GRIPPER_PROTOCOL = 2.0

LEFT_GRIPPER_ID = 1
RIGHT_GRIPPER_ID = 2

GRIPPER_CONTROL_RATE = 50   # Hz（115200 baud 下每週期 6 次串列收發約需 15~18ms）
GRIPPER_TEMP_READ_EVERY = 25  # 每 N 圈才讀一次溫度（溫度變化慢，省 2 次串列收發）

# 串列控制跑在獨立 thread（不用 rclpy timer）：
# timer 週期 ≤ 串列一圈耗時會讓 MultiThreadedExecutor 對「ready 但被占用」的
# callback 忙轉搶 GIL，把串列收發拖慢百倍（實測 50Hz 掉到 0.5Hz）。

# Follower 夾爪角度範圍（度）：(全合, 全開)
LEFT_GRIPPER_RANGE_DEG  = (0.0, -60.0)   # (全合, 全開)；全開改與右爪同幅度（原 -33.2 開太少）
RIGHT_GRIPPER_RANGE_DEG = (0.0, -60.0)   # (全合, 全開)

# Leader 夾爪角度範圍（弧度）：leader=0 對應 index0（全合），leader=max 對應 index1（全開）
LEFT_LEADER_GRIPPER_RANGE_RAD  = (0.0, 0.5)   # 與右爪同幅度（原 1.0 → 靈敏度只有右爪一半）
RIGHT_LEADER_GRIPPER_RANGE_RAD = (0.0, -0.5)

# 夾爪出力上限 = PWM Limit (addr 36)，範圍 0~885（885 = 100%，出廠預設）。
# ★ 這才是真正會生效的硬體力量天花板。舊版寫的 CURRENT_LIMIT=1193 是對著
#   不存在的 addr 38，從來沒送出去過，而且 1193 也超出 885 的合法範圍。
# 論文 2×2 實驗的「硬體力量上限」維度就掃這個值：
#   GRIPPER_PWM_LIMIT=300 python3 gripper_node.py   → 約 34% 出力
GRIPPER_PWM_LIMIT = int(os.environ.get('GRIPPER_PWM_LIMIT', '885'))

# 過載凍結門檻，比對 |Present Load|（0.1% 單位，滿量程 1000）。
# ★ 舊值 1000 等於要求 100% 負載 —— 實際上幾乎不可能觸發，也就是說
#   「有規則式夾持力限制」和「沒有」兩組的行為一直是相同的。做 2×2 實驗前
#   這個值一定要先量過並調到會真的觸發的範圍。
#   量法：夾住硬物，看 GUI 的「負載」欄穩定在多少，門檻取其 60~80%。
#   350 ≈ 35% 負載，是個起點，不是量過的值。
GRIPPER_LOAD_THRESHOLD = int(os.environ.get('GRIPPER_LOAD_THRESHOLD', '350'))
GRIPPER_OVERCURRENT_THRESHOLD = GRIPPER_LOAD_THRESHOLD  # 舊名別名

# 過載凍結開關（論文 2×2 實驗用：有/無規則式夾持力限制）
#   GRIPPER_OC_PROTECT=0 ros2 run ... → 關閉凍結；預設開啟
GRIPPER_OC_ENABLED = os.environ.get('GRIPPER_OC_PROTECT', '1') != '0'

# 連線健康度 / 自動重連
GRIPPER_OFFLINE_AFTER_FAILS  = 5    # 連續 N 次串列無回應即判定該顆離線（50Hz → 約 0.1s）
GRIPPER_RECONNECT_INTERVAL_S = 0.5  # 斷線後每 N 秒重試一次（重開 port + setup）


# 夾爪「夾緊方向」的符號（+1：角度增大為夾緊；-1：角度減小為夾緊）
# 由範圍設定自動推導（index0=全合、index1=全開）：全合角度較大 → 夾緊方向 +1。
# 改夾爪方向時只需改上面的 RANGE，這裡會自動跟上。
GRIPPER_CLOSE_SIGN = {
    'left':  +1 if LEFT_GRIPPER_RANGE_DEG[0]  > LEFT_GRIPPER_RANGE_DEG[1]  else -1,
    'right': +1 if RIGHT_GRIPPER_RANGE_DEG[0] > RIGHT_GRIPPER_RANGE_DEG[1] else -1,
}

# /gripper_command 格式：position[0] = 左夾爪（rad），position[1] = 右夾爪（rad）

# ==========================================
# XL430 夾爪控制類別
# ==========================================

class XL430Gripper:
    """單顆 XL430（或其他 X-series）夾爪控制。位置模式（Operating Mode = 3）。"""
    ADDR_OPERATING_MODE      = 11
    # ★ 位址更正（2026-10 查 ROBOTIS e-Manual 確認）
    #   XL430-W250 的 EEPROM 是 ... 34 Min Voltage → 36 PWM Limit → 44 Velocity Limit，
    #   **沒有 addr 38**。有 Current Limit(38) / Present Current(126, 1mA) 的是 XL330。
    #   XL430 的 Operating Mode 清單裡沒有 Current Control Mode —— 它沒有電流感測硬體。
    #   舊版寫 ADDR_CURRENT_LIMIT=38：_eeprom_write2 讀 addr 38 失敗 → 直接 return False
    #   → 那個「取消電流上限」的設定從來沒有送出去過。實際天花板一直是出廠的 885。
    ADDR_PWM_LIMIT           = 36    # RW, 0~885, 0.113% —— 夾爪真正的出力上限
    ADDR_TORQUE_ENABLE       = 64
    ADDR_LED                 = 65
    ADDR_PROFILE_ACCELERATION = 108
    ADDR_PROFILE_VELOCITY    = 112
    ADDR_GOAL_POSITION       = 116
    # ★ addr 126 在 XL430 是 Present Load（R, -1000~1000, 單位 0.1%），不是電流。
    #   它由 PWM 工作比推算，是扭矩的無因次代理量，不能當 mA 也不能當 Nm 解讀。
    ADDR_PRESENT_LOAD        = 126
    ADDR_PRESENT_POSITION    = 132
    ADDR_PRESENT_TEMPERATURE = 146
    ADDR_HARDWARE_ERROR      = 70
    ADDR_SHUTDOWN            = 63
    OPERATING_MODE_POSITION  = 3

    # Shutdown 暫存器 bit 定義（XL430）
    # bit2=過熱, bit4=電擊, bit5=過載
    # 夾緊硬物會觸發 bit4/bit5 → 清掉這兩個，只保留過熱保護
    SHUTDOWN_OVERHEAT_ONLY   = 0x04   # 0b00000100

    def __init__(self, motor_id, port, packet, pwm_limit):
        self.motor_id = motor_id
        self.port = port
        self.packet = packet
        self.pwm_limit = max(0, min(885, int(pwm_limit)))
        self.present_deg = 0.0
        self.present_load = 0      # Present Load, signed, -1000~1000 (0.1%)
        self.present_temperature = 0  # °C
        self.hardware_error = 0       # addr 70，週期性更新供除錯 GUI 顯示
        self.online = False

    @staticmethod
    def deg_to_raw(deg):
        return int(round((deg + 180.0) / 360.0 * 4095))

    @staticmethod
    def raw_to_deg(raw):
        return raw / 4095.0 * 360.0 - 180.0

    # ------------------------------------------------------------------
    # EEPROM 保護：讀後比對，值相同就跳過寫入
    # XL430 EEPROM 壽命約 100,000 次；RAM 暫存器（addr>=64）無限制
    # ------------------------------------------------------------------

    def _eeprom_write1(self, addr, value):
        cur, comm, _ = self.packet.read1ByteTxRx(self.port, self.motor_id, addr)
        if comm != 0 or cur == value:
            return False
        self.packet.write1ByteTxRx(self.port, self.motor_id, addr, value)
        return True

    def _eeprom_write2(self, addr, value):
        """寫 2-byte EEPROM。★ 失敗一定要出聲。

        舊版讀不到就靜默 return False —— 結果是對著不存在的 addr 38 寫了幾個月，
        沒有任何訊息，而使用者一直以為上限已經設好了。設定失敗比沒設定更危險，
        因為它會給人錯誤的安全感。
        """
        cur, comm, err = self.packet.read2ByteTxRx(self.port, self.motor_id, addr)
        if comm != 0:
            print(f"  ⚠ 夾爪 ID {self.motor_id}: 讀取 addr {addr} 失敗 "
                  f"(comm={comm}) —— 這個位址在本型號上可能不存在，設定未生效")
            return False
        if cur == value:
            return False
        _, wcomm, werr = self.packet.write2ByteTxRx(self.port, self.motor_id, addr, value)
        if wcomm != 0 or werr != 0:
            print(f"  ⚠ 夾爪 ID {self.motor_id}: 寫入 addr {addr}={value} 失敗 "
                  f"(comm={wcomm}, err={werr}) —— 可能超出合法範圍或 torque 未關閉")
            return False
        return True

    def setup(self, verbose=True):
        try:
            model, comm, _ = self.packet.read2ByteTxRx(self.port, self.motor_id, 0)
            if comm != 0:
                if verbose:
                    print(f"  ✗ 夾爪 ID {self.motor_id} 沒回應")
                return False

            hw_err, _, _ = self.packet.read1ByteTxRx(self.port, self.motor_id, self.ADDR_HARDWARE_ERROR)
            if hw_err:
                print(f"  ⚠ 夾爪 ID {self.motor_id} Hardware Error=0x{hw_err:02X}，執行 REBOOT 清除...")
                self.packet.reboot(self.port, self.motor_id)
                time.sleep(0.5)
                print(f"  ✓ 夾爪 ID {self.motor_id} REBOOT 完成")

            # EEPROM 寫入前必須關 Torque
            self.packet.write1ByteTxRx(self.port, self.motor_id, self.ADDR_TORQUE_ENABLE, 0)
            time.sleep(0.01)

            # EEPROM 暫存器：讀後比對，只在值不同時才寫
            eeprom_changed  = self._eeprom_write1(self.ADDR_OPERATING_MODE, self.OPERATING_MODE_POSITION)
            eeprom_changed |= self._eeprom_write2(self.ADDR_PWM_LIMIT,     self.pwm_limit)
            eeprom_changed |= self._eeprom_write1(self.ADDR_SHUTDOWN,       self.SHUTDOWN_OVERHEAT_ONLY)
            if eeprom_changed:
                time.sleep(0.01)

            # RAM 暫存器：可自由寫入
            self.packet.write4ByteTxRx(self.port, self.motor_id, self.ADDR_PROFILE_VELOCITY,    0)
            self.packet.write4ByteTxRx(self.port, self.motor_id, self.ADDR_PROFILE_ACCELERATION, 0)
            self.packet.write1ByteTxRx(self.port, self.motor_id, self.ADDR_TORQUE_ENABLE, 1)
            self.packet.write1ByteTxRx(self.port, self.motor_id, self.ADDR_LED, 1)

            raw, comm, _ = self.packet.read4ByteTxRx(self.port, self.motor_id, self.ADDR_PRESENT_POSITION)
            if comm == 0:
                self.present_deg = self.raw_to_deg(raw)

            self.online = True
            eeprom_status = 'EEPROM 已更新' if eeprom_changed else 'EEPROM 無需寫入'
            print(f"  ✓ 夾爪 ID {self.motor_id}  (XL430, model={model})  "
                  f"init at {self.present_deg:.1f}°  [{eeprom_status}]")
            return True
        except Exception as e:
            if verbose:
                print(f"  ✗ 夾爪 ID {self.motor_id} setup 失敗: {e}")
            return False

    def write_goal(self, deg):
        if not self.online:
            return
        try:
            raw = max(0, min(4095, self.deg_to_raw(deg)))
            self.packet.write4ByteTxRx(self.port, self.motor_id, self.ADDR_GOAL_POSITION, raw)
        except Exception:
            pass

    def read_position(self):
        """讀目前位置。回傳 True=通訊成功；False=無回應（呼叫端用來判定離線）。"""
        if not self.online:
            return False
        try:
            raw, comm, _ = self.packet.read4ByteTxRx(
                self.port, self.motor_id, self.ADDR_PRESENT_POSITION)
            if comm == 0:
                self.present_deg = self.raw_to_deg(raw)
                return True
            return False
        except Exception:
            return False

    def read_load(self):
        """讀 Present Load（addr 126）。單位 0.1%，範圍 -1000~1000。

        這是 XL430 唯一的出力回授。負值代表反向出力，取絕對值才是「出多少力」。
        它不是電流，也不是 Nm —— 寫論文時要標成無因次負載比例。
        """
        if not self.online:
            return False
        try:
            raw, comm, _ = self.packet.read2ByteTxRx(
                self.port, self.motor_id, self.ADDR_PRESENT_LOAD)
            if comm == 0:
                self.present_load = raw if raw <= 32767 else raw - 65536
                return True
            return False
        except Exception:
            return False

    # 舊名別名，避免既有呼叫端壞掉
    read_current = read_load

    @property
    def present_current(self):
        """相容用別名。實際語義是 Present Load（0.1%），不是電流。"""
        return self.present_load

    def read_temperature(self):
        if not self.online:
            return False
        try:
            raw, comm, _ = self.packet.read1ByteTxRx(
                self.port, self.motor_id, self.ADDR_PRESENT_TEMPERATURE)
            if comm == 0:
                self.present_temperature = raw
                return True
            return False
        except Exception:
            return False

    def read_hardware_error(self):
        """讀 Hardware Error Status（addr 70）。供除錯 GUI 顯示。

        bit2=過熱, bit4=電擊, bit5=過載。setup() 只在初始化讀一次，
        但夾爪在運轉中同樣會累積錯誤位元 —— 那正是「夾到某個角度就異常」
        這類問題最直接的證據，所以改成週期性讀取。
        """
        if not self.online:
            return False
        try:
            raw, comm, _ = self.packet.read1ByteTxRx(
                self.port, self.motor_id, self.ADDR_HARDWARE_ERROR)
            if comm == 0:
                self.hardware_error = raw
                return True
            return False
        except Exception:
            return False

    def torque_off(self):
        try:
            self.packet.write1ByteTxRx(self.port, self.motor_id, self.ADDR_TORQUE_ENABLE, 0)
            self.packet.write1ByteTxRx(self.port, self.motor_id, self.ADDR_LED, 0)
        except Exception:
            pass


def set_ftdi_latency_1ms(port_path):
    basename = os.path.basename(port_path)
    sysfs = f"/sys/bus/usb-serial/devices/{basename}/latency_timer"
    try:
        with open(sysfs, 'r') as f:
            cur = f.read().strip()
        if cur != '1':
            with open(sysfs, 'w') as f:
                f.write('1')
            print(f"✓ {port_path} FTDI latency_timer: {cur}ms → 1ms")
    except FileNotFoundError:
        pass
    except PermissionError:
        print(f"⚠ 無法設定 FTDI latency（需 root）：sudo sh -c 'echo 1 > {sysfs}'")


# ==========================================
# 夾爪節點
# ==========================================

class FollowerGripperNode(Node):
    def __init__(self):
        super().__init__('follower_gripper_node')

        self.grippers = {}
        self.gripper_targets_deg = {}
        self.gripper_port = None
        self.gripper_packet = None
        self.last_command_time = time.time()
        self._lock = threading.Lock()

        # 電流過載保護狀態
        self.overcurrent_active  = {'left': False, 'right': False}
        self.frozen_target_deg   = {'left': 0.0,   'right': 0.0}
        self._oc_log_count       = {'left': 0,     'right': 0}

        # 連線健康度 / 自動重連狀態
        self._fail_count       = {'left': 0, 'right': 0}   # 每顆連續通訊失敗次數
        self._offline_logged   = {'left': False, 'right': False}
        self._last_reconnect   = 0.0                        # 上次重連嘗試時刻（monotonic）
        self._link_down_logged = False                      # 斷線 ERROR 只吼一次

        self._running = True
        self._control_thread_handle = None

        print("\n" + "=" * 60)
        print("Follower Gripper Node 啟動")
        print(f"Port: {GRIPPER_PORT}  Baud: {GRIPPER_BAUD}  Rate: {GRIPPER_CONTROL_RATE}Hz")
        print("=" * 60)

        # 首次連線（失敗也沒關係，控制 thread 會持續自動重連）
        self._try_connect(verbose=True)

        self.command_sub = self.create_subscription(
            JointState, '/gripper_command', self._on_joint_command, 10)
        self.state_pub = self.create_publisher(JointState, '/follower_gripper_state', 10)

        # 除錯用診斷 topic（bridge --gui 會訂閱）。
        # 用 JointState 而不是自訂 msg：純粹為了不動 package.xml / CMakeLists，
        # 語義靠 name 欄位自我說明（{side}_temp_c、{side}_current_raw…）。
        # /follower_gripper_state 的語義維持不變，收資料端完全不受影響。
        self.diag_pub = self.create_publisher(JointState, '/follower_gripper_diag', 10)

        # ---- 緊急停止 ----
        # 收到 /estop=true 就凍結：停止接受新目標，維持當前位置不動。
        # 刻意「不」torque off —— 卸力會讓夾持中的物件直接掉落，
        # 而且手臂還撐著、夾爪卻鬆開，是更難預期的狀態。
        from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                               DurabilityPolicy)
        from std_msgs.msg import Bool
        self.estop = False
        estop_qos = QoSProfile(depth=1,
                               reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Bool, '/estop', self._on_estop, estop_qos)

        # 控制 thread 一律啟動：即使目前沒有夾爪上線，也要能在 U2D2 復歸後自動重連。
        # （舊版只有初始化成功才起 thread，掉線後就永遠閒置、不再嘗試。）
        self._control_thread_handle = threading.Thread(
            target=self._control_thread, daemon=True)
        self._control_thread_handle.start()
        if self.grippers:
            print(f"\n✓ 夾爪節點就緒，訂閱 /gripper_command")
            print(f"  PWM Limit (addr 36) : {GRIPPER_PWM_LIMIT}/885 "
                  f"({GRIPPER_PWM_LIMIT / 885 * 100:.0f}% 出力上限)")
            print(f"  過載凍結            : "
                  + (f'開啟，門檻 |Load| > {GRIPPER_LOAD_THRESHOLD}/1000 '
                     f'({GRIPPER_LOAD_THRESHOLD / 10:.0f}%)'
                     if GRIPPER_OC_ENABLED else '關閉 (GRIPPER_OC_PROTECT=0)'))
            print(f"  力矩回授            : Present Load (addr 126, 0.1% 單位, "
                  f"非 mA 非 Nm)\n")
        else:
            print("\n⚠ 目前無夾爪上線，節點持續重連中…（/gripper_command 已就緒）\n")

    def _teardown_port(self):
        """關閉並丟棄目前的 port handler（掉線或重連前呼叫，舊 fd 已失效）。"""
        if self.gripper_port is not None:
            try:
                self.gripper_port.closePort()
            except Exception:
                pass
        self.gripper_port = None
        self.gripper_packet = None

    def _try_connect(self, verbose=False):
        """開 port + setup 兩顆夾爪。任一顆上線回傳 True。

        可重複呼叫：啟動時 verbose=True 印完整過程；控制 thread 的自動重連
        verbose=False，避免馬達長時間沒電時每 2 秒洗版（改由節點 log 節流輸出）。
        """
        if verbose:
            print(f"\n初始化夾爪 ({GRIPPER_PORT}, Protocol {GRIPPER_PROTOCOL}, {GRIPPER_BAUD} bps)...")
        try:
            from dynamixel_sdk import PortHandler, PacketHandler
        except ImportError:
            print("  ✗ 缺少 dynamixel-sdk：pip3 install dynamixel-sdk")
            return False

        # 每次（重）連都用全新的 handler；重連前先關掉舊的
        self._teardown_port()
        set_ftdi_latency_1ms(GRIPPER_PORT)

        try:
            port = PortHandler(GRIPPER_PORT)
            packet = PacketHandler(GRIPPER_PROTOCOL)
            if not port.openPort():
                if verbose:
                    print(f"  ✗ 無法開啟 {GRIPPER_PORT}")
                return False
            if not port.setBaudRate(GRIPPER_BAUD):
                if verbose:
                    print(f"  ✗ 無法設定 Baud {GRIPPER_BAUD}")
                port.closePort()
                return False
        except Exception as e:
            if verbose:
                print(f"  ✗ Port 初始化失敗: {e}")
            return False

        self.gripper_port = port
        self.gripper_packet = packet

        grippers = {}
        targets = {}
        for side, mid in (('left', LEFT_GRIPPER_ID), ('right', RIGHT_GRIPPER_ID)):
            g = XL430Gripper(mid, port, packet, GRIPPER_PWM_LIMIT)
            if g.setup(verbose=verbose):
                grippers[side] = g
                targets[side] = g.present_deg

        if not grippers:
            self._teardown_port()
            if verbose:
                print("  ⚠ 沒有任何夾爪上線。")
            return False

        with self._lock:
            self.grippers = grippers
            for side, deg in targets.items():
                self.gripper_targets_deg[side] = deg
                self._fail_count[side] = 0
                self._offline_logged[side] = False
                # 重連後解除任何殘留的過載凍結（新 session 重新判斷）
                self.overcurrent_active[side] = False
        if verbose:
            print(f"  ✓ 夾爪初始化完成：{list(grippers.keys())}")
        return True

    def _on_estop(self, msg):
        active = bool(msg.data)
        if active == self.estop:
            return
        self.estop = active
        if active:
            # 把目標鎖在當前實測位置，夾持力維持不變，物件不會掉
            with self._lock:
                for side, g in self.grippers.items():
                    if g is not None and g.online:
                        self.gripper_targets_deg[side] = g.present_deg
            self.get_logger().error(
                '🛑 收到緊急停止 —— 夾爪凍結在當前位置（未卸力，夾持中的物件不會掉）')
        else:
            self.get_logger().warn('緊急停止已解除，夾爪恢復跟隨 leader')

    def _on_joint_command(self, msg: JointState):
        # 緊急停止期間完全忽略新指令，目標維持在凍結時鎖定的位置
        if self.estop:
            return
        try:
            if len(msg.position) < 2:
                return
            l_raw, r_raw = msg.position[0], msg.position[1]
            left_deg  = _map_gripper(l_raw, LEFT_LEADER_GRIPPER_RANGE_RAD,  LEFT_GRIPPER_RANGE_DEG)
            right_deg = _map_gripper(r_raw, RIGHT_LEADER_GRIPPER_RANGE_RAD, RIGHT_GRIPPER_RANGE_DEG)
            with self._lock:
                self.last_command_time = time.time()
                if self.grippers:
                    for side, new_deg in (('left', left_deg), ('right', right_deg)):
                        if self.overcurrent_active[side]:
                            frozen = self.frozen_target_deg[side]
                            sign   = GRIPPER_CLOSE_SIGN[side]
                            # sign*(new_deg - frozen) < 0 → leader 比鎖定位置更開
                            if sign * (new_deg - frozen) < 0:
                                # leader 鬆開 → 解除凍結，跟隨
                                self.overcurrent_active[side] = False
                                self.gripper_targets_deg[side] = new_deg
                                self.get_logger().info(
                                    f'[夾爪] {side} leader 鬆開，恢復跟隨')
                            else:
                                # leader 比鎖定位置更合或相同 → 停在鎖定位置
                                self.gripper_targets_deg[side] = frozen
                        else:
                            self.gripper_targets_deg[side] = new_deg
            n = getattr(self, '_log_n', 0) + 1
            self._log_n = n
            if n % 50 == 1:
                rl  = self.grippers['left'].present_deg     if 'left'  in self.grippers else 0.0
                rr  = self.grippers['right'].present_deg    if 'right' in self.grippers else 0.0
                cl  = self.grippers['left'].present_current   if 'left'  in self.grippers else 0
                cr  = self.grippers['right'].present_current  if 'right' in self.grippers else 0
                tl  = self.grippers['left'].present_temperature  if 'left'  in self.grippers else 0
                tr  = self.grippers['right'].present_temperature if 'right' in self.grippers else 0
                self.get_logger().info(
                    f'leader L={l_raw:.3f}rad R={r_raw:.3f}rad  '
                    f'→ target L={left_deg:.1f}° R={right_deg:.1f}°  '
                    f'present L={rl:.1f}° R={rr:.1f}°  '
                    f'current L={cl} R={cr}  '
                    f'temp L={tl}°C R={tr}°C')
        except Exception as e:
            self.get_logger().warn(f'gripper_command 解析失敗: {e}')

    def _control_thread(self):
        """獨立串列控制 thread：自己節拍，不經過 rclpy executor。"""
        period = 1.0 / GRIPPER_CONTROL_RATE
        next_t = time.monotonic()
        cycle = 0
        while self._running and rclpy.ok():
            self._control_cycle(cycle)
            cycle += 1
            next_t += period
            now = time.monotonic()
            if next_t > now:
                time.sleep(next_t - now)
            else:
                next_t = now  # 落後就重新對齊，不追趕

    def _control_cycle(self, cycle):
        # ---- 未連線：節流嘗試重連，期間不發布 state ----
        # 不發布（而非發假值）→ 下游 hold-last-value 的取用端與 `ros2 topic hz`
        # 會立刻看得出夾爪斷了，不會把凍結的舊角度當成真實回饋錄進資料。
        if not self.grippers:
            now = time.monotonic()
            if now - self._last_reconnect >= GRIPPER_RECONNECT_INTERVAL_S:
                self._last_reconnect = now
                if self._try_connect(verbose=False):
                    self.get_logger().warn('[夾爪] 重新連線成功，恢復發布 state ✓')
                    self._link_down_logged = False
                elif not self._link_down_logged:
                    self.get_logger().error(
                        f'[夾爪] 無法連線 {GRIPPER_PORT}（U2D2 掉線或馬達無電源？），'
                        f'每 {GRIPPER_RECONNECT_INTERVAL_S:g}s 重試中…')
                    self._link_down_logged = True
            return

        try:
            with self._lock:
                stale = (time.time() - self.last_command_time) > 1.0
                if stale:
                    for side, g in self.grippers.items():
                        self.gripper_targets_deg[side] = g.present_deg
                targets = dict(self.gripper_targets_deg)

            # 先寫目標再讀回饋：goal 更新不被同週期的讀取拖延
            for side, g in self.grippers.items():
                g.write_goal(targets.get(side, g.present_deg))

            for side, g in self.grippers.items():
                ok = g.read_position()
                # 通訊健康度：連續失敗累計，達門檻判定該顆離線（不再發布其 state）
                if ok:
                    if self._offline_logged[side]:
                        self.get_logger().warn(f'[夾爪] {side} 通訊恢復，重新納入發布 ✓')
                    self._fail_count[side] = 0
                    self._offline_logged[side] = False
                else:
                    self._fail_count[side] += 1
                    if (self._fail_count[side] >= GRIPPER_OFFLINE_AFTER_FAILS
                            and not self._offline_logged[side]):
                        self.get_logger().error(
                            f'[夾爪] {side} 連續 {self._fail_count[side]} 次無回應，'
                            f'判定離線，暫停發布其 state')
                        self._offline_logged[side] = True

                with self._lock:
                    was_oc = self.overcurrent_active[side]

                if cycle % GRIPPER_TEMP_READ_EVERY == 0:
                    g.read_temperature()
                    g.read_hardware_error()
                # 不論是否凍結都讀負載：凍結時正是夾住物品的時刻，資料不能斷
                load_ok = g.read_load()
                if not was_oc:
                    # 正常狀態：超標就凍結（僅在讀取成功時判斷，避免拿舊值誤觸發）
                    if load_ok and GRIPPER_OC_ENABLED:
                        cur_abs = abs(g.present_load)
                        if cur_abs > GRIPPER_LOAD_THRESHOLD:
                            with self._lock:
                                self.overcurrent_active[side]  = True
                                self.frozen_target_deg[side]   = g.present_deg
                                self.gripper_targets_deg[side] = g.present_deg
                                self._oc_log_count[side]       = 0
                            self.get_logger().warn(
                                f'[夾爪] {side} 負載過大 ({cur_abs}/1000 = '
                                f'{cur_abs / 10.0:.0f}%)，'
                                f'凍結位置 {g.present_deg:.1f}°，等待 leader 鬆開')
                else:
                    # 凍結中：不再做門檻判斷（負載仍持續讀取並發布），等 leader 訊號解除
                    with self._lock:
                        self._oc_log_count[side] += 1
                        cnt = self._oc_log_count[side]
                        frozen = self.frozen_target_deg[side]
                    if cnt % 50 == 0:
                        self.get_logger().warn(
                            f'[夾爪] {side} 凍結中 {frozen:.1f}°，等待 leader 鬆開')

            # ---- 全部馬達失聯 → 關 port、進入重連流程 ----
            if all(self._fail_count[s] >= GRIPPER_OFFLINE_AFTER_FAILS for s in self.grippers):
                self.get_logger().error('[夾爪] 全部馬達失聯，關閉 port 進入自動重連')
                with self._lock:
                    self.grippers = {}
                self._teardown_port()
                self._last_reconnect = time.monotonic()
                self._link_down_logged = False
                return

            # ---- 只發布「線上且新鮮」的馬達；無任何線上者則不發 ----
            names, positions, efforts = [], [], []
            for side in ('left', 'right'):
                g = self.grippers.get(side)
                if g is None or self._fail_count[side] >= GRIPPER_OFFLINE_AFTER_FAILS:
                    continue
                names.append(f'{side}_gripper')
                positions.append(math.radians(g.present_deg))
                # Present Load 原始讀值（0.1% 單位，非 Nm；position 語義不變）
                efforts.append(float(g.present_load))
            if names:
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = names
                msg.position = positions
                msg.effort = efforts
                self.state_pub.publish(msg)

            self._publish_diag()
        except Exception as e:
            err = getattr(self, '_err', 0) + 1
            self._err = err
            if err <= 5 or err % 200 == 0:
                self.get_logger().warn(f'gripper loop 例外 #{err}: {e}')

    def _publish_diag(self):
        """發布除錯診斷（bridge --gui 訂閱）。與 state topic 分開，避免污染
        收資料端依賴的 /follower_gripper_state 語義。

        離線的那一側一律發 {side}_online = 0，讓 GUI 分得出「掉線」與「靜止」。
        """
        names, values = [], []
        with self._lock:
            targets = dict(self.gripper_targets_deg)
            oc = dict(self.overcurrent_active)
        for side in ('left', 'right'):
            g = self.grippers.get(side)
            online = 1.0 if (g is not None and g.online
                             and self._fail_count[side] < GRIPPER_OFFLINE_AFTER_FAILS) else 0.0
            load = float(g.present_load) if g else 0.0
            names += [f'{side}_online', f'{side}_temp_c',
                      f'{side}_load_raw', f'{side}_current_raw',   # 後者為相容別名
                      f'{side}_target_deg', f'{side}_hw_error', f'{side}_overcurrent']
            values += [
                online,
                float(g.present_temperature) if g else 0.0,
                load, load,
                float(targets.get(side, 0.0)),
                float(g.hardware_error) if g else 0.0,
                1.0 if oc.get(side) else 0.0,
            ]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        # 回報自己收到的 estop 狀態，讓 GUI 能確認緊急停止真的送達
        # （而不是只顯示「我按了」）
        names.append('estop')
        values.append(1.0 if self.estop else 0.0)
        # 實驗參數一併發出：每一集錄下來的資料都能回溯當時的夾持力設定，
        # 不必靠筆記本記「這批是哪一組」。
        names += ['pwm_limit', 'load_threshold', 'oc_enabled', 'load_fullscale']
        values += [float(GRIPPER_PWM_LIMIT), float(GRIPPER_LOAD_THRESHOLD),
                   1.0 if GRIPPER_OC_ENABLED else 0.0, 1000.0]
        msg.name = names
        msg.position = values
        self.diag_pub.publish(msg)

    def shutdown(self):
        # 先停控制 thread，避免跟 torque_off 同時操作串列埠
        self._running = False
        if self._control_thread_handle is not None:
            self._control_thread_handle.join(timeout=2.0)
        print("\n關閉夾爪 torque...")
        for g in self.grippers.values():
            g.torque_off()
        if self.gripper_port is not None:
            try:
                self.gripper_port.closePort()
            except Exception:
                pass


# ==========================================
# 工具函式
# ==========================================

def _map_gripper(leader_rad, leader_range_rad, follower_range_deg):
    """將 leader 夾爪角度（rad）線性映射到 follower 夾爪角度（deg）。"""
    l_lo, l_hi = leader_range_rad
    f_lo, f_hi = follower_range_deg
    if l_hi == l_lo:
        return f_lo
    ratio = (leader_rad - l_lo) / (l_hi - l_lo)
    ratio = max(0.0, min(1.0, ratio))
    return f_lo + ratio * (f_hi - f_lo)


# ==========================================
# 主程式
# ==========================================

def main():
    rclpy.init()
    node = None
    try:
        node = FollowerGripperNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        print("\n關閉中...")
    finally:
        if node is not None:
            node.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
