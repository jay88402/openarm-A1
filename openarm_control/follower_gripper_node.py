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

GRIPPER_CURRENT_LIMIT = 1193  # XL430-W250-T 硬體最大值，等效於取消上限

# 電流過載保護門檻（raw int16 單位，XL430 約 1 mA/unit）
# 觸發後完全停止電流檢查，僅依 leader 位置判斷何時解除
GRIPPER_OVERCURRENT_THRESHOLD = 800 # 觸發凍結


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
    ADDR_CURRENT_LIMIT       = 38
    ADDR_TORQUE_ENABLE       = 64
    ADDR_LED                 = 65
    ADDR_PROFILE_ACCELERATION = 108
    ADDR_PROFILE_VELOCITY    = 112
    ADDR_GOAL_POSITION       = 116
    ADDR_PRESENT_CURRENT     = 126
    ADDR_PRESENT_POSITION    = 132
    ADDR_PRESENT_TEMPERATURE = 146
    ADDR_HARDWARE_ERROR      = 70
    ADDR_SHUTDOWN            = 63
    OPERATING_MODE_POSITION  = 3

    # Shutdown 暫存器 bit 定義（XL430）
    # bit2=過熱, bit4=電擊, bit5=過載
    # 夾緊硬物會觸發 bit4/bit5 → 清掉這兩個，只保留過熱保護
    SHUTDOWN_OVERHEAT_ONLY   = 0x04   # 0b00000100

    def __init__(self, motor_id, port, packet, current_limit):
        self.motor_id = motor_id
        self.port = port
        self.packet = packet
        self.current_limit = current_limit
        self.present_deg = 0.0
        self.present_current = 0   # signed int16，raw 單位
        self.present_temperature = 0  # °C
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
        cur, comm, _ = self.packet.read2ByteTxRx(self.port, self.motor_id, addr)
        if comm != 0 or cur == value:
            return False
        self.packet.write2ByteTxRx(self.port, self.motor_id, addr, value)
        return True

    def setup(self):
        try:
            model, comm, _ = self.packet.read2ByteTxRx(self.port, self.motor_id, 0)
            if comm != 0:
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
            eeprom_changed |= self._eeprom_write2(self.ADDR_CURRENT_LIMIT,  self.current_limit)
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
        if not self.online:
            return
        try:
            raw, comm, _ = self.packet.read4ByteTxRx(
                self.port, self.motor_id, self.ADDR_PRESENT_POSITION)
            if comm == 0:
                self.present_deg = self.raw_to_deg(raw)
        except Exception:
            pass

    def read_current(self):
        if not self.online:
            return
        try:
            raw, comm, _ = self.packet.read2ByteTxRx(
                self.port, self.motor_id, self.ADDR_PRESENT_CURRENT)
            if comm == 0:
                self.present_current = raw if raw <= 32767 else raw - 65536
        except Exception:
            pass

    def read_temperature(self):
        if not self.online:
            return
        try:
            raw, comm, _ = self.packet.read1ByteTxRx(
                self.port, self.motor_id, self.ADDR_PRESENT_TEMPERATURE)
            if comm == 0:
                self.present_temperature = raw
        except Exception:
            pass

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

        self._running = True
        self._control_thread_handle = None

        print("\n" + "=" * 60)
        print("Follower Gripper Node 啟動")
        print(f"Port: {GRIPPER_PORT}  Baud: {GRIPPER_BAUD}  Rate: {GRIPPER_CONTROL_RATE}Hz")
        print("=" * 60)

        self._init_grippers()

        self.command_sub = self.create_subscription(
            JointState, '/gripper_command', self._on_joint_command, 10)
        self.state_pub = self.create_publisher(JointState, '/follower_gripper_state', 10)

        if self.grippers:
            self._control_thread_handle = threading.Thread(
                target=self._control_thread, daemon=True)
            self._control_thread_handle.start()
            print(f"\n✓ 夾爪節點就緒，訂閱 /gripper_command\n")
        else:
            print("\n⚠ 無夾爪上線，節點閒置（仍可接收指令）\n")

    def _init_grippers(self):
        print(f"\n初始化夾爪 ({GRIPPER_PORT}, Protocol {GRIPPER_PROTOCOL}, {GRIPPER_BAUD} bps)...")
        try:
            from dynamixel_sdk import PortHandler, PacketHandler
        except ImportError:
            print("  ✗ 缺少 dynamixel-sdk：pip3 install dynamixel-sdk")
            return

        set_ftdi_latency_1ms(GRIPPER_PORT)

        try:
            self.gripper_port = PortHandler(GRIPPER_PORT)
            self.gripper_packet = PacketHandler(GRIPPER_PROTOCOL)
            if not self.gripper_port.openPort():
                print(f"  ✗ 無法開啟 {GRIPPER_PORT}")
                self.gripper_port = None
                return
            if not self.gripper_port.setBaudRate(GRIPPER_BAUD):
                print(f"  ✗ 無法設定 Baud {GRIPPER_BAUD}")
                self.gripper_port.closePort()
                self.gripper_port = None
                return
        except Exception as e:
            print(f"  ✗ Port 初始化失敗: {e}")
            self.gripper_port = None
            return

        for side, mid in (('left', LEFT_GRIPPER_ID), ('right', RIGHT_GRIPPER_ID)):
            g = XL430Gripper(mid, self.gripper_port, self.gripper_packet, GRIPPER_CURRENT_LIMIT)
            if g.setup():
                self.grippers[side] = g
                self.gripper_targets_deg[side] = g.present_deg

        if not self.grippers:
            print("  ⚠ 沒有任何夾爪上線。")
        else:
            print(f"  ✓ 夾爪初始化完成：{list(self.grippers.keys())}")

    def _on_joint_command(self, msg: JointState):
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
                g.read_position()

                with self._lock:
                    was_oc = self.overcurrent_active[side]

                if cycle % GRIPPER_TEMP_READ_EVERY == 0:
                    g.read_temperature()
                if not was_oc:
                    # 正常狀態：讀電流，超標就凍結
                    g.read_current()
                    cur_abs = abs(g.present_current)
                    if cur_abs > GRIPPER_OVERCURRENT_THRESHOLD:
                        with self._lock:
                            self.overcurrent_active[side]  = True
                            self.frozen_target_deg[side]   = g.present_deg
                            self.gripper_targets_deg[side] = g.present_deg
                            self._oc_log_count[side]       = 0
                        self.get_logger().warn(
                            f'[夾爪] {side} 電流過大 ({cur_abs} raw)，'
                            f'凍結位置 {g.present_deg:.1f}°，等待 leader 鬆開')
                else:
                    # 凍結中：完全停止電流檢查，等 leader 訊號解除
                    with self._lock:
                        self._oc_log_count[side] += 1
                        cnt = self._oc_log_count[side]
                        frozen = self.frozen_target_deg[side]
                    if cnt % 50 == 0:
                        self.get_logger().warn(
                            f'[夾爪] {side} 凍結中 {frozen:.1f}°，等待 leader 鬆開')

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = ['left_gripper', 'right_gripper']
            left_deg  = self.grippers['left'].present_deg  if 'left'  in self.grippers else 0.0
            right_deg = self.grippers['right'].present_deg if 'right' in self.grippers else 0.0
            msg.position = [math.radians(left_deg), math.radians(right_deg)]
            self.state_pub.publish(msg)
        except Exception as e:
            err = getattr(self, '_err', 0) + 1
            self._err = err
            if err <= 5 or err % 200 == 0:
                self.get_logger().warn(f'gripper loop 例外 #{err}: {e}')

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
