#!/usr/bin/env python3
"""
leader_motor_monitor.py

Leader 16 顆馬達（MX-64 / MX-28, Protocol 1.0）的狀態檢視工具。
唯讀：只發 READ 指令，不寫任何暫存器、不碰 torque / LED / EEPROM。

用法：
  python3 leader_motor_monitor.py              # 快照：設定 + 即時狀態表格
  python3 leader_motor_monitor.py --full       # 攤開每顆馬達的全部暫存器
  python3 leader_motor_monitor.py --watch      # 即時刷新表格（預設 5Hz，Ctrl-C 離開）
  python3 leader_motor_monitor.py --watch --hz 20
  python3 leader_motor_monitor.py --id 3 --full   # 只看單顆（可搭配任何模式）
  python3 leader_motor_monitor.py --no-color

MX-28（ID 9~16）沒有電流感測（無 addr 68），只有 Present Load（PWM 推估的負載%）。
Protocol 1.0 也沒有 Hardware Error 暫存器，錯誤只能從 status 封包的 error byte 取得。

⚠ 串列埠不能兩個 process 同時開：跑之前要先停掉
  leader_dual_arm_ros2_publisher.py。

馬達表（ID / 名稱 / 型號 / 方向 / 限位）直接沿用 leader_dual_arm_ros2_publisher.py
的 MOTOR_CONFIG，改那邊這裡就會跟著變。
"""

import argparse
import os
import sys
import time
import unicodedata

# 沿用 publisher 的馬達表與埠設定（該檔有 __main__ guard，import 不會有副作用）
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import leader_dual_arm_ros2_publisher as leader

PORT     = leader.PORT
BAUDRATE = leader.BAUDRATE
PROTOCOL = leader.PROTOCOL

# ==========================================
# Dynamixel Protocol 1.0 控制表（MX-28 / MX-64）
# ==========================================
# 分成三個連續區塊一次讀完，而不是逐個暫存器讀：
#   EEPROM  addr 0~23  (24 bytes)
#   RAM     addr 24~49 (26 bytes)
#   MX-64   addr 68~73 (6 bytes)  ← Present Current 只有 MX-64/106 有
# 每顆馬達 3 次串列收發（逐暫存器讀要 20+ 次）。

EEPROM_BLOCK   = (0, 24)
RAM_BLOCK      = (24, 26)
MX64_BLOCK     = (68, 6)     # Current(68) / TorqueCtrlMode(70) / GoalTorque(71) / GoalAccel(73)
ADDR_GOAL_ACCEL = 73          # MX-28 沒有 68~71，只單獨讀這個

MODEL_NAMES = {
    29: 'MX-28', 30: 'MX-28(2.0)',
    310: 'MX-64', 311: 'MX-64(2.0)',
    320: 'MX-106', 321: 'MX-106(2.0)',
    12: 'AX-12', 28: 'RX-28', 64: 'RX-64',
}

# 有 Present Current(addr 68) 的型號
HAS_CURRENT = {310, 311, 320, 321}

# Protocol 1.0 狀態封包的 error byte（Alarm LED / Shutdown 也是同一組 bit）
ERROR_BITS = [
    (0x01, '輸入電壓'),
    (0x02, '角度限位'),
    (0x04, '過熱'),
    (0x08, '指令範圍'),
    (0x10, 'Checksum'),
    (0x20, '過載'),
    (0x40, '指令錯誤'),
]

STATUS_RETURN = {0: '不回應', 1: '僅回應READ', 2: '全部回應'}


# ==========================================
# 單位換算
# ==========================================

def u16(d, i):
    return d[i] | (d[i + 1] << 8)


def s16(v):
    return v - 65536 if v > 32767 else v


def decode_speed(raw):
    """Present Speed → rpm（bit10 = 方向，單位 0.114 rpm）。"""
    mag = raw & 0x3FF
    rpm = mag * 0.114
    return -rpm if raw & 0x400 else rpm


def decode_load(raw):
    """Present Load → %（bit10 = 方向，0~1023 對應 0~100%）。"""
    mag = raw & 0x3FF
    pct = mag / 1023.0 * 100.0
    return -pct if raw & 0x400 else pct


def decode_current_ma(raw):
    """MX-64 Present Current → mA（4.5mA/unit，2048 為零點）。"""
    return 4.5 * (raw - 2048)


def torque_pct(raw):
    """Torque Limit / Max Torque（0~1023）→ %。"""
    return raw / 1023.0 * 100.0


def baud_bps(raw):
    return int(2_000_000 / (raw + 1)) if raw != 0 else 0


def decode_flags(byte):
    if not byte:
        return []
    return [name for bit, name in ERROR_BITS if byte & bit]


# ==========================================
# 顏色
# ==========================================

def dwidth(s):
    """終端顯示寬度：中文/全形字元佔 2 格，len() 只算 1。"""
    return sum(2 if unicodedata.east_asian_width(ch) in 'WF' else 1 for ch in s)


def pad(s, width, right=False):
    """依顯示寬度補空白（欄位對齊）。上色要在 pad 之後做，否則 ANSI 碼會被算進寬度。"""
    fill = ' ' * max(0, width - dwidth(s))
    return fill + s if right else s + fill


class C:
    RESET = '\033[0m'
    DIM   = '\033[2m'
    BOLD  = '\033[1m'
    RED   = '\033[31m'
    GREEN = '\033[32m'
    YELLOW= '\033[33m'
    CYAN  = '\033[36m'

    @classmethod
    def disable(cls):
        for k in ('RESET', 'DIM', 'BOLD', 'RED', 'GREEN', 'YELLOW', 'CYAN'):
            setattr(cls, k, '')


def temp_color(temp, limit):
    if limit and temp >= limit - 10:
        return C.RED
    if temp >= 55:
        return C.YELLOW
    return ''


def volt_color(v, vmin, vmax):
    if vmin and v < vmin:
        return C.RED
    if vmax and v > vmax:
        return C.RED
    if vmin and v < vmin + 0.5:
        return C.YELLOW
    return ''


def load_color(pct):
    a = abs(pct)
    if a >= 60:
        return C.RED
    if a >= 30:
        return C.YELLOW
    return ''


# ==========================================
# 讀取
# ==========================================

class LeaderBus:
    def __init__(self):
        from dynamixel_sdk import PortHandler, PacketHandler
        self.port = PortHandler(PORT)
        self.packet = PacketHandler(PROTOCOL)
        if not self.port.openPort():
            raise RuntimeError(
                f"無法開啟 {PORT}\n"
                f"  → leader_dual_arm_ros2_publisher.py 是不是還在跑？"
                f"（串列埠不能兩個 process 同時開）")
        if not self.port.setBaudRate(BAUDRATE):
            self.port.closePort()
            raise RuntimeError(f"無法設定 Baud {BAUDRATE}")
        self.bulk = None

    def close(self):
        try:
            self.port.closePort()
        except Exception:
            pass

    def read_block(self, motor_id, addr, length):
        """讀一段連續暫存器 → (data:list|None, error_byte)。"""
        data, comm, err = self.packet.readTxRx(self.port, motor_id, addr, length)
        if comm != 0:
            return None, 0
        return data, err

    def scan(self, ids):
        """讀 model number 判斷在線。回傳 {id: model}。"""
        found = {}
        for mid in ids:
            model, comm, _ = self.packet.read2ByteTxRx(self.port, mid, 0)
            if comm == 0:
                found[mid] = model
        return found

    def read_errors(self, ids):
        """用 ping 取回每顆的 error byte（BulkRead 不回傳 error，watch 模式要另外抓）。"""
        errs = {}
        for mid in ids:
            _, comm, err = self.packet.ping(self.port, mid)
            if comm == 0:
                errs[mid] = err
        return errs

    def read_full(self, motor_id):
        """單顆馬達的完整狀態。回線失敗回 None。"""
        eep, err1 = self.read_block(motor_id, *EEPROM_BLOCK)
        if eep is None:
            return None
        ram, err2 = self.read_block(motor_id, *RAM_BLOCK)
        if ram is None:
            return None

        model = u16(eep, 0)
        m = {
            'id': motor_id,
            'model': model,
            'model_name': MODEL_NAMES.get(model, f'?({model})'),
            'firmware': eep[2],
            'baud': baud_bps(eep[4]),
            'return_delay_us': eep[5] * 2,
            'cw_limit_raw': u16(eep, 6),
            'ccw_limit_raw': u16(eep, 8),
            'temp_limit': eep[11],
            'volt_min': eep[12] / 10.0,
            'volt_max': eep[13] / 10.0,
            'max_torque': u16(eep, 14),
            'status_return': eep[16],
            'alarm_led': eep[17],
            'shutdown': eep[18],
            'multi_turn_offset': s16(u16(eep, 20)),
            'resolution_divider': eep[22],

            # RAM（base = 24）
            'torque_enable': ram[0],
            'led': ram[1],
            'd_gain': ram[2],
            'i_gain': ram[3],
            'p_gain': ram[4],
            'goal_pos_raw': u16(ram, 6),
            'moving_speed': u16(ram, 8),
            'torque_limit': u16(ram, 10),
            'pos_raw': u16(ram, 12),
            'speed_raw': u16(ram, 14),
            'load_raw': u16(ram, 16),
            'speed_rpm': decode_speed(u16(ram, 14)),
            'load_pct': decode_load(u16(ram, 16)),
            'volt': ram[18] / 10.0,
            'temp': ram[19],
            'registered': ram[20],
            'moving': ram[22],
            'lock': ram[23],
            'punch': u16(ram, 24),

            'error': err1 | err2,
            'current_ma': None,
            'torque_ctrl_mode': None,
            'goal_torque': None,
            'goal_accel': None,
            '_eeprom': eep,
            '_ram': ram,
        }

        if model in HAS_CURRENT:
            # MX-64/106：addr 68~73 = Current(2) / TorqueCtrlMode(1) / GoalTorque(2) / GoalAccel(1)
            extra, _ = self.read_block(motor_id, *MX64_BLOCK)
            if extra is not None:
                m['current_raw'] = u16(extra, 0)
                m['current_ma'] = decode_current_ma(u16(extra, 0))
                m['torque_ctrl_mode'] = extra[2]
                m['goal_torque'] = u16(extra, 3)
                m['goal_accel'] = extra[5]
        else:
            # MX-28 沒有 Current/GoalTorque，但一樣有 Goal Acceleration
            extra, _ = self.read_block(motor_id, ADDR_GOAL_ACCEL, 1)
            if extra is not None:
                m['goal_accel'] = extra[0]

        m['deg'] = leader.raw_to_deg(m['pos_raw'])
        m['deg_proj'] = leader._apply_position_processing(motor_id, m['pos_raw'])
        m['goal_deg'] = leader.raw_to_deg(m['goal_pos_raw'])
        return m

    # ---- watch 模式：BulkRead 一次拿完所有馬達的即時狀態 ----

    def setup_bulk(self, ids):
        """addr 36~43 連續 8 bytes：位置/速度/負載/電壓/溫度，一次收發全部馬達。"""
        from dynamixel_sdk import GroupBulkRead
        leader._patch_protocol1_bulkread()
        self.bulk = GroupBulkRead(self.port, self.packet)
        for mid in ids:
            if not self.bulk.addParam(mid, 36, 8):
                self.bulk = None
                return False
        return True

    def read_live(self, ids):
        """回傳 {id: dict}；BulkRead 失敗時退回逐顆讀。"""
        out = {}
        if self.bulk is not None and self.bulk.txRxPacket() == 0:
            for mid in ids:
                if not self.bulk.isAvailable(mid, 36, 8):
                    continue
                d = [self.bulk.getData(mid, 36 + i, 1) for i in range(8)]
                out[mid] = self._live_from_bytes(mid, d)
            if out:
                return out

        for mid in ids:
            d, err = self.read_block(mid, 36, 8)
            if d is not None:
                out[mid] = self._live_from_bytes(mid, d, err)
        return out

    def _live_from_bytes(self, mid, d, err=0):
        pos_raw = u16(d, 0)
        return {
            'id': mid,
            'pos_raw': pos_raw,
            'deg': leader.raw_to_deg(pos_raw),
            'deg_proj': leader._apply_position_processing(mid, pos_raw),
            'speed_rpm': decode_speed(u16(d, 2)),
            'load_pct': decode_load(u16(d, 4)),
            'volt': d[6] / 10.0,
            'temp': d[7],
            'error': err,
        }


# ==========================================
# 輸出
# ==========================================

def cfg_of(mid):
    return leader.MOTOR_CONFIG.get(mid, {})


def print_snapshot(bus, ids):
    print(f"\n{C.BOLD}Leader 馬達快照{C.RESET}  "
          f"{C.DIM}{PORT} @ {BAUDRATE}bps  Protocol {PROTOCOL}{C.RESET}")

    motors = {}
    missing = []
    for mid in ids:
        m = bus.read_full(mid)
        if m is None:
            missing.append(mid)
        else:
            motors[mid] = m

    if not motors:
        print(f"\n{C.RED}✗ 沒有任何馬達回應。{C.RESET}"
              f" 檢查電源、USB（{PORT}）、以及 publisher 是否還佔著串列埠。")
        return

    _print_live_table(motors, ids)

    # ---- 設定（EEPROM / 增益）----
    # 註：MX 的 26/27/28 是 D/I/P Gain。publisher 的 setup_motors() 把它們當成
    #     AX/RX 的 Compliance Margin/Slope 在寫，所以這裡看到的 P/I/D 會是它寫進去的值。
    print(f"\n{C.BOLD}設定{C.RESET}  {C.DIM}(P/I/D = addr 28/27/26){C.RESET}")
    hdr = (f"{'ID':>3} {pad('名稱', NAME_W)} {pad('型號', 8)} {pad('韌體', 4, True)} "
           f"{'TrqLim':>7} {'MaxTrq':>7} {'P':>4} {'I':>4} {'D':>4} "
           f"{pad('溫限', 5, True)} {pad('電壓範圍', 11, True)}  {'Torque':<6}")
    print(C.DIM + hdr + C.RESET)
    for mid in ids:
        m = motors.get(mid)
        if not m:
            continue
        name = pad(cfg_of(mid).get('name', f'ID{mid}'), NAME_W)
        te = f"{C.GREEN}ON {C.RESET}" if m['torque_enable'] else f"{C.DIM}off{C.RESET}"
        print(f"{mid:>3} {name} {pad(m['model_name'], 8)} {m['firmware']:>4} "
              f"{torque_pct(m['torque_limit']):>6.1f}% {torque_pct(m['max_torque']):>6.1f}% "
              f"{m['p_gain']:>4} {m['i_gain']:>4} {m['d_gain']:>4} "
              f"{m['temp_limit']:>4}° {m['volt_min']:>5.1f}~{m['volt_max']:.1f}V "
              f"     {te}")

    # ---- 保護設定（Shutdown / Alarm）----
    print(f"\n{C.BOLD}保護設定{C.RESET} {C.DIM}(Shutdown = 觸發後馬達自動關 torque){C.RESET}")
    for mid in ids:
        m = motors.get(mid)
        if not m:
            continue
        sd = '/'.join(decode_flags(m['shutdown'])) or '(無)'
        al = '/'.join(decode_flags(m['alarm_led'])) or '(無)'
        name = pad(cfg_of(mid).get('name', f'ID{mid}'), NAME_W)
        print(f"{C.DIM}{mid:>3} {name}{C.RESET} "
              f"Shutdown: {pad(sd, 22)} AlarmLED: {al}")

    # ---- 錯誤旗標 ----
    errs = [(mid, m) for mid, m in motors.items() if m['error']]
    if errs:
        print(f"\n{C.BOLD}{C.RED}錯誤旗標{C.RESET}")
        for mid, m in errs:
            name = pad(cfg_of(mid).get('name', f'ID{mid}'), NAME_W)
            print(f"{C.RED}  ✗ ID {mid:>2} {name} "
                  f"{'/'.join(decode_flags(m['error']))}{C.RESET}")
    else:
        print(f"\n{C.GREEN}✓ 所有在線馬達皆無錯誤旗標{C.RESET}")

    if missing:
        names = ', '.join(f"ID{i}({cfg_of(i).get('name', '?')})" for i in missing)
        print(f"\n{C.RED}✗ 沒回應：{names}{C.RESET}")

    print(f"\n{C.DIM}在線 {len(motors)}/{len(ids)}{C.RESET}")


NAME_W = 14


def _row(addr, name, raw, decoded=''):
    d = f"  {C.CYAN}→{C.RESET} {decoded}" if decoded else ''
    return f"    {C.DIM}[{addr:>2}]{C.RESET} {pad(name, 22)} {raw:>6}{d}"


def print_full(bus, ids):
    """每顆馬達的完整暫存器攤開（raw + 換算值）。"""
    print(f"\n{C.BOLD}Leader 馬達完整暫存器{C.RESET}  "
          f"{C.DIM}{PORT} @ {BAUDRATE}bps  Protocol {PROTOCOL}{C.RESET}")

    n_ok = 0
    for mid in ids:
        m = bus.read_full(mid)
        name = cfg_of(mid).get('name', f'ID{mid}')
        if m is None:
            print(f"\n{C.RED}━━ ID {mid}  {name}  —— 沒回應 ——{C.RESET}")
            continue
        n_ok += 1
        e, r = m['_eeprom'], m['_ram']

        print(f"\n{C.BOLD}━━ ID {mid}  {name}  {m['model_name']}  "
              f"fw{m['firmware']}{C.RESET}  "
              f"{C.DIM}({cfg_of(mid).get('joint', '?')}){C.RESET}")

        print(f"  {C.BOLD}EEPROM{C.RESET}")
        print(_row(0,  'Model Number', m['model'], m['model_name']))
        print(_row(2,  'Firmware Version', m['firmware']))
        print(_row(3,  'ID', e[3], '與掃描 ID 不符！' if e[3] != mid else ''))
        print(_row(4,  'Baud Rate', e[4], f"{m['baud']:,} bps"))
        print(_row(5,  'Return Delay Time', e[5], f"{m['return_delay_us']} µs"))
        print(_row(6,  'CW Angle Limit', m['cw_limit_raw'],
                   f"{leader.raw_to_deg(m['cw_limit_raw']):.1f}°"))
        print(_row(8,  'CCW Angle Limit', m['ccw_limit_raw'],
                   f"{leader.raw_to_deg(m['ccw_limit_raw']):.1f}°"))
        print(_row(11, 'Temperature Limit', e[11], f"{e[11]}°C"))
        print(_row(12, 'Min Voltage Limit', e[12], f"{m['volt_min']:.1f}V"))
        print(_row(13, 'Max Voltage Limit', e[13], f"{m['volt_max']:.1f}V"))
        print(_row(14, 'Max Torque', m['max_torque'],
                   f"{torque_pct(m['max_torque']):.1f}%"))
        print(_row(16, 'Status Return Level', e[16],
                   STATUS_RETURN.get(e[16], '?')))
        print(_row(17, 'Alarm LED', e[17],
                   '/'.join(decode_flags(e[17])) or '(無)'))
        print(_row(18, 'Shutdown', e[18],
                   '/'.join(decode_flags(e[18])) or '(無)'))
        print(_row(20, 'Multi Turn Offset', m['multi_turn_offset']))
        print(_row(22, 'Resolution Divider', m['resolution_divider']))

        print(f"  {C.BOLD}RAM{C.RESET}")
        print(_row(24, 'Torque Enable', r[0], 'ON' if r[0] else 'off'))
        print(_row(25, 'LED', r[1], '亮' if r[1] else '滅'))
        print(_row(26, 'D Gain', m['d_gain']))
        print(_row(27, 'I Gain', m['i_gain']))
        print(_row(28, 'P Gain', m['p_gain']))
        print(_row(30, 'Goal Position', m['goal_pos_raw'], f"{m['goal_deg']:.1f}°"))
        print(_row(32, 'Moving Speed', m['moving_speed'],
                   '0 = 不限速' if m['moving_speed'] == 0
                   else f"{m['moving_speed'] * 0.114:.1f} rpm"))
        print(_row(34, 'Torque Limit', m['torque_limit'],
                   f"{torque_pct(m['torque_limit']):.1f}%"))
        print(_row(36, 'Present Position', m['pos_raw'],
                   f"{m['deg']:.1f}°   (專案座標 {m['deg_proj']:.1f}°)"))
        print(_row(38, 'Present Speed', m['speed_raw'], f"{m['speed_rpm']:.1f} rpm"))
        print(_row(40, 'Present Load', m['load_raw'],
                   f"{m['load_pct']:.1f}%  ({'CW' if m['load_raw'] & 0x400 else 'CCW'})"))
        print(_row(42, 'Present Voltage', r[18], f"{m['volt']:.1f}V"))
        print(_row(43, 'Present Temperature', r[19], f"{m['temp']}°C"))
        print(_row(44, 'Registered', m['registered'],
                   '有待執行指令' if m['registered'] else ''))
        print(_row(46, 'Moving', m['moving'], '運動中' if m['moving'] else '靜止'))
        print(_row(47, 'Lock', m['lock'], 'EEPROM 已鎖' if m['lock'] else '未鎖'))
        print(_row(48, 'Punch', m['punch']))

        if m['current_ma'] is not None:
            print(f"  {C.BOLD}MX-64 專屬{C.RESET}")
            print(_row(68, 'Present Current', m['current_raw'],
                       f"{m['current_ma']:.0f} mA"))
            print(_row(70, 'Torque Ctrl Mode', m['torque_ctrl_mode'],
                       '力矩模式' if m['torque_ctrl_mode'] else '位置模式'))
            print(_row(71, 'Goal Torque', m['goal_torque']))
            print(_row(73, 'Goal Acceleration', m['goal_accel'],
                       '0 = 不限加速' if m['goal_accel'] == 0 else ''))
        else:
            print(f"  {C.BOLD}其他{C.RESET}  {C.DIM}(MX-28 無電流感測 / 力矩模式){C.RESET}")
            if m['goal_accel'] is not None:
                print(_row(73, 'Goal Acceleration', m['goal_accel'],
                           '0 = 不限加速' if m['goal_accel'] == 0 else ''))

        flags = decode_flags(m['error'])
        fc = C.RED if flags else C.GREEN
        print(f"  {C.BOLD}狀態封包 error byte{C.RESET}  "
              f"{fc}0x{m['error']:02X}  {'/'.join(flags) or '(無錯誤)'}{C.RESET}")

    print(f"\n{C.DIM}在線 {n_ok}/{len(ids)}{C.RESET}")


def _print_live_table(motors, ids):
    has_cur = any(m.get('current_ma') is not None for m in motors.values())
    print(f"\n{C.BOLD}即時狀態{C.RESET}")
    hdr = (f"{'ID':>3} {pad('名稱', NAME_W)} {pad('角度', 7, True)} "
           f"{pad('專案角', 7, True)} {pad('raw', 5, True)} {pad('速度', 9, True)} "
           f"{pad('負載', 7, True)} {pad('電壓', 6, True)} {pad('溫度', 5, True)}")
    if has_cur:
        hdr += f" {pad('電流', 9, True)}"
    hdr += "  錯誤"
    print(C.DIM + hdr + C.RESET)

    for mid in ids:
        m = motors.get(mid)
        name = pad(cfg_of(mid).get('name', f'ID{mid}'), NAME_W)
        if not m:
            print(f"{C.RED}{mid:>3} {name} —— 沒回應 ——{C.RESET}")
            continue

        tc = temp_color(m['temp'], m.get('temp_limit'))
        vc = volt_color(m['volt'], m.get('volt_min'), m.get('volt_max'))
        lc = load_color(m['load_pct'])
        flags = decode_flags(m['error'])
        fs = (C.RED + '/'.join(flags) + C.RESET) if flags else f"{C.GREEN}·{C.RESET}"

        line = (f"{mid:>3} {name} "
                f"{m['deg']:>6.1f}° {m['deg_proj']:>6.1f}° {m['pos_raw']:>5} "
                f"{m['speed_rpm']:>6.1f}rpm "
                f"{lc}{m['load_pct']:>6.1f}%{C.RESET} "
                f"{vc}{m['volt']:>5.1f}V{C.RESET} "
                f"{tc}{m['temp']:>4}°{C.RESET}")
        if has_cur:
            cur = m.get('current_ma')
            line += f" {cur:>7.0f}mA" if cur is not None else f" {'—':>8} "
        line += f"  {fs}"
        print(line)


def watch(bus, ids, hz):
    found = bus.scan(ids)
    if not found:
        print(f"{C.RED}✗ 沒有任何馬達回應。{C.RESET}")
        return
    live_ids = [i for i in ids if i in found]
    bulk_ok = bus.setup_bulk(live_ids)

    period = 1.0 / hz
    err_every = max(1, int(hz * 2))   # 每 ~2 秒用 ping 刷新一次錯誤旗標
    frame = 0
    errors = {}
    t0 = time.monotonic()
    print('\033[?25l', end='')  # 藏游標
    try:
        while True:
            data = bus.read_live(live_ids)
            if frame % err_every == 0:
                errors = bus.read_errors(live_ids)
            for mid, m in data.items():
                m['error'] = errors.get(mid, 0)
            frame += 1
            elapsed = time.monotonic() - t0

            print('\033[H\033[J', end='')  # 回到左上、清畫面
            mode = 'BulkRead' if bulk_ok else '逐顆讀'
            print(f"{C.BOLD}Leader 馬達即時監看{C.RESET}  "
                  f"{C.DIM}{PORT}  {hz}Hz  {mode}  "
                  f"frame {frame}  {elapsed:.0f}s  Ctrl-C 離開{C.RESET}")
            _print_live_table(data, live_ids)

            dropped = [i for i in live_ids if i not in data]
            if dropped:
                print(f"\n{C.RED}✗ 本輪掉線：{dropped}{C.RESET}")

            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        print('\033[?25h', end='')  # 還原游標
        print()


# ==========================================
# 主程式
# ==========================================

def main():
    ap = argparse.ArgumentParser(
        description='Leader 馬達狀態檢視（唯讀，不寫任何暫存器）')
    ap.add_argument('--watch', action='store_true', help='即時刷新表格')
    ap.add_argument('--full', action='store_true',
                    help='攤開每顆馬達的全部暫存器（raw + 換算值）')
    ap.add_argument('--hz', type=float, default=5.0, help='watch 刷新率（預設 5）')
    ap.add_argument('--id', type=int, action='append',
                    help='只看指定 ID（可重複，例如 --id 3 --id 5）')
    ap.add_argument('--no-color', action='store_true')
    args = ap.parse_args()

    if args.no_color or not sys.stdout.isatty():
        C.disable()

    ids = args.id if args.id else list(leader.ALL_MOTOR_IDS)
    unknown = [i for i in ids if i not in leader.MOTOR_CONFIG]
    if unknown:
        print(f"{C.YELLOW}⚠ ID {unknown} 不在 MOTOR_CONFIG 裡，仍會嘗試讀取{C.RESET}")

    try:
        from dynamixel_sdk import PortHandler  # noqa: F401
    except ImportError:
        print("✗ 缺少 dynamixel-sdk：pip3 install dynamixel-sdk")
        sys.exit(1)

    try:
        bus = LeaderBus()
    except RuntimeError as e:
        print(f"{C.RED}✗ {e}{C.RESET}")
        sys.exit(1)

    try:
        if args.watch:
            watch(bus, ids, args.hz)
        elif args.full:
            print_full(bus, ids)
        else:
            print_snapshot(bus, ids)
    finally:
        bus.close()


if __name__ == '__main__':
    main()
