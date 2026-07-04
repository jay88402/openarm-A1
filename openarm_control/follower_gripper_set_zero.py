#!/usr/bin/env python3
"""
follower_gripper_set_zero.py

把兩顆 follower 夾爪（XL430, ID 1/2）的「當前實體位置」校成讀值 0°。
原理：調整 Homing Offset（EEPROM addr 20，斷電保存），讓 Present Position
在當前位置讀出 2048 raw（= 本專案 deg 轉換的 0°）。

用法：
  1. 先停掉 follower_gripper_node.py（不能同時佔用串列埠！）
  2. 把兩邊夾爪手動擺到你要當 0° 的位置
  3. python3 follower_gripper_set_zero.py
  4. 依提示確認後寫入；完成後夾爪 torque 保持關閉

⚠ 校零之後，follower_gripper_node.py 的 LEFT/RIGHT_GRIPPER_RANGE_DEG
  是舊座標系的值，必須同步平移（腳本結束時會印出每邊該加的 delta）。

限制：XL430 位置模式下 Homing Offset 有效範圍 ±1024 raw（±90°）。
      若當前位置離 0° 超過 90°，該側會跳過並提示改用機構重新組裝對位。
"""

import sys
import time

PORT     = '/dev/u2d2_gripper'
BAUD     = 115_200
PROTOCOL = 2.0

GRIPPERS = {'left': 1, 'right': 2}

ADDR_TORQUE_ENABLE    = 64
ADDR_HOMING_OFFSET    = 20    # EEPROM, 4 bytes, signed
ADDR_PRESENT_POSITION = 132

RAW_CENTER = 2048             # raw 2048 ≈ 0°（raw/4095*360-180 的座標系）
HOMING_LIMIT = 1024           # 位置模式下 Homing Offset 有效範圍 ±1024 raw


def s32(v):
    """4-byte unsigned → signed"""
    return v - 0x100000000 if v > 0x7FFFFFFF else v


def raw_to_deg(raw):
    return raw / 4095.0 * 360.0 - 180.0


def main():
    try:
        from dynamixel_sdk import PortHandler, PacketHandler
    except ImportError:
        print("✗ 缺少 dynamixel-sdk：pip3 install dynamixel-sdk")
        sys.exit(1)

    port = PortHandler(PORT)
    packet = PacketHandler(PROTOCOL)
    if not port.openPort() or not port.setBaudRate(BAUD):
        print(f"✗ 無法開啟 {PORT}（follower_gripper_node 是不是還在跑？）")
        sys.exit(1)

    print("=" * 60)
    print("Follower 夾爪零點校正（Homing Offset, 斷電保存）")
    print(f"Port: {PORT}  Baud: {BAUD}")
    print("=" * 60)
    print("⚠ 確認 follower_gripper_node.py 已停止，且夾爪已擺到目標 0° 位置")

    # 先全部讀一遍，讓使用者確認再寫
    plan = {}
    for side, mid in GRIPPERS.items():
        _, comm, _ = packet.ping(port, mid)
        if comm != 0:
            print(f"  ✗ {side} (ID {mid}) 沒回應，跳過")
            continue
        pos_raw, comm, _ = packet.read4ByteTxRx(port, mid, ADDR_PRESENT_POSITION)
        off_raw, comm2, _ = packet.read4ByteTxRx(port, mid, ADDR_HOMING_OFFSET)
        if comm != 0 or comm2 != 0:
            print(f"  ✗ {side} (ID {mid}) 讀取失敗，跳過")
            continue
        pos, old_off = s32(pos_raw), s32(off_raw)
        delta = RAW_CENTER - pos                  # 要讓讀值變 2048 需要的位移
        new_off = old_off + delta
        print(f"  {side:5s} (ID {mid})  現在 {raw_to_deg(pos):+7.2f}°  "
              f"homing {old_off:+5d} → {new_off:+5d}  (位移 {delta*360/4095:+.2f}°)")
        if abs(new_off) > HOMING_LIMIT:
            print(f"        ✗ 超出位置模式 Homing Offset 範圍 ±{HOMING_LIMIT}"
                  f"（±90°），跳過。請先把夾爪擺到離 0° 讀值 90° 內，"
                  f"或拆下馬達轉盤重新對位。")
            continue
        plan[side] = (mid, new_off, delta)

    if not plan:
        print("\n沒有可校正的夾爪，結束。")
        port.closePort()
        sys.exit(1)

    ans = input(f"\n要寫入 {list(plan.keys())} 的零點嗎？[y/N] ").strip().lower()
    if ans != 'y':
        print("已取消，未寫入任何東西。")
        port.closePort()
        return

    print()
    for side, (mid, new_off, delta) in plan.items():
        # EEPROM 寫入前必須關 torque
        packet.write1ByteTxRx(port, mid, ADDR_TORQUE_ENABLE, 0)
        time.sleep(0.02)
        packet.write4ByteTxRx(port, mid, ADDR_HOMING_OFFSET, new_off & 0xFFFFFFFF)
        time.sleep(0.05)

        # 驗證：重讀 present position，應該接近 0°
        pos_raw, comm, _ = packet.read4ByteTxRx(port, mid, ADDR_PRESENT_POSITION)
        if comm == 0:
            new_deg = raw_to_deg(s32(pos_raw))
            ok = abs(new_deg) < 1.0
            print(f"  {'✓' if ok else '⚠'} {side:5s} (ID {mid}) 校零後讀值 "
                  f"{new_deg:+.2f}°{'' if ok else '（不在 ±1° 內，請檢查）'}")
        else:
            print(f"  ⚠ {side} (ID {mid}) 寫入後驗證讀取失敗")

    print("\n" + "=" * 60)
    print("完成（torque 保持關閉，開 follower_gripper_node 會自動上電）。")
    print("⚠ 記得同步平移 follower_gripper_node.py 的 RANGE 常數：")
    for side, (mid, new_off, delta) in plan.items():
        d = delta * 360 / 4095
        name = 'LEFT_GRIPPER_RANGE_DEG ' if side == 'left' else 'RIGHT_GRIPPER_RANGE_DEG'
        print(f"    {name}：兩個值各加 {d:+.2f}")
    print("=" * 60)
    port.closePort()


if __name__ == '__main__':
    main()
