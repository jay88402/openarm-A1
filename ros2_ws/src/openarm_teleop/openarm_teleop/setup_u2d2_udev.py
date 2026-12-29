#!/usr/bin/env python3
"""
⚠ 型號務必寫對：夾爪是 XL430-W250-T，不是 XL330。

   兩者的控制表不同，而且差在最要命的地方：
     XL330 : addr 38 = Current Limit (mA),  addr 126 = Present Current (mA)
     XL430 : addr 38 = 不存在,              addr 126 = Present Load (0.1%)
   XL430 連 Current Control Mode 都沒有 —— 它沒有電流感測硬體。

   本檔早期誤寫 XL330，gripper_node.py 就照著設了 ADDR_CURRENT_LIMIT=38，
   結果那個「電流上限」從來沒有生效過，而且過載門檻也拿錯了量綱。
   文件上的型號名不是註解，是會被人照抄去寫暫存器位址的。

setup_u2d2_udev.py - 自動辨識並設定 U2D2 udev rule

做的事：
  1. 掃描所有 /dev/ttyUSB* 裝置
  2. 取得每顆 U2D2 的 serial number
  3. 對每顆嘗試 leader（Protocol 1.0 @ 1Mbps, 16 顆 MX）和
     夾爪（Protocol 2.0 @ 115200, 2 顆 XL430-W250-T）辨識
  4. 產生 udev rule 並安裝
  5. reload + trigger

跑完後拔插 USB，兩條 symlink 就會出現：
  /dev/u2d2_leader   → 永遠指向 leader 那顆 U2D2
  /dev/u2d2_gripper  → 永遠指向夾爪那顆 U2D2

使用：
  python3 setup_u2d2_udev.py

★ 在容器裡跑也可以（容器有 dynamixel-sdk，主機通常沒有），但 udev 規則是「主機」的
  設定：容器裡的 /etc/udev 寫了也沒用，udevadm reload 也碰不到主機的 udevd。
  所以偵測到在容器內時，規則只會寫到本檔旁邊的 99-u2d2.rules（repo 是 bind mount，
  主機看得到），再由你在主機上執行印出來的那三行指令安裝。

  規則是用 U2D2 的 USB 序號比對的，跟插哪個孔、哪台電腦無關 —— 換新機器時直接
  把舊機器的 /etc/udev/rules.d/99-u2d2.rules 複製過去也行，不必重跑本工具。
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

import subprocess
import sys
import os
import glob

# 辨識用的設定（要跟主程式一致）
LEADER_PROTOCOL = 1.0
LEADER_BAUD = 1_000_000
LEADER_ID_RANGE = range(1, 17)
LEADER_MIN_MATCH = 8           # 至少找到 8 顆才算 leader（避免誤判）

GRIPPER_PROTOCOL = 2.0
GRIPPER_BAUD = 115_200
GRIPPER_ID_RANGE = range(1, 5)
GRIPPER_MIN_MATCH = 1

UDEV_RULE_PATH = "/etc/udev/rules.d/99-u2d2.rules"
HERE = os.path.dirname(os.path.abspath(__file__))
# 規則檔寫到 ros2_ws/config/（跟 hardware_map 同一處），不寫在本檔旁邊：
# ros2 run 時本檔在 install/ 底下，主機上不好找、重新 build 也會被蓋掉。
try:
    from identify_hardware import config_dir as _config_dir
except ImportError:
    def _config_dir():
        return os.environ.get("OPENARM_CONFIG_DIR") or HERE
LOCAL_RULE_PATH = os.path.join(_config_dir(), "99-u2d2.rules")


def in_container():
    """粗略判斷是否在 docker 容器內。容器內寫 /etc/udev 不會影響主機。"""
    if os.path.exists("/.dockerenv"):
        return True
    try:
        with open("/proc/1/cgroup") as f:
            return any(k in f.read() for k in ("docker", "containerd", "kubepods"))
    except Exception:
        return False


def list_ttyusb_devices():
    return sorted(glob.glob('/dev/ttyUSB*'))


def _serial_from_sysfs(dev_path):
    """不靠 udevadm：從 /sys/class/tty/ttyUSBn/device 往上找 USB 裝置的 serial。
    容器映像不一定裝了 udevadm，但 /sys 一定在。"""
    p = os.path.realpath(f"/sys/class/tty/{os.path.basename(dev_path)}/device")
    for _ in range(8):
        cand = os.path.join(p, "serial")
        if os.path.isfile(cand) and os.path.exists(os.path.join(p, "idVendor")):
            try:
                with open(cand) as f:
                    return f.read().strip() or None
            except Exception:
                return None
        parent = os.path.dirname(p)
        if parent == p:
            break
        p = parent
    return None


def get_serial(dev_path):
    """從 udevadm info 抽出 USB serial；沒有 udevadm 就讀 sysfs。"""
    try:
        out = subprocess.run(
            ['udevadm', 'info', '-a', '-n', dev_path],
            capture_output=True, text=True, timeout=5
        ).stdout
        for line in out.splitlines():
            line = line.strip()
            if line.startswith('ATTRS{serial}=='):
                return line.split('"')[1]
    except Exception:
        pass
    return _serial_from_sysfs(dev_path)


def count_motors(dev_path, protocol, baud, id_range):
    """在指定 baud + protocol 下掃 id_range，回傳找到的馬達數。"""
    try:
        from dynamixel_sdk import PortHandler, PacketHandler
    except ImportError:
        print("❌ 缺少 dynamixel-sdk：pip3 install dynamixel-sdk")
        sys.exit(1)

    port = PortHandler(dev_path)
    packet = PacketHandler(protocol)
    if not port.openPort():
        return 0
    if not port.setBaudRate(baud):
        port.closePort()
        return 0
    count = 0
    for mid in id_range:
        _, comm, _ = packet.read2ByteTxRx(port, mid, 0)
        if comm == 0:
            count += 1
    port.closePort()
    return count


def identify_device(dev_path):
    """回傳 'leader' / 'gripper' / 'unknown'"""
    print(f"  辨識 {dev_path}...", end=" ", flush=True)
    n_leader = count_motors(dev_path, LEADER_PROTOCOL, LEADER_BAUD, LEADER_ID_RANGE)
    if n_leader >= LEADER_MIN_MATCH:
        print(f"leader（找到 {n_leader} 顆 MX）")
        return 'leader'
    n_gripper = count_motors(dev_path, GRIPPER_PROTOCOL, GRIPPER_BAUD, GRIPPER_ID_RANGE)
    if n_gripper >= GRIPPER_MIN_MATCH:
        print(f"夾爪（找到 {n_gripper} 顆 XL430-W250-T）")
        return 'gripper'
    print(f"unknown（leader 候選 {n_leader}, gripper 候選 {n_gripper}）")
    return 'unknown'


def build_udev_rule(mapping):
    """mapping: {'leader': serial, 'gripper': serial} → rule 文字"""
    lines = ["# Auto-generated by setup_u2d2_udev.py"]
    for role, serial in mapping.items():
        symlink = f"u2d2_{role}"
        lines.append(
            f'SUBSYSTEM=="tty", ATTRS{{serial}}=="{serial}", SYMLINK+="{symlink}"'
        )
    return "\n".join(lines) + "\n"


def write_rule_for_host(content):
    """容器內：規則寫到 repo 裡，請使用者到主機上安裝。"""
    os.makedirs(os.path.dirname(LOCAL_RULE_PATH), exist_ok=True)
    with open(LOCAL_RULE_PATH, "w") as f:
        f.write(content)
    print(f"\n偵測到在容器內執行 —— 容器裡的 /etc/udev 寫了也不會影響主機。")
    print(f"已把規則寫到：{LOCAL_RULE_PATH}")
    print("內容：\n")
    print(content)
    host_hint = LOCAL_RULE_PATH
    if LOCAL_RULE_PATH.startswith("/workspace/"):
        # 容器的 /workspace = 主機上 repo 的 ros2_ws/
        host_hint = "<repo>/ros2_ws/" + LOCAL_RULE_PATH[len("/workspace/"):]
    print(f"在主機上這個檔案位於：{host_hint}")
    print("請「在主機的終端機」（不是容器裡）切到那個目錄，執行：\n")
    print("  sudo cp 99-u2d2.rules /etc/udev/rules.d/")
    print("  sudo udevadm control --reload-rules")
    print("  sudo udevadm trigger")
    print("\n然後拔插兩條 U2D2，回到容器確認 ls -l /dev/u2d2_*。")
    print("（容器的 /dev 是掛主機的，所以主機建好 symlink 容器就看得到。）")
    return True


def install_udev_rule(content):
    """需要 sudo 寫 /etc/udev/rules.d/。會跳 sudo password prompt。"""
    if in_container():
        return write_rule_for_host(content)
    print(f"\n即將寫入 {UDEV_RULE_PATH}（需要 sudo 權限）：\n")
    print(content)
    if input("確認寫入？(y/N) ").strip().lower() != 'y':
        print("取消"); return False
    try:
        # 用 sudo tee 寫入（避免 shell redirection 的權限問題）
        proc = subprocess.run(
            ['sudo', 'tee', UDEV_RULE_PATH],
            input=content, text=True, capture_output=True, timeout=30
        )
        if proc.returncode != 0:
            print(f"✗ 寫入失敗: {proc.stderr}")
            return False
        subprocess.run(['sudo', 'udevadm', 'control', '--reload-rules'], check=True)
        subprocess.run(['sudo', 'udevadm', 'trigger'], check=True)
        print(f"✓ 已寫入 {UDEV_RULE_PATH} 並 reload")
        return True
    except Exception as e:
        print(f"✗ 安裝失敗: {e}")
        return False


def verify_symlinks():
    """確認 symlink 是否已建立"""
    print("\n驗證 symlink...")
    for name in ('u2d2_leader', 'u2d2_gripper'):
        path = f'/dev/{name}'
        if os.path.exists(path):
            target = os.readlink(path) if os.path.islink(path) else "(not a link)"
            print(f"  ✓ /dev/{name} → {target}")
        else:
            print(f"  ✗ /dev/{name} 不存在（請拔插 USB 後再確認）")


def main():
    print("=" * 70)
    print("  U2D2 udev rule 自動設定工具")
    print("=" * 70)

    devs = list_ttyusb_devices()
    if not devs:
        print("\n❌ 找不到任何 /dev/ttyUSB* 裝置。請先插好兩顆 U2D2。")
        sys.exit(1)

    print(f"\n發現 {len(devs)} 個 USB-Serial 裝置：{devs}")

    # 取 serial + 辨識
    print("\n取得 serial number 並辨識身份...")
    info = []
    for dev in devs:
        serial = get_serial(dev)
        if not serial:
            print(f"  ⚠ {dev} 沒有 serial number，跳過")
            continue
        role = identify_device(dev)
        info.append((dev, serial, role))

    # 整理：每個 role 只能一顆
    mapping = {}
    for dev, serial, role in info:
        if role == 'unknown':
            continue
        if role in mapping:
            print(f"\n⚠ 重複的 {role}：{mapping[role]} 與 {serial}")
            print(f"  保留先掃到的：{mapping[role]}")
            continue
        mapping[role] = serial

    print("\n" + "-" * 70)
    print("辨識結果：")
    for role, serial in mapping.items():
        print(f"  {role:8s}: serial = {serial}")
    missing = [r for r in ('leader', 'gripper') if r not in mapping]
    if missing:
        print(f"\n⚠ 沒辨識出來的角色：{missing}")
        print("  請確認：")
        print("  - Leader U2D2 已接好、所有 MX 馬達上電、baud = 1Mbps")
        print("  - Gripper U2D2 已接好、XL430 上電、baud = 115200")
        if not mapping:
            sys.exit(1)
        if input("\n仍要繼續安裝部分 rule 嗎？(y/N) ").strip().lower() != 'y':
            print("取消"); return

    # 產生 rule 並安裝
    rule = build_udev_rule(mapping)
    if not install_udev_rule(rule):
        sys.exit(1)

    if in_container():
        # 規則還沒裝到主機，現在驗證 symlink 一定失敗，別誤導使用者
        return

    # 提示拔插
    print("\n" + "=" * 70)
    print("接下來：")
    print("  1. 把兩條 U2D2 USB 拔起來、重新插上（讓 rule 生效）")
    print("  2. 再跑一次 `ls -l /dev/u2d2_*` 應該會看到兩個 symlink")
    print("  3. 把 leader 程式 PORT 改成 /dev/u2d2_leader")
    print("  4. 把 bridge 的 GRIPPER_PORT 改成 /dev/u2d2_gripper")
    print("=" * 70)

    input("\n拔插完成後按 Enter 驗證 symlink...")
    verify_symlinks()


if __name__ == '__main__':
    main()
