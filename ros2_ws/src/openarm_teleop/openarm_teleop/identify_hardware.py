#!/usr/bin/env python3
"""
identify_hardware.py - 用「裝置身分」而不是「插在哪個埠」來認 CAN 與相機

    python3 identify_hardware.py              # 檢查目前硬體提供哪些識別碼
    python3 identify_hardware.py --assign     # 用拔插法建立對應表
    python3 identify_hardware.py --udev       # 產生 udev 規則（CAN 介面永久改名）
    python3 identify_hardware.py --check      # 驗證對應表在目前這台機器上解得開

────────────────────────────────────────────────────────────────────────────
問題
────────────────────────────────────────────────────────────────────────────
`can4` / `can5` 這種編號是 Linux 依 USB probe 順序給的，開機時序或插拔順序一變
就會對調 —— 症狀就是「動 leader 右手，follower 左手在動」。

`/dev/v4l/by-path/platform-...-usb-0:2.3:1.0-video-index0` 記錄的是 USB **拓撲**
（插在哪個 hub 的哪個孔），換一個孔、換一台電腦就全部失效。這也是為什麼目前
Config.USB_CAMERAS 那組路徑是 Jetson Thor 的，搬到 Orin 上必然對不上。

────────────────────────────────────────────────────────────────────────────
識別碼的可靠度階梯
────────────────────────────────────────────────────────────────────────────
  1. serial（USB 裝置序號）  ★ 最好
     跟著裝置走。重新插拔、換 USB 孔、換一台電腦都不變。
     前提是裝置真的有寫入唯一序號 —— 便宜的 USB 相機常常整批同一個序號，
     或根本空白。本工具會直接告訴你有沒有。

  2. by-id（廠商_型號_序號 組成的路徑）
     實質等同 serial，但序號重複時多台會擠在同一個名字上（只有一個 symlink
     指向其中一台，另一台就找不到）。

  3. port（USB 實體埠路徑，例如 1-2.1）
     只要「一直插同一個孔」就穩定。換孔或換機器就失效。
     這是最後的退路，不是解法。

對應表存成 hardware_map.json 放在本檔旁邊。只要這份檔案跟著 repo 走，
換電腦也不用重設 —— 前提是解析用的是 serial 而不是 port。

────────────────────────────────────────────────────────────────────────────
根本解（CAN，需要動一次硬體設定）
────────────────────────────────────────────────────────────────────────────
上面全部都還是在「認轉接器」。真正一勞永逸的做法是讓**匯流排上的馬達自己
表明身分**：把右臂 7 顆 DAMIAO 的 CAN ID 從 1-7 改成 11-17（用大陸廠的上位機
軟體改，一次性）。之後 bridge 開機時各掃一次，掃到 1-7 的就是左臂、掃到
11-17 的就是右臂。

這樣識別跟轉接器、USB 埠、電腦全部無關 —— 身分長在手臂上。轉接器壞掉隨便換一顆
都不用改設定。如果這套系統會長期使用或搬動，我建議直接做這個，其餘都是權宜。
本工具的 probe_bus_ids() 已經寫好了掃描邏輯，改完 ID 就能直接用。
"""

import argparse
import glob
import json
import os
import re
import subprocess
import sys
import time

import socket

HERE = os.path.dirname(os.path.abspath(__file__))


def config_dir():
    """對應表、產生的 udev 規則放哪裡。

    不能放在本檔旁邊：用 ros2 run 執行時本檔在 install/ 或 build/ 底下，那裡的東西
    重新 colcon build 就會被蓋掉。改放 ros2_ws/config/（repo 裡、跟著 git 走、
    容器 bind mount 會持久化）。

    尋找順序：
      1. 環境變數 OPENARM_CONFIG_DIR（docker/*/run.sh 會設成 /workspace/config）
      2. 往上找到同時有 src/ 與 docker/ 的那層（= ros2_ws），用它的 config/
         —— 從 src/、build/、install/ 底下執行都找得到
      3. 都找不到（例如把單一檔案拷到別處測試）就用本檔所在目錄
    """
    env = os.environ.get('OPENARM_CONFIG_DIR')
    if env:
        return env
    p = os.path.realpath(HERE)
    for _ in range(12):
        if os.path.isdir(os.path.join(p, 'src')) and os.path.isdir(os.path.join(p, 'docker')):
            return os.path.join(p, 'config')
        parent = os.path.dirname(p)
        if parent == p:
            break
        p = parent
    return HERE


def _map_paths():
    """(這台機器專用的對應表, 共用對應表)。

    多台電腦（Orin / Thor / 筆電）共用同一個 repo 時，每台的 USB 拓撲、介面編號都不同，
    所以每台主機各寫一份 hardware_map.<主機名稱>.json，互不覆蓋。
    讀取時先找本機那份，沒有才退回共用的 hardware_map.json（只靠序號比對的項目
    在任何一台都適用，適合放共用檔）。
    容器用 --network host 啟動，容器內的主機名稱就是主機的名稱。
    """
    d = config_dir()
    host = socket.gethostname().split('.')[0] or 'unknown'
    return (os.path.join(d, f'hardware_map.{host}.json'),
            os.path.join(d, 'hardware_map.json'))


MAP_PATH, SHARED_MAP_PATH = _map_paths()

CAMERA_KEYS = ('left_gripper', 'right_gripper', 'side')
ARM_KEYS = ('left', 'right')


# ==========================================
# sysfs 讀取
# ==========================================

def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except Exception:
        return None


def _usb_parent(start):
    """從 sysfs 的某個節點往上找到 USB 裝置節點（有 idVendor 的那層）。"""
    p = os.path.realpath(start)
    for _ in range(12):
        if os.path.exists(os.path.join(p, 'idVendor')):
            return p
        parent = os.path.dirname(p)
        if parent == p:
            break
        p = parent
    return None


def _usb_info(dev_path):
    if not dev_path:
        return {}
    return {
        'serial': _read(os.path.join(dev_path, 'serial')),
        'vid': _read(os.path.join(dev_path, 'idVendor')),
        'pid': _read(os.path.join(dev_path, 'idProduct')),
        'product': _read(os.path.join(dev_path, 'product')),
        'manufacturer': _read(os.path.join(dev_path, 'manufacturer')),
        'port': os.path.basename(dev_path),   # 例如 1-2.1
    }


# ==========================================
# CAN 介面
# ==========================================

def list_can_interfaces():
    """列出所有 CAN 介面及其身分資訊。"""
    out = []
    for path in sorted(glob.glob('/sys/class/net/can*')):
        name = os.path.basename(path)
        dev = os.path.join(path, 'device')
        info = {'name': name, 'kind': 'unknown', 'serial': None,
                'vid': None, 'pid': None, 'product': None, 'port': None}
        if os.path.exists(dev):
            usb = _usb_parent(dev)
            if usb:
                info.update(_usb_info(usb))
                info['kind'] = 'usb'
            else:
                # Jetson 內建的 mttcan 等平台裝置 —— 路徑本身就是穩定的
                info['kind'] = 'platform'
                info['port'] = os.path.basename(os.path.realpath(dev))
        info['state'] = _can_state(name)
        out.append(info)
    return out


def _can_state(name):
    try:
        r = subprocess.run(['ip', '-details', 'link', 'show', name],
                           capture_output=True, text=True, timeout=5)
        if r.returncode != 0:
            return 'MISSING'
        m = re.search(r'bitrate (\d+)', r.stdout)
        bitrate = m.group(1) if m else '?'
        return ('UP' if 'state UP' in r.stdout else 'DOWN') + f' @{bitrate}'
    except Exception:
        return 'UNKNOWN'


def probe_bus_ids(interface, candidate_ids=range(1, 20), timeout=0.6):
    """在一條 CAN 上掃描哪些 DAMIAO ID 有回應。

    這是「根本解」用的：只要左右臂的 ID 範圍不同（例如左 1-7、右 11-17），
    就能直接從匯流排上的回應判斷這條線接的是哪隻手，完全不依賴轉接器身分。

    做法是對每個候選 ID 送一個 kp=kd=0 的 MIT 指令 —— 不會產生任何力矩，
    但馬達會回一幀狀態，藉此確認它在線。
    """
    try:
        import can
    except ImportError:
        return None, 'python-can 未安裝'

    try:
        bus = can.interface.Bus(channel=interface, interface='socketcan')
    except Exception as e:
        return None, f'開啟 {interface} 失敗：{e}'

    found = set()
    try:
        # kp=0, kd=0, tau=0, 位置/速度取編碼中點 → 零力矩探測幀
        zero = [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x00, 0x07, 0xFF]
        for mid in candidate_ids:
            try:
                bus.send(can.Message(arbitration_id=mid, data=zero,
                                     is_extended_id=False), timeout=0.05)
            except Exception:
                continue
        deadline = time.time() + timeout
        while time.time() < deadline:
            msg = bus.recv(timeout=0.05)
            if msg is None:
                continue
            mid = msg.arbitration_id - 0x10      # 回授 ID = 指令 ID + 0x10
            if mid in candidate_ids:
                found.add(mid)
    finally:
        try:
            bus.shutdown()
        except Exception:
            pass
    return sorted(found), None


# ==========================================
# 相機
# ==========================================

def list_cameras():
    """列出 video capture 節點及其 by-id / by-path / serial。"""
    by_id = _symlink_map('/dev/v4l/by-id')
    by_path = _symlink_map('/dev/v4l/by-path')

    out = []
    for node in sorted(glob.glob('/dev/video*'),
                       key=lambda p: int(re.sub(r'\D', '', p) or 0)):
        # 只留真正的擷取節點；UVC 相機還會多一個 metadata 節點
        if not _is_capture_device(node):
            continue
        sysdev = f'/sys/class/video4linux/{os.path.basename(node)}/device'
        usb = _usb_parent(sysdev) if os.path.exists(sysdev) else None
        info = _usb_info(usb) if usb else {}
        info.update({
            'node': node,
            'by_id': by_id.get(node),
            'by_path': by_path.get(node),
            'name': _read(f'/sys/class/video4linux/{os.path.basename(node)}/name'),
        })
        out.append(info)
    return out


def _symlink_map(directory):
    """{/dev/videoN: 該目錄下指向它的 symlink 名稱}，只取 index0。"""
    out = {}
    if not os.path.isdir(directory):
        return out
    for link in sorted(os.listdir(directory)):
        if not link.endswith('index0'):
            continue
        full = os.path.join(directory, link)
        target = os.path.realpath(full)
        out.setdefault(target, link)
    return out


def _is_capture_device(node):
    try:
        import fcntl
        import ctypes
        # V4L2_CAP_VIDEO_CAPTURE = 0x00000001
        with open(node, 'rb') as f:
            buf = bytearray(104)
            VIDIOC_QUERYCAP = 0x80685600
            fcntl.ioctl(f, VIDIOC_QUERYCAP, buf, True)
            caps = int.from_bytes(buf[84:88], 'little')
            return bool(caps & 0x00000001)
    except Exception:
        # 沒權限或 ioctl 不通就別擋掉，交給後續實際開啟判斷
        return True


# ==========================================
# 對應表
# ==========================================

def active_map_path():
    """實際會被讀取的那份：本機專用的優先，沒有才用共用的。都沒有回 None。"""
    for p in (MAP_PATH, SHARED_MAP_PATH):
        if os.path.exists(p):
            return p
    return None


def load_map():
    path = active_map_path()
    if path is None:
        return {'can': {}, 'cameras': {}}
    try:
        with open(path) as f:
            data = json.load(f)
    except Exception as e:
        print(f'⚠ 對應表讀取失敗（{path}：{e}），視為空的')
        return {'can': {}, 'cameras': {}}
    data.setdefault('can', {})
    data.setdefault('cameras', {})
    return data


def save_map(data):
    """一律寫到「這台機器專用」的那份，不會蓋到別台的設定。"""
    data['_note'] = ('由 identify_hardware.py 產生。請一起 commit 進 repo，'
                     '換電腦時才不用重設。檔名帶主機名稱，每台電腦一份。')
    data['_host'] = socket.gethostname()
    os.makedirs(os.path.dirname(MAP_PATH), exist_ok=True)
    with open(MAP_PATH, 'w') as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    print(f'✓ 已寫入 {MAP_PATH}')


def _port_suffix(port):
    """把 USB 埠路徑切成「相對 hub 的位置」。

    devpath 格式是 bus-port[.port…]，例如 1-2.3 = bus1、主機埠2、hub埠3。
    整台 hub 換插到另一個主機埠時會變成 1-4.3 —— 前面變了，後面的 .3 沒變。

    所以只比對第一個點之後的部分，就能做到「整組相機連 hub 一起搬到別台
    電腦、插任何一個孔」都還認得出來。前提是相機一直插在 hub 上的同一個孔。
    這是序號重複時，可攜性最高的一層。
    """
    if not port or '.' not in port:
        return None
    return port.split('.', 1)[1]


def _match(entry, candidates, node_key):
    """依可靠度由高到低比對。回傳 (命中項, 用了哪個依據)。

    serial / by_id 綁的是裝置身分，port_suffix 綁的是「hub 上的第幾孔」，
    port / by_path 綁的是完整 USB 拓撲。前面的不唯一時（同型號相機共用序號
    是常態）自動退到後面，並回報實際用了哪一個 —— 呼叫端才知道這個對應
    到底可不可攜。
    """
    if not entry:
        return None, None
    for field in ('serial', 'by_id', 'port_suffix', 'port', 'by_path'):
        want = entry.get(field)
        if not want:
            continue
        if field == 'port_suffix':
            hits = [c for c in candidates
                    if _port_suffix(c.get('port')) == want]
        else:
            hits = [c for c in candidates if c.get(field) == want]
        if len(hits) == 1:
            return hits[0], field
        if len(hits) > 1:
            # 這個依據不唯一，換下一個依據
            continue
    return None, None


def resolve_can(strict=False, partial=False):
    """回傳 {'left': 'can4', 'right': 'can5'}。解不開時回 (None, basis)。

    partial=True 時只要解得出任何一側就回傳（單臂模式用），缺的那側不會出現在 dict 裡。
    """
    data = load_map()
    ifaces = list_can_interfaces()
    out, basis = {}, {}
    for side in ARM_KEYS:
        hit, field = _match(data['can'].get(side), ifaces, 'name')
        if hit:
            out[side] = hit['name']
            basis[side] = field
    if len(out) == 2 and out['left'] == out['right']:
        out, basis = {}, {}
    if len(out) == 2 or (partial and out):
        return out, basis
    if strict:
        raise RuntimeError(
            '無法從 hardware_map.json 解出左右 CAN 介面。'
            '跑 python3 identify_hardware.py --assign 建立對應表。')
    return None, basis


def resolve_cameras(strict=False):
    """回傳 {camera_key: /dev/videoN}。"""
    data = load_map()
    cams = list_cameras()
    out, basis = {}, {}
    for key in CAMERA_KEYS:
        hit, field = _match(data['cameras'].get(key), cams, 'node')
        if hit:
            out[key] = hit['node']
            basis[key] = field
    if strict and len(out) < len(CAMERA_KEYS):
        missing = [k for k in CAMERA_KEYS if k not in out]
        raise RuntimeError(f'相機 {missing} 無法解析。跑 --assign 重建對應表。')
    return out, basis


def set_mapping(can=None, cameras=None):
    """直接指定對應（openarm_gui 設定頁用），不必走拔插流程。

    can     = {'left': list_can_interfaces() 的某一項, 'right': ...}
    cameras = {'side': list_cameras() 的某一項, 'left_gripper': None, ...}
              值為 None 代表從對應表移除該項。
    只會改到有傳進來的鍵，其餘保留。寫到本機專用的那份。回傳寫入的路徑。
    """
    data = load_map()
    for side, item in (can or {}).items():
        if side not in ARM_KEYS:
            raise ValueError(f'未知的手臂 {side}')
        if item is None:
            data['can'].pop(side, None)
        else:
            data['can'][side] = _entry_from(item, 'can')
    for key, item in (cameras or {}).items():
        if key not in CAMERA_KEYS:
            raise ValueError(f'未知的相機 {key}')
        if item is None:
            data['cameras'].pop(key, None)
        else:
            data['cameras'][key] = _entry_from(item, 'camera')
    save_map(data)
    return MAP_PATH


# ==========================================
# 報告
# ==========================================

def report():
    print('=' * 74)
    print('CAN 介面')
    print('=' * 74)
    ifaces = list_can_interfaces()
    if not ifaces:
        print('  （沒有偵測到任何 CAN 介面）')
    for i in ifaces:
        print(f"  {i['name']:<10} {i['state']:<14} {i['kind']}")
        print(f"      product : {i.get('product') or '—'}")
        print(f"      serial  : {i.get('serial') or '✗ 無序號'}")
        print(f"      port    : {i.get('port') or '—'}")

    serials = [i.get('serial') for i in ifaces if i.get('kind') == 'usb']
    usable = [s for s in serials if s]
    print()
    if not ifaces:
        print('  ✗ 一個 CAN 介面都沒有 —— USB-CAN 轉接器沒接上，或不在容器內執行。')
    elif len(usable) == len(serials) and len(set(usable)) == len(usable) and usable:
        print('  ✓ 每顆轉接器都有唯一序號 —— 可以用 serial 綁定，')
        print('    重新插拔、換 USB 孔、換電腦都不會跑掉。')
    elif not serials:
        print('  ｉ 全部是平台內建 CAN（非 USB），編號本來就穩定。')
    else:
        print('  ✗ 轉接器序號缺漏或重複 —— 只能退回用 USB 實體埠（port）綁定，')
        print('    那代表「一定要插同一個孔」，換電腦會失效。')
        print('    建議改用根本解：把右臂馬達 CAN ID 改成 11-17（見檔頭說明）。')

    print()
    print('=' * 74)
    print('相機')
    print('=' * 74)
    cams = list_cameras()
    if not cams:
        print('  （沒有偵測到任何擷取裝置）')
    for c in cams:
        print(f"  {c['node']:<14} {c.get('name') or '—'}")
        print(f"      serial  : {c.get('serial') or '✗ 無序號'}")
        print(f"      by-id   : {c.get('by_id') or '✗ 無'}")
        print(f"      by-path : {c.get('by_path') or '—'}")

    cser = [c.get('serial') for c in cams]
    print()
    if cams and all(cser) and len(set(cser)) == len(cser):
        print('  ✓ 每台相機序號唯一 —— 可以用 serial 綁定，換孔換機器都不會跑掉。')
    elif cams:
        dup = [s for s in set(cser) if cser.count(s) > 1]
        print('  ✗ 相機序號重複或空白'
              + (f'（重複值：{dup}）' if dup else '') + '。')
        print('    同型號的便宜 USB 相機幾乎都這樣，軟體上沒有辦法區分它們。')
        print('    序號是燒在相機韌體裡的，多數便宜方案是 mask ROM，改不了。')
        print('    對策（由好到差）：')
        print('      1. 用遮擋法指認一次：python3 identify_hardware.py --cameras')
        print('         之後靠 port_suffix（hub 上的第幾孔）比對，hub 整顆搬到')
        print('         別台電腦、插任何一個孔都還認得出來。')
        print('         ⚠ 這款相機佔滿 USB 頻寬：兩台夾爪相機可共用一顆 hub，')
        print('           側面相機要接另一個主機埠，三台擠同一條上行會掉幀。')
        print('      2. 換成序號唯一的相機（e-con See3CAM、部分 Arducam）。')

    print()
    print('=' * 74)
    print('目前對應表')
    print('=' * 74)
    _ap = active_map_path()
    if _ap is None:
        print(f'  （尚未建立；--assign / --cameras 會寫到 {MAP_PATH}）')
    else:
        _tag = '本機專用' if _ap == MAP_PATH else '共用（本機尚無專用檔）'
        print(f'  使用：{_ap}  [{_tag}]')
    can_map, can_basis = resolve_can()
    if can_map:
        for side in ARM_KEYS:
            warn = '  ⚠ 依賴 USB 埠，換孔/換機器會失效' \
                if can_basis.get(side) == 'port' else ''
            print(f"  {side:<6} → {can_map[side]}   (依據 {can_basis[side]}){warn}")
    else:
        print('  CAN：尚未建立或解不開 → bridge 會退回預設編號 can4/can5')

    cam_map, cam_basis = resolve_cameras()
    for key in CAMERA_KEYS:
        if key in cam_map:
            warn = '  ⚠ 依賴 USB 埠' if cam_basis.get(key) == 'by_path' else ''
            print(f"  {key:<14} → {cam_map[key]}   (依據 {cam_basis[key]}){warn}")
        else:
            print(f'  {key:<14} → 未對應')
    print()


# ==========================================
# 拔插法建立對應表
# ==========================================

def _wait_for_removal(lister, label):
    """請使用者拔掉某個裝置，回傳消失的那一項。"""
    before = {_ident(x): x for x in lister()}
    if not before:
        print(f'  ✗ 目前沒有偵測到任何{label}')
        return None
    print(f'\n  請拔掉「{label}」的 USB 線，然後按 Enter…')
    input()
    for _ in range(20):
        after = {_ident(x) for x in lister()}
        gone = set(before) - after
        if len(gone) == 1:
            item = before[gone.pop()]
            print(f'  ✓ 偵測到消失：{_describe(item)}')
            print('  請把線插回去，然後按 Enter…')
            input()
            time.sleep(2.0)   # 等 udev 重新建立節點
            return item
        time.sleep(0.5)
    print('  ✗ 沒有偵測到剛好一個裝置消失（拔錯了？還是同時動到多個？）')
    return None


def _ident(item):
    return item.get('name') or item.get('node')


def _describe(item):
    bits = [_ident(item)]
    if item.get('product') or item.get('name'):
        bits.append(item.get('product') or item.get('name'))
    if item.get('serial'):
        bits.append(f"serial={item['serial']}")
    else:
        bits.append(f"port={item.get('port')}")
    return '  '.join(str(b) for b in bits if b)


def _entry_from(item, kind):
    """挑出所有可用的識別欄位存進對應表，解析時再依可靠度挑一個。"""
    entry = {}
    if item.get('serial'):
        entry['serial'] = item['serial']
    if kind == 'camera' and item.get('by_id'):
        entry['by_id'] = item['by_id']
    entry['port'] = item.get('port')
    suffix = _port_suffix(item.get('port'))
    if suffix:
        entry['port_suffix'] = suffix
    if kind == 'camera':
        entry['by_path'] = item.get('by_path')
    entry['_seen_as'] = _ident(item)
    entry['_product'] = item.get('product') or item.get('name')
    return entry


def identify_by_occlusion(nodes, label, log=print,
                          drop_ratio=0.45, need_frames=6, timeout=25.0):
    """請人用手遮住某台相機的鏡頭，偵測是哪一路影像變暗。

    為什麼用遮擋而不是拔線或動手臂：
      * 訊號極強且無歧義 —— 遮住鏡頭時平均亮度會崩到剩幾成，
        跟場景裡任何自然變化都不同一個量級，幾乎不可能誤判。
      * 不用碰線，不用讓手臂動（識別可以在 CAN 還沒連上時就做完）。
      * 序號重複時這是唯一不依賴任何 USB 識別碼的方法 —— 它直接問「你是誰」。

    回傳被遮住的那個 node，或 None。
    """
    import cv2

    caps = {}
    try:
        for node in nodes:
            cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(node)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                caps[node] = cap
            else:
                log(f'  ⚠ 開不起來，略過：{node}')
        if len(caps) < 2:
            log('  ✗ 至少要有兩台相機同時開著才能比較')
            return None

        def mean_brightness(cap):
            ok, frame = cap.read()
            if not ok or frame is None:
                return None
            return float(frame.mean())

        # 先量 1 秒基準亮度
        log('  取得基準亮度中（請先不要遮任何鏡頭）…')
        base = {n: [] for n in caps}
        deadline = time.time() + 1.2
        while time.time() < deadline:
            for n, c in caps.items():
                v = mean_brightness(c)
                if v is not None:
                    base[n].append(v)
            time.sleep(0.03)
        baseline = {n: (sum(v) / len(v)) for n, v in base.items() if v}
        if len(baseline) < 2:
            log('  ✗ 讀不到足夠的影格')
            return None
        for n, v in sorted(baseline.items()):
            log(f'    {n}  基準亮度 {v:5.1f}')

        dark_hint = [n for n, v in baseline.items() if v < 12]
        if dark_hint:
            log(f'  ⚠ {dark_hint} 基準亮度非常低（鏡頭蓋沒拿掉？環境太暗？），'
                f'遮擋偵測可能不準')

        log(f'\n  現在請用手完全遮住「{label}」的鏡頭，並維持住…')
        streak = {n: 0 for n in caps}
        deadline = time.time() + timeout
        while time.time() < deadline:
            for n, c in caps.items():
                v = mean_brightness(c)
                if v is None:
                    continue
                if v < baseline[n] * drop_ratio:
                    streak[n] += 1
                else:
                    streak[n] = 0
            hit = [n for n, s in streak.items() if s >= need_frames]
            others_clear = all(streak[n] == 0 for n in caps if n not in hit)
            if len(hit) == 1 and others_clear:
                node = hit[0]
                log(f'  ✓ 偵測到 {node} 變暗 → 這就是「{label}」')
                log('  請把手移開…')
                clear_deadline = time.time() + 15.0
                while time.time() < clear_deadline:
                    v = mean_brightness(caps[node])
                    if v is not None and v > baseline[node] * 0.8:
                        break
                    time.sleep(0.05)
                return node
            if len(hit) > 1:
                log(f'  ⚠ 同時有 {len(hit)} 路變暗 —— 是不是一次遮到多台？')
                streak = {n: 0 for n in caps}
            time.sleep(0.03)

        log('  ✗ 逾時，沒有偵測到明確的遮擋')
        return None
    finally:
        for c in caps.values():
            try:
                c.release()
            except Exception:
                pass


def assign_cameras_by_occlusion():
    """用遮擋法逐一指認三台相機。序號重複時的主要手段。"""
    print('=' * 74)
    print('相機指認（遮擋法）')
    print('=' * 74)
    print('待會會請你依序用手遮住每一台相機的鏡頭。')
    print('請完全遮住、維持約一秒，偵測到之後再移開。\n')

    cams = list_cameras()
    nodes = [c['node'] for c in cams]
    if len(nodes) < 2:
        print(f'✗ 只偵測到 {len(nodes)} 台相機，無法比較')
        return
    print(f'偵測到 {len(nodes)} 台：{", ".join(nodes)}\n')

    data = load_map()
    by_node = {c['node']: c for c in cams}
    labels = {'left_gripper': '左夾爪相機',
              'right_gripper': '右夾爪相機',
              'side': '側面相機'}
    remaining = list(nodes)

    for key in CAMERA_KEYS:
        if len(remaining) == 1:
            node = remaining[0]
            print(f'\n只剩一台未指認 → {labels[key]} = {node}')
        elif not remaining:
            print(f'\n⚠ 沒有剩餘相機可指派給 {labels[key]}')
            break
        else:
            print(f'\n--- {labels[key]} ---')
            node = identify_by_occlusion(remaining, labels[key])
            if node is None:
                print(f'  跳過 {key}')
                continue
        data['cameras'][key] = _entry_from(by_node[node], 'camera')
        remaining.remove(node)

    save_map(data)
    print()
    report()


def assign():
    """用拔插法指定左右臂的 CAN 轉接器。"""
    print('=' * 74)
    print('建立硬體對應表（拔插法）')
    print('=' * 74)
    print('原理：一次拔掉一個裝置，看哪個節點消失，就知道那個節點是誰。')
    print('這是唯一不需要猜、也不需要外部標籤的方法。\n')

    data = load_map()

    if input('要重新指定 CAN 嗎？[Y/n] ').strip().lower() not in ('n', 'no'):
        for side, label in (('left', '左臂 CAN 轉接器'), ('right', '右臂 CAN 轉接器')):
            item = _wait_for_removal(list_can_interfaces, label)
            if item:
                data['can'][side] = _entry_from(item, 'can')

    save_map(data)
    print('\nCAN 部分完成。相機請用遮擋法指認（不必碰線）：')
    print('  python3 identify_hardware.py --cameras')
    print()
    report()


# ==========================================
# udev 規則
# ==========================================

def emit_udev():
    """產生把 CAN 介面永久改名成 can_left / can_right 的 udev 規則。

    改名之後 bridge 直接用 can_left / can_right，連對應表都不必查。
    但這只在「有唯一序號」時才真的可靠 —— 用 port 匹配的規則換電腦就失效。
    """
    data = load_map()
    lines = ['# OpenArm CAN 介面固定命名',
             '# 安裝（在「主機」上執行，不是容器內 —— udev 是主機的設定）：',
             '#   sudo cp 99-openarm-can.rules /etc/udev/rules.d/',
             '#   sudo udevadm control --reload-rules && sudo udevadm trigger',
             '# 之後 bridge 可以直接用 can_left / can_right。',
             '']
    ok = True
    for side in ARM_KEYS:
        entry = data['can'].get(side)
        if not entry:
            print(f'✗ 對應表裡沒有 {side}，先跑 --assign')
            return
        if entry.get('serial'):
            lines.append(
                f'SUBSYSTEM=="net", ACTION=="add", ATTRS{{serial}}=="{entry["serial"]}", '
                f'NAME="can_{side}"')
        else:
            ok = False
            lines.append(f'# ⚠ {side} 沒有序號，只能用 USB 實體埠比對 —— '
                         f'換孔或換電腦會失效')
            lines.append(
                f'SUBSYSTEM=="net", ACTION=="add", KERNELS=="{entry["port"]}", '
                f'NAME="can_{side}"')

    os.makedirs(config_dir(), exist_ok=True)
    path = os.path.join(config_dir(), '99-openarm-can.rules')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'✓ 已產生 {path}')
    print('  ⚠ 這份規則要到「主機」上安裝（容器內的 /etc/udev 不會影響主機）。')
    print('    裝好之後介面會改名為 can_left / can_right。對應表是用序號比對的，')
    print('    所以 bridge 與 GUI 會自動抓到新名字，不必重跑 --assign。')
    print('\n'.join(lines))
    if not ok:
        print('\n⚠ 有規則是靠 USB 埠比對的，那不算「換電腦也不用設定」。')


def check():
    can_map, can_basis = resolve_can()
    cam_map, cam_basis = resolve_cameras()
    problems, notes = [], []
    if not can_map:
        problems.append('CAN 對應解不開')
    else:
        for side, b in can_basis.items():
            if b == 'port':
                problems.append(f'CAN {side} 靠 USB 埠比對（換孔/換機器會失效）')
    for key in CAMERA_KEYS:
        if key not in cam_map:
            problems.append(f'相機 {key} 解不開')
        elif cam_basis.get(key) == 'port_suffix':
            notes.append(f'相機 {key} 靠 hub 相對埠比對'
                         f'（整組搬機器可以，但不能換 hub 上的孔）')
        elif cam_basis.get(key) in ('by_path', 'port'):
            problems.append(f'相機 {key} 靠完整 USB 拓撲比對（換孔/換機器會失效）')

    for n in notes:
        print(f'  ｉ {n}')
    if not problems:
        print('✓ 沒有綁在完整 USB 拓撲上的項目，插拔與換機器都撐得住。')
        return 0
    print('以下項目不是完全可攜：')
    for p in problems:
        print(f'  ⚠ {p}')
    return 1


def main():
    ap = argparse.ArgumentParser(description='OpenArm 硬體識別與對應表')
    ap.add_argument('--assign', action='store_true',
                    help='用拔插法指定 CAN 轉接器')
    ap.add_argument('--cameras', action='store_true',
                    help='用遮擋法指認相機（序號重複時的主要手段）')
    ap.add_argument('--udev', action='store_true', help='產生 CAN 改名的 udev 規則')
    ap.add_argument('--check', action='store_true', help='驗證對應表可攜性')
    ap.add_argument('--probe', metavar='IFACE',
                    help='掃描某條 CAN 上有哪些 DAMIAO ID 回應')
    args = ap.parse_args()

    if args.probe:
        ids, err = probe_bus_ids(args.probe)
        if err:
            print(f'✗ {err}')
            sys.exit(1)
        print(f'{args.probe} 上回應的 ID：{ids or "（無）"}')
        if ids and set(ids) <= set(range(1, 8)):
            print('  → ID 1-7，依「根本解」的約定這是左臂')
        elif ids and set(ids) <= set(range(11, 18)):
            print('  → ID 11-17，依「根本解」的約定這是右臂')
        elif ids:
            print('  → 左右臂目前用同一組 ID，無法從匯流排本身區分。'
                  '見檔頭「根本解」說明。')
        return

    if args.cameras:
        assign_cameras_by_occlusion()
    elif args.assign:
        assign()
    elif args.udev:
        emit_udev()
    elif args.check:
        sys.exit(check())
    else:
        report()


if __name__ == '__main__':
    main()
