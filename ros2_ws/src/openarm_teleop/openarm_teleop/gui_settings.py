#!/usr/bin/env python3
"""
gui_settings.py - openarm_gui 設定頁與相機頁的設定：bypass、安全參數、夾爪參數、相機方向

設定存在 ros2_ws/config/gui_settings.<主機名稱>.json，每台電腦一份。
GUI 啟動 bridge / gripper_node 時，把這些值轉成環境變數帶進去（見 to_env）。
所以改完設定要重新連接（第一頁 ③④）才會生效。

密碼只是防止誤觸或有人順手關掉 bypass / 改參數，不是資安保護：
能進容器的人一樣可以直接改這個檔案。
"""

import copy
import hashlib
import json
import os
import socket

VERSION = 'A1-v4'

# ---- 密碼 ----
# 只存雜湊，不存明文。要換密碼：
#   python3 -c "import hashlib;print(hashlib.sha256(b'openarm-settings:' + b'新密碼').hexdigest())"
# 把結果貼到下面。
_PW_SALT = b'openarm-settings:'
_PW_SHA256 = '1a6fb365676705d148395a66aa11659930101fa60a0cc05272ff55aa4c915174'


def check_password(text):
    if not isinstance(text, str):
        return False
    digest = hashlib.sha256(_PW_SALT + text.encode('utf-8')).hexdigest()
    return digest == _PW_SHA256


# ---- 預設值 ----
# 這些預設值要跟 bridge.py / gripper_node.py / gui_backend.py 程式內的預設一致，
# 沒有設定檔時行為才會跟 v2 完全相同。

DEFAULTS = {
    'bypass': {
        'arms': 'both',        # both / left / right
        'gripper': False,      # True = 不啟動 gripper_node，也不檢查夾爪
        'cameras': False,      # True = 沒有相機也能進錄製頁，缺的畫面存成黑色
    },
    'safety': {
        'zero_tol_deg': 8.0,        # 步驟② 零位容差
        'match_tol_deg': 15.0,      # bridge 接合前的對位容差
        'cmd_timeout_s': 0.3,       # leader 指令中斷多久退回 HOLD
        'max_speed_deg_s': 400.0,   # 關節速度上限
        'engage_speed_deg_s': 30.0, # 剛接合時的速度上限
    },
    'gripper': {
        'pwm_limit': 885,           # XL430 PWM Limit（0~885，885 = 100%）
        'load_threshold': 350,      # 過載凍結門檻（Present Load，滿量程 1000）
        'oc_protect': True,         # 過載凍結開關
    },
    # 相機方向（相機頁設定）。側面相機預設轉 180°，跟原版 collect_gui.py 和
    # 部署端 arm_io.py 一樣。改了這裡，部署端也要改成一樣，不然訓練和推論看到的畫面方向不同。
    'cameras': {
        'left_gripper': 'none',
        'right_gripper': 'none',
        'side': 'rot180',
    },
}

ORIENT_CHOICES = ('none', 'rot180', 'hflip', 'vflip')
ORIENT_LABELS = {'none': '不翻轉', 'rot180': '旋轉180°', 'hflip': '左右鏡像', 'vflip': '上下翻轉'}

# (最小, 最大, 型別, 顯示名稱, 單位)
LIMITS = {
    ('safety', 'zero_tol_deg'): (2.0, 20.0, float, '零位容差', '°'),
    ('safety', 'match_tol_deg'): (2.0, 45.0, float, '對位容差', '°'),
    ('safety', 'cmd_timeout_s'): (0.05, 5.0, float, '指令逾時', 's'),
    ('safety', 'max_speed_deg_s'): (20.0, 800.0, float, '速度上限', '°/s'),
    ('safety', 'engage_speed_deg_s'): (5.0, 120.0, float, '接合速度上限', '°/s'),
    ('gripper', 'pwm_limit'): (0, 885, int, 'PWM 上限', ''),
    ('gripper', 'load_threshold'): (50, 1000, int, '負載門檻', ''),
}

ARM_CHOICES = ('both', 'left', 'right')
ARM_LABELS = {'both': '雙臂', 'left': '只用左臂', 'right': '只用右臂'}


def config_dir():
    try:
        from identify_hardware import config_dir as _cd
        return _cd()
    except Exception:
        return os.environ.get('OPENARM_CONFIG_DIR') or \
            os.path.dirname(os.path.abspath(__file__))


def settings_path():
    host = socket.gethostname().split('.')[0] or 'unknown'
    return os.path.join(config_dir(), f'gui_settings.{host}.json')


def validate(data):
    """回傳 (乾淨的設定, 錯誤清單)。錯的欄位保留預設值。"""
    out = copy.deepcopy(DEFAULTS)
    errors = []
    data = data or {}

    b = data.get('bypass', {}) or {}
    arms = b.get('arms', 'both')
    if arms in ARM_CHOICES:
        out['bypass']['arms'] = arms
    else:
        errors.append(f'手臂選擇 {arms!r} 無效')
    for k in ('gripper', 'cameras'):
        if k in b:
            out['bypass'][k] = bool(b[k])

    for (group, key), (lo, hi, typ, label, unit) in LIMITS.items():
        if key not in (data.get(group) or {}):
            continue
        raw = data[group][key]
        try:
            v = typ(float(raw)) if typ is int else typ(raw)
        except (TypeError, ValueError):
            errors.append(f'{label}：{raw!r} 不是數字')
            continue
        if not (lo <= v <= hi):
            errors.append(f'{label}：{v}{unit} 超出範圍 {lo}~{hi}{unit}')
            continue
        out[group][key] = v

    if 'oc_protect' in (data.get('gripper') or {}):
        out['gripper']['oc_protect'] = bool(data['gripper']['oc_protect'])

    for key, mode in (data.get('cameras') or {}).items():
        if key not in out['cameras']:
            continue
        if mode in ORIENT_CHOICES:
            out['cameras'][key] = mode
        else:
            errors.append(f'相機 {key} 的方向 {mode!r} 無效')

    s = out['safety']
    if s['engage_speed_deg_s'] > s['max_speed_deg_s']:
        errors.append('接合速度上限不能大於速度上限')
        s['engage_speed_deg_s'] = min(DEFAULTS['safety']['engage_speed_deg_s'],
                                      s['max_speed_deg_s'])
    return out, errors


def load():
    """回傳 (設定, 訊息)。檔案不存在就用預設值。"""
    path = settings_path()
    if not os.path.exists(path):
        return copy.deepcopy(DEFAULTS), '使用預設值（尚未存過設定）'
    try:
        with open(path) as f:
            raw = json.load(f)
    except Exception as e:
        return copy.deepcopy(DEFAULTS), f'⚠ 設定檔讀取失敗，使用預設值：{e}'
    cfg, errors = validate(raw)
    if errors:
        return cfg, '⚠ 設定檔有錯，該欄位用預設值：' + '；'.join(errors)
    return cfg, f'已載入 {path}'


def save(cfg):
    cfg, errors = validate(cfg)
    if errors:
        raise ValueError('；'.join(errors))
    path = settings_path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = copy.deepcopy(cfg)
    data['_note'] = '由 openarm_gui 設定頁 / 相機頁寫入。每台電腦一份。'
    data['_host'] = socket.gethostname()
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)
    return path


def active_arms(cfg):
    a = cfg['bypass']['arms']
    return ('left',) if a == 'left' else (('right',) if a == 'right' else ('left', 'right'))


def leader_ids(cfg):
    """leader 馬達 ID：左 1,3,...,15，右 2,4,...,16。"""
    ids = []
    for side in active_arms(cfg):
        ids += list(range(1, 17, 2)) if side == 'left' else list(range(2, 17, 2))
    return sorted(ids)


def to_env(cfg, node):
    """啟動節點時要帶的環境變數。node = 'bridge' / 'gripper' / 'leader'。"""
    s, g = cfg['safety'], cfg['gripper']
    if node == 'bridge':
        return {
            'OPENARM_ARMS': cfg['bypass']['arms'],
            'OPENARM_CMD_TIMEOUT': f"{s['cmd_timeout_s']:g}",
            'OPENARM_MATCH_TOL': f"{s['match_tol_deg']:g}",
            'OPENARM_MAX_SPEED': f"{s['max_speed_deg_s']:g}",
            'OPENARM_ENGAGE_SPEED': f"{s['engage_speed_deg_s']:g}",
        }
    if node == 'gripper':
        return {
            'GRIPPER_PWM_LIMIT': str(int(g['pwm_limit'])),
            'GRIPPER_LOAD_THRESHOLD': str(int(g['load_threshold'])),
            'GRIPPER_OC_PROTECT': '1' if g['oc_protect'] else '0',
        }
    return {}


def bypass_items(cfg):
    """目前有效的 bypass，給頂部警示列和錄製頁顯示。沒有就回空 list。"""
    b = cfg['bypass']
    items = []
    if b['arms'] != 'both':
        items.append(ARM_LABELS[b['arms']])
    if b['gripper']:
        items.append('不用夾爪')
    if b['cameras']:
        items.append('相機可缺')
    return items


def diff_from_defaults(cfg):
    """跟預設值不同的參數（bypass 以外），給頂部顯示「參數已修改」。"""
    out = []
    for (group, key), (_lo, _hi, _t, label, unit) in LIMITS.items():
        if cfg[group][key] != DEFAULTS[group][key]:
            out.append(f'{label}={cfg[group][key]:g}{unit}')
    if cfg['gripper']['oc_protect'] != DEFAULTS['gripper']['oc_protect']:
        out.append('過載凍結=' + ('開' if cfg['gripper']['oc_protect'] else '關'))
    for key, mode in cfg['cameras'].items():
        if mode != DEFAULTS['cameras'][key]:
            out.append(f'{key} 相機={ORIENT_LABELS[mode]}')
    return out


# ==========================================
# 套用 bypass 到 monitor 的 snapshot
# ==========================================

def apply_to_snapshot(snap, cfg):
    """依 bypass 重新計算「要求的硬體是否到齊」。

    monitor 回傳的是「看到什麼就報什麼」，這裡依設定決定哪些要算進去：
    單臂時只看那一側的 leader 馬達與手臂關節；不用夾爪時夾爪一律算就緒。
    原地修改並回傳 snap。真實後端與 demo 後端都適用。
    """
    tol = cfg['safety']['zero_tol_deg']
    arms = active_arms(cfg)
    tags = {'L' if a == 'left' else 'R' for a in arms}
    ids = leader_ids(cfg)

    snap['zero_tolerance_deg'] = tol
    snap['settings'] = cfg
    snap['bypass'] = bypass_items(cfg)

    # ---- leader ----
    ld = snap['leader']
    found = ld.get('found') or {}
    angles = ld.get('angles_deg') or {}
    ld['active_ids'] = ids
    ld['expected'] = len(ids)
    if found:
        ld['motor_count'] = sum(1 for m in ids if found.get(m))
    elif not ld.get('online'):
        ld['motor_count'] = 0
    use = {m: angles[m] for m in ids if m in angles and found.get(m, True)}
    ld['zero_ok'] = bool(use) and len(use) == len(ids) and \
        all(abs(v) <= tol for v in use.values())

    # ---- 手臂 ----
    arm = snap['arm']
    joints = {k: v for k, v in (arm.get('joints') or {}).items() if k[0] in tags}
    arm['joints'] = joints
    arm['active_tags'] = sorted(tags)
    arm['expected'] = 7 * len(tags)
    arm['count'] = len(joints)
    arm['all_driving'] = bool(joints) and all(j.get('driving') for j in joints.values())
    arm['max_temp'] = max((max(j.get('temp_mos') or 0, j.get('temp_rotor') or 0)
                           for j in joints.values()), default=None)
    if arm.get('mismatched'):
        arm['mismatched'] = [m for m in arm['mismatched'] if m[0] in tags]

    # ---- 夾爪 ----
    grip = snap['gripper']
    if cfg['bypass']['gripper']:
        grip['required'] = []
        grip['ready'] = True
    else:
        grip['required'] = list(arms)
        sides = grip.get('sides') or {}
        grip['ready'] = bool(grip.get('online')) and all(
            (sides.get(s) or {}).get('online') for s in arms)
    # 舊程式碼（錄製頁等）看的是 both_online，語義改成「要求的夾爪都在」
    grip['both_online'] = grip['ready']
    return snap
