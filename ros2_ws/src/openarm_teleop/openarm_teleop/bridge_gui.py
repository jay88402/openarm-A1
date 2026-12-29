#!/usr/bin/env python3
"""
bridge_gui.py - bridge.py 的即時除錯 GUI

啟動方式（不是獨立節點，是掛在 bridge 行程內）：

    ros2 run openarm_teleop bridge --gui
    python3 bridge.py --gui              # 直接執行也可以

離線檢查版面（不需 ROS、不需硬體）：

    python3 bridge_gui.py

顯示內容：
  * 狀態機（INIT / HOLD / ENGAGED / ESTOP）與 leader 指令新鮮度
  * 每個關節：leader 原始角度 → 乘上 scale 後的角度 → 實際下發目標 → follower
    實測角度 → 追隨誤差（全部以「度」顯示；bridge 內部是弧度，這裡統一換算）
  * 每顆馬達：DAMIAO 狀態碼、MOS 溫度、線圈溫度、扭矩、回授新鮮度
  * 夾爪：leader 指令角、實測角、溫度、電流、硬體錯誤碼
  * CAN 傳送掉包率
  * 軟體緊急停止（觸發 / 解除）

設計原則：
  1. GUI 只讀 bridge.snapshot() 回傳的純資料 dict，絕不直接碰 motor 物件或
     狀態機。顯示層再怎麼壞都動不到控制迴圈。
  2. 唯二的寫入路徑是 bridge.trigger_estop() / bridge.clear_estop()。
  3. update() 全程包在 try 裡，單次渲染失敗只會少畫一幀，不會讓迴圈死掉
     （GUI 死掉 = 主執行緒死掉 = 手臂落下，這是不能接受的失效模式）。
"""

import math
import time
import tkinter as tk
from tkinter import ttk

# ---- 配色 ----
BG = '#1e1e1e'
BG_PANEL = '#2b2b2b'
BG_ROW = '#252525'
FG = '#e0e0e0'
FG_DIM = '#808080'
OK = '#4CAF50'
WARN = '#FFB300'
BAD = '#f44336'
INFO = '#42A5F5'
PURPLE = '#AB47BC'

MONO = ('DejaVu Sans Mono', 11)
MONO_SM = ('DejaVu Sans Mono', 10)
SANS = ('DejaVu Sans', 10)

UPDATE_MS = 100   # 10Hz。除錯用途夠了，再快只是白燒 CPU 跟 bridge 搶 GIL。

STATE_COLORS = {
    'INIT':    (WARN,   '等待馬達回授'),
    'HOLD':    (INFO,   '撐住當前姿態，未跟隨'),
    'ENGAGED': (OK,     '跟隨 leader 中'),
    'ESTOP':   (BAD,    '軟體緊急停止'),
}

# 關節欄位：(標題, 寬度)
JOINT_COLUMNS = [
    ('J',        3),
    ('Leader',   9),
    ('×Scale',   9),
    ('Target',   9),
    ('Follower', 9),
    ('Err',      8),
    ('狀態',      10),
    ('MOS',      6),
    ('線圈',      6),
    ('Trq',      8),
]


def _fmt(value, spec='{:+7.1f}', dash='   ---'):
    return dash if value is None else spec.format(value)


class BridgeDebugGUI:

    def __init__(self, bridge):
        self.bridge = bridge
        self._pending = {}          # 二段確認的計時
        self._alive = True
        self._render_errors = 0

        self.root = tk.Tk()
        self.root.title('OpenArm Bridge — 即時除錯')
        self.root.geometry('1280x900')
        self.root.minsize(1100, 760)
        self.root.configure(bg=BG)

        self.style = ttk.Style()
        self.style.theme_use('clam')
        self._configure_styles()

        self._build()
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)
        self.root.after(UPDATE_MS, self._tick)

    # ==================================================================
    # 樣式與版面
    # ==================================================================

    def _configure_styles(self):
        s = self.style
        s.configure('TFrame', background=BG)
        s.configure('Panel.TFrame', background=BG_PANEL)
        s.configure('TLabel', background=BG, foreground=FG, font=SANS)
        s.configure('Panel.TLabel', background=BG_PANEL, foreground=FG, font=SANS)
        s.configure('TLabelframe', background=BG, foreground=FG, bordercolor='#3a3a3a')
        s.configure('TLabelframe.Label', background=BG, foreground=FG,
                    font=('DejaVu Sans', 11, 'bold'))

    def _build(self):
        outer = ttk.Frame(self.root, padding=8)
        outer.pack(fill=tk.BOTH, expand=True)

        self._build_header(outer)
        self._build_estop(outer)

        arms = ttk.Frame(outer)
        arms.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        self.joint_rows = {}
        self.arm_footer = {}
        for side, title in (('left', '左臂 (can4)'), ('right', '右臂 (can5)')):
            self._build_arm_panel(arms, side, title)

        self._build_gripper(outer)
        self._build_footer(outer)

    # ---- 頂部狀態列 ----

    def _build_header(self, parent):
        bar = tk.Frame(parent, bg=BG_PANEL, padx=12, pady=10)
        bar.pack(fill=tk.X)

        self.state_label = tk.Label(
            bar, text='INIT', bg=BG_PANEL, fg=WARN,
            font=('DejaVu Sans', 26, 'bold'), width=9, anchor=tk.W)
        self.state_label.pack(side=tk.LEFT)

        right = tk.Frame(bar, bg=BG_PANEL)
        right.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(16, 0))
        self.state_desc = tk.Label(right, text='', bg=BG_PANEL, fg=FG,
                                   font=('DejaVu Sans', 12), anchor=tk.W)
        self.state_desc.pack(fill=tk.X)
        self.link_label = tk.Label(right, text='', bg=BG_PANEL, fg=FG_DIM,
                                   font=MONO_SM, anchor=tk.W)
        self.link_label.pack(fill=tk.X, pady=(4, 0))

    # ---- 緊急停止區 ----

    def _build_estop(self, parent):
        box = tk.Frame(parent, bg=BG_PANEL, padx=12, pady=10)
        box.pack(fill=tk.X, pady=(8, 0))

        self.estop_btn = tk.Button(
            box, text='🛑  緊急停止  (ESC)',
            font=('DejaVu Sans', 18, 'bold'),
            bg=BAD, fg='white', activebackground='#c62828', activeforeground='white',
            relief=tk.RAISED, bd=4, height=2, width=22,
            command=self.on_estop, takefocus=0)
        self.estop_btn.pack(side=tk.LEFT)

        self.release_btn = tk.Button(
            box, text='解除（需按兩次）',
            font=('DejaVu Sans', 12, 'bold'),
            bg='#424242', fg=FG_DIM, activebackground='#616161',
            state=tk.DISABLED, height=2, width=18,
            command=self.on_release, takefocus=0)
        self.release_btn.pack(side=tk.LEFT, padx=(12, 0))

        note = tk.Frame(box, bg=BG_PANEL)
        note.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(16, 0))
        self.estop_msg = tk.Label(
            note, text='', bg=BG_PANEL, fg=FG, font=('DejaVu Sans', 11, 'bold'),
            anchor=tk.W, justify=tk.LEFT)
        self.estop_msg.pack(fill=tk.X)
        tk.Label(note,
                 text='軟體停止只是「撐在原地」，不斷電也不卸力。真正要斷電請按現場實體 E-STOP。',
                 bg=BG_PANEL, fg=WARN, font=('DejaVu Sans', 9),
                 anchor=tk.W, justify=tk.LEFT, wraplength=560).pack(fill=tk.X, pady=(3, 0))

        self.root.bind('<Escape>', lambda e: self.on_estop())

    # ---- 單側手臂表格 ----

    def _build_arm_panel(self, parent, side, title):
        frame = ttk.LabelFrame(parent, text=title, padding=6)
        frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True,
                   padx=(0, 6) if side == 'left' else (6, 0))

        header = tk.Frame(frame, bg=BG)
        header.pack(fill=tk.X)
        for text, width in JOINT_COLUMNS:
            tk.Label(header, text=text, bg=BG, fg=FG_DIM, font=MONO_SM,
                     width=width, anchor=tk.CENTER).pack(side=tk.LEFT)

        tk.Frame(frame, bg='#3a3a3a', height=1).pack(fill=tk.X, pady=(2, 2))

        rows = {}
        for can_id in range(1, 8):
            row = tk.Frame(frame, bg=BG_ROW if can_id % 2 else BG)
            row.pack(fill=tk.X, pady=1)
            cells = []
            for idx, (_, width) in enumerate(JOINT_COLUMNS):
                lbl = tk.Label(row, text='J%d' % can_id if idx == 0 else '---',
                               bg=row['bg'], fg=FG, font=MONO,
                               width=width, anchor=tk.CENTER)
                lbl.pack(side=tk.LEFT)
                cells.append(lbl)
            rows[can_id] = (row, cells)
        self.joint_rows[side] = rows

        footer = tk.Label(frame, text='', bg=BG, fg=FG_DIM, font=MONO_SM, anchor=tk.W)
        footer.pack(fill=tk.X, pady=(4, 0))
        self.arm_footer[side] = footer

    # ---- 夾爪 ----

    def _build_gripper(self, parent):
        frame = ttk.LabelFrame(parent, text='夾爪 (gripper_node / XL430)', padding=6)
        frame.pack(fill=tk.X, pady=(8, 0))

        cols = [('側', 6), ('Leader', 10), ('Target', 10), ('實測', 10),
                ('溫度', 8), ('電流', 10), ('硬體錯誤', 12), ('狀態', 16)]
        header = tk.Frame(frame, bg=BG)
        header.pack(fill=tk.X)
        for text, width in cols:
            tk.Label(header, text=text, bg=BG, fg=FG_DIM, font=MONO_SM,
                     width=width, anchor=tk.CENTER).pack(side=tk.LEFT)
        tk.Frame(frame, bg='#3a3a3a', height=1).pack(fill=tk.X, pady=(2, 2))

        self.gripper_rows = {}
        for i, side in enumerate(('left', 'right')):
            row = tk.Frame(frame, bg=BG_ROW if i % 2 == 0 else BG)
            row.pack(fill=tk.X, pady=1)
            cells = []
            for j, (_, width) in enumerate(cols):
                lbl = tk.Label(row, text=side if j == 0 else '---',
                               bg=row['bg'], fg=FG, font=MONO,
                               width=width, anchor=tk.CENTER)
                lbl.pack(side=tk.LEFT)
                cells.append(lbl)
            self.gripper_rows[side] = cells

        self.gripper_note = tk.Label(frame, text='', bg=BG, fg=FG_DIM,
                                     font=MONO_SM, anchor=tk.W)
        self.gripper_note.pack(fill=tk.X, pady=(4, 0))

    def _build_footer(self, parent):
        self.footer = tk.Label(parent, text='', bg=BG, fg=FG_DIM,
                               font=MONO_SM, anchor=tk.W, justify=tk.LEFT)
        self.footer.pack(fill=tk.X, pady=(6, 0))

    # ==================================================================
    # 緊急停止操作
    # ==================================================================

    def on_estop(self):
        if self.bridge.is_estopped():
            return
        self.bridge.trigger_estop(reason='GUI 手動觸發')
        self._pending.clear()

    def on_release(self):
        """解除需要在 3 秒內按兩次 —— 誤觸解除比誤觸停止危險得多。"""
        if not self.bridge.is_estopped():
            return
        now = time.monotonic()
        if now - self._pending.get('release', 0.0) < 3.0:
            self._pending.pop('release', None)
            self.bridge.clear_estop()
            return
        self._pending['release'] = now
        self.release_btn.config(text='再按一次確認解除')

    def _on_close(self):
        """關掉 GUI = 結束 bridge = 手臂在 1 秒後失去支撐，所以要確認兩次。"""
        now = time.monotonic()
        if now - self._pending.get('close', 0.0) < 3.0:
            self._alive = False
            self.root.destroy()
            return
        self._pending['close'] = now
        self.footer.config(
            text='⚠ 關閉 GUI 會一併結束 bridge，手臂將失去支撐 —— '
                 '請先扶好手臂，再按一次關閉確認。',
            fg=BAD)

    # ==================================================================
    # 更新迴圈
    # ==================================================================

    def _tick(self):
        if not self._alive:
            return
        try:
            self._update(self.bridge.snapshot())
        except Exception as e:
            # 單次渲染失敗只跳過這一幀。GUI 執行緒 = 主執行緒，它死了行程就死了。
            self._render_errors += 1
            if self._render_errors <= 5 or self._render_errors % 100 == 0:
                print(f'[GUI] 渲染失敗 #{self._render_errors}: {e}')
        self.root.after(UPDATE_MS, self._tick)

    def _update(self, snap):
        self._update_header(snap)
        self._update_estop(snap)
        for side in ('left', 'right'):
            self._update_arm(side, snap['arms'].get(side, {}), snap)
        self._update_gripper(snap)

    # ---- 頂部 ----

    def _update_header(self, snap):
        state = snap['state']
        color, desc = STATE_COLORS.get(state, (FG, ''))
        self.state_label.config(text=state, fg=color)

        if state == 'ESTOP' and not snap.get('init_done'):
            desc = '尚未取得馬達回授 —— 目前只有阻尼，無法撐住！請立刻扶住手臂'
        elif state == 'HOLD' and snap['match_required']:
            bad = snap.get('mismatched') or []
            if any(cid == 0 for _, cid, _ in bad):
                # _mismatched_joints 用 cid=0 表示「還沒收到任何 leader 目標」
                desc = '尚未收到 leader 指令（leader_publisher 選單要選 7 開始發布）'
            elif bad:
                detail = '  '.join(
                    f'{tag}J{cid}:{d:+.0f}°' for tag, cid, d in bad[:6])
                desc = f'等待對位（容差 ±{snap["match_tol_deg"]:.0f}°）  {detail}'
            else:
                desc = '已對位，等待 leader 指令'
        self.state_desc.config(text=desc, fg=color if state == 'ESTOP' else FG)

        age = snap['command_age']
        if age is None:
            link = 'leader: 從未收到 /arm_command'
            link_fg = BAD
        elif age > snap['command_timeout']:
            link = f'leader: 斷訊 {age:5.2f}s（逾時門檻 {snap["command_timeout"]}s）'
            link_fg = BAD
        else:
            link = f'leader: 正常  最後一筆 {age * 1000:5.1f} ms 前'
            link_fg = OK
        self.link_label.config(text=f'{link}    控制迴圈 {snap["control_rate"]} Hz',
                               fg=link_fg)

    # ---- 緊急停止區 ----

    def _update_estop(self, snap):
        if snap['estop']:
            self.estop_btn.config(text='🛑  已停止', bg='#7f1010', state=tk.DISABLED)
            self.release_btn.config(state=tk.NORMAL, bg=WARN, fg='black')
            waiting = time.monotonic() - self._pending.get('release', 0.0) < 3.0
            if not waiting:
                self._pending.pop('release', None)
                self.release_btn.config(text='解除（需按兩次）')
            self.estop_msg.config(
                text=f'緊急停止生效中：{snap["estop_reason"]}\n'
                     f'手臂鎖在原地。若要斷電賦歸，請按現場實體 E-STOP。',
                fg=BAD)
        else:
            self.estop_btn.config(text='🛑  緊急停止  (ESC)', bg=BAD, state=tk.NORMAL)
            self.release_btn.config(state=tk.DISABLED, bg='#424242', fg=FG_DIM,
                                    text='解除（需按兩次）')
            self.estop_msg.config(text='', fg=FG)
            self._pending.pop('release', None)

    # ---- 手臂表格 ----

    def _update_arm(self, side, arm, snap):
        rows = self.joint_rows[side]
        joints = arm.get('joints', {})
        warn_c, crit_c = snap['temp_warn'], snap['temp_critical']

        for can_id, (row, cells) in rows.items():
            j = joints.get(can_id)
            if j is None:
                for c in cells[1:]:
                    c.config(text='---', fg=FG_DIM)
                continue

            cells[1].config(text=_fmt(j['leader_raw_deg']), fg=FG_DIM)
            cells[2].config(text=_fmt(j['leader_scaled_deg']), fg=FG)
            cells[3].config(text=_fmt(j['target_deg']),
                            fg=WARN if j['at_limit'] else INFO)
            cells[4].config(text=_fmt(j['pos_deg']), fg=FG)

            err = abs(j['error_deg'])
            cells[5].config(text=_fmt(j['error_deg'], '{:+6.1f}'),
                            fg=BAD if err > 20 else (WARN if err > 8 else FG_DIM))

            # 狀態碼：非「致能」一律紅字，這是手臂失去動力最直接的指標
            if not j['fresh']:
                cells[6].config(text='無回授', fg=BAD)
            elif j['driving']:
                txt = '致能'
                if j['enable_tries']:
                    txt += f"({j['enable_tries']})"
                cells[6].config(text=txt, fg=OK)
            else:
                cells[6].config(text=j['status_text'], fg=BAD)

            for cell, temp in ((cells[7], j['temp_mos']), (cells[8], j['temp_rotor'])):
                cell.config(text=f'{temp:3d}°',
                            fg=BAD if temp >= crit_c else (WARN if temp >= warn_c else FG_DIM))

            cells[9].config(text=f"{j['torque_nm']:+6.2f}", fg=FG_DIM)

        parts = []
        if arm.get('tx_drops'):
            parts.append(f"CAN 掉包 {arm['tx_drop_pct']:.2f}% ({arm['tx_drops']})")
        if arm.get('rx_errors'):
            parts.append(f"RX 錯誤 {arm['rx_errors']}")
        footer = self.arm_footer[side]
        footer.config(text='   '.join(parts) if parts else 'CAN 正常',
                      fg=WARN if parts else FG_DIM)

    # ---- 夾爪 ----

    def _update_gripper(self, snap):
        has_diag = False
        for side, cells in self.gripper_rows.items():
            g = snap['gripper'].get(side, {})
            has_diag = has_diag or g.get('has_diag')

            cells[1].config(text=_fmt(g.get('leader_deg')), fg=FG_DIM)
            cells[2].config(text=_fmt(g.get('target_deg')), fg=INFO)
            cells[3].config(text=_fmt(g.get('follower_deg')), fg=FG)

            temp = g.get('temp_c')
            if temp is None:
                cells[4].config(text='---', fg=FG_DIM)
            else:
                cells[4].config(
                    text=f'{int(temp):3d}°',
                    fg=BAD if temp >= 65 else (WARN if temp >= 55 else FG_DIM))

            cur = g.get('current_raw')
            if cur is None:
                cells[5].config(text='---', fg=FG_DIM)
            else:
                cells[5].config(text=f'{int(cur):+6d}',
                                fg=BAD if abs(cur) > 900 else
                                   (WARN if abs(cur) > 600 else FG_DIM))

            hw = g.get('hw_error')
            if hw is None:
                cells[6].config(text='---', fg=FG_DIM)
            elif int(hw) == 0:
                cells[6].config(text='0x00', fg=OK)
            else:
                cells[6].config(text=f'0x{int(hw):02X}', fg=BAD)

            state_age = g.get('state_age')
            if g.get('online') == 0:
                cells[7].config(text='離線', fg=BAD)
            elif g.get('overcurrent'):
                cells[7].config(text='過流凍結', fg=WARN)
            elif state_age is None:
                cells[7].config(text='無資料', fg=FG_DIM)
            elif state_age > 1.0:
                cells[7].config(text=f'停更 {state_age:.1f}s', fg=BAD)
            else:
                cells[7].config(text='正常', fg=OK)

        if not has_diag:
            self.gripper_note.config(
                text='溫度 / 電流 / 硬體錯誤需要 gripper_node.py 發布 '
                     '/follower_gripper_diag（見本次一併提供的修改）',
                fg=FG_DIM)
        else:
            self.gripper_note.config(text='', fg=FG_DIM)

    # ==================================================================

    def run(self):
        self.root.mainloop()


# ======================================================================
# 離線模擬模式：python3 bridge_gui.py
# ======================================================================
#
# 用假資料驅動 GUI，不需要 ROS、不需要 CAN、不需要接馬達。用途：
#   * 在任何一台有 tkinter 的機器上檢查版面、字型、欄寬、配色
#   * 驗證緊急停止按鈕、二段確認、狀態切換的互動是否正確
#   * 確認溫度 / 錯誤碼 / 追隨誤差的變色門檻看起來合理
#
# 模擬情境（會自動循環）：
#   0-3s    INIT
#   3-8s    HOLD，右臂 J2 對位差 40° → 應顯示「等待對位」
#   8s 起   ENGAGED，各關節做正弦運動
#   20s     左臂 J1 溫度爬升至警告區
#   28s     右臂 J4 進入「欠壓」故障 → 狀態欄應轉紅
#   36s     故障恢復，循環重來

class _DemoBridge:
    """假的 bridge，只實作 GUI 會用到的三個方法。"""

    CYCLE = 44.0

    def __init__(self):
        self.t0 = time.monotonic()
        self._estop = False
        self._estop_reason = ''

    # ---- GUI 會呼叫的介面 ----

    def is_estopped(self):
        return self._estop

    def trigger_estop(self, reason='手動觸發'):
        self._estop = True
        self._estop_reason = reason
        print(f'[DEMO] 緊急停止觸發：{reason}')

    def clear_estop(self):
        self._estop = False
        self._estop_reason = ''
        print('[DEMO] 緊急停止解除')
        return True

    # ---- 假資料 ----

    def snapshot(self):
        t = (time.monotonic() - self.t0) % self.CYCLE

        if self._estop:
            state, init_done = 'ESTOP', True
        elif t < 3.0:
            state, init_done = 'INIT', False
        elif t < 8.0:
            state, init_done = 'HOLD', True
        else:
            state, init_done = 'ENGAGED', True

        hot = 20.0 <= t < 34.0        # 左臂 J1 過熱
        faulted = 28.0 <= t < 36.0    # 右臂 J4 欠壓

        arms = {}
        for side, tag in (('left', 'L'), ('right', 'R')):
            joints = {}
            for cid in range(1, 8):
                phase = t * 1.1 + cid * 0.7 + (0.0 if side == 'left' else 1.6)
                leader_raw = 22.0 * math.sin(phase)
                scale = {1: 1.5, 2: 1.5}.get(cid, 1.2)
                scaled = leader_raw * scale
                target = scaled if state == 'ENGAGED' else 0.0
                lag = 1.4 * math.cos(phase) if state == 'ENGAGED' else 0.0
                pos = target - lag

                is_bad = faulted and side == 'right' and cid == 4
                if state == 'INIT':
                    status, driving, fresh = None, False, False
                elif is_bad:
                    status, driving, fresh = 0x9, False, True
                else:
                    status, driving, fresh = 0x1, True, True

                temp = 38
                if hot and side == 'left' and cid == 1:
                    temp = int(62 + 26 * min(1.0, (t - 20.0) / 12.0))

                # 右臂 J2 在 HOLD 期間刻意差 40°，用來看「等待對位」的顯示
                if state == 'HOLD' and side == 'right' and cid == 2:
                    scaled, leader_raw = 40.0, 40.0 / scale

                joints[cid] = {
                    'leader_raw_deg': None if state == 'INIT' else leader_raw,
                    'leader_scaled_deg': None if state == 'INIT' else scaled,
                    'target_deg': target,
                    'pos_deg': pos,
                    'error_deg': target - pos,
                    'vel_deg_s': 30.0 * math.cos(phase),
                    'torque_nm': 1.6 * math.sin(phase * 0.6),
                    'temp_mos': temp,
                    'temp_rotor': max(30, temp - 5),
                    'status': status,
                    'status_text': {None: '無回授', 0x1: '致能', 0x9: '欠壓'}.get(status, '?'),
                    'driving': driving,
                    'fresh': fresh,
                    'fb_age': None if not fresh else 0.004,
                    'at_limit': (cid == 6 and abs(scaled) > 24.0),
                    'enable_tries': 2 if is_bad else 0,
                    'scale': scale,
                    'limit_deg': (-90.0, 90.0),
                }
            arms[side] = {
                'tag': tag,
                'joints': joints,
                'tx_drop_pct': 0.31 if side == 'right' and faulted else 0.0,
                'tx_drops': 47 if side == 'right' and faulted else 0,
                'rx_errors': 0,
            }

        gripper = {}
        for i, side in enumerate(('left', 'right')):
            a = t * 0.9 + i * 2.0
            gripper[side] = {
                'leader_deg': -30.0 + 25.0 * math.sin(a),
                'follower_deg': -29.0 + 25.0 * math.sin(a - 0.15),
                'target_deg': -30.0 + 25.0 * math.sin(a),
                'temp_c': 44 + (18 if (side == 'right' and hot) else 0),
                'current_raw': int(320 + 700 * abs(math.sin(a * 0.5))),
                'hw_error': 0x20 if (side == 'right' and faulted) else 0,
                'overcurrent': 1.0 if (side == 'right' and faulted) else 0.0,
                'online': 1.0,
                'cmd_age': 0.006,
                'state_age': 0.02,
                'has_diag': True,
            }

        mismatched = []
        if state == 'HOLD':
            mismatched = [('R', 2, 40.0)] if t >= 4.0 else [('L', 0, 0.0)]

        return {
            'state': state,
            'init_done': init_done,
            'estop': self._estop,
            'estop_reason': self._estop_reason,
            'command_age': None if state == 'INIT' else 0.005,
            'command_timeout': 0.3,
            'control_rate': 100,
            'match_required': True,
            'match_tol_deg': 15.0,
            'mismatched': mismatched,
            'temp_warn': 70,
            'temp_critical': 85,
            'arms': arms,
            'gripper': gripper,
        }


def main():
    print('=' * 68)
    print('bridge_gui 離線模擬模式')
    print('=' * 68)
    print('這是假資料，沒有連接任何硬體。用來檢查版面與互動。')
    print('情境會自動循環：INIT → HOLD(等待對位) → ENGAGED → 過熱 → 欠壓故障')
    print('可以試按緊急停止 / ESC，以及需按兩次的解除。')
    print('=' * 68)
    BridgeDebugGUI(_DemoBridge()).run()


if __name__ == '__main__':
    main()
