#!/usr/bin/env python3
"""
settings_page.py - openarm_gui 第四頁：設定與硬體狀態（需要密碼）

    左邊：bypass、安全參數、夾爪參數、裝置對應
    右邊：連上後的硬體狀態（節點、leader、手臂各關節、夾爪、CAN、相機）

規則：
  * 隨時可以進，但要先輸入密碼。離開這一頁或 5 分鐘沒操作就自動上鎖。
  * 有任何節點在跑（leader / bridge / gripper）時，設定只能看不能改。
    要改就先回第一頁按「全部停止並斷開」。這樣操作中不會有人把 bypass 關掉或改參數。
  * 參數在啟動節點時帶入，所以改完要重新跑第一頁的步驟才生效。
"""

import os as _os
import sys as _sys
_PKG_DIR = _os.path.dirname(_os.path.abspath(__file__))
if _PKG_DIR not in _sys.path:
    _sys.path.insert(0, _PKG_DIR)

import copy
import os
import threading
import time
import tkinter as tk
from ui_scale import F, auto_wrap, ScrollFrame
from tkinter import ttk

import gui_settings

BG = '#1e1e1e'
BG_PANEL = '#2b2b2b'
FG = '#e0e0e0'
FG_DIM = '#808080'
OK = '#4CAF50'
WARN = '#FFB300'
BAD = '#f44336'
INFO = '#42A5F5'
MONO_SM = F(10, mono=True)

AUTO_LOCK_S = 300          # 5 分鐘沒操作自動上鎖
MAX_TRIES = 5              # 連續輸錯幾次後暫停
TRY_COOLDOWN_S = 30

DM_STATUS_TEXT = {0: '失能', 1: '致能', 8: '超壓', 9: '欠壓', 10: '過流',
                  11: 'MOS過溫', 12: '線圈過溫', 13: '通訊遺失', 14: '過載',
                  -1: '未知', -2: '無回授'}

NONE_CHOICE = '（不使用）'


class SettingsPage:

    def __init__(self, parent, gui):
        self.parent = parent
        self.gui = gui
        self.unlocked = False
        self.last_activity = 0.0
        self._fails = 0
        self._cooldown_until = 0.0
        self._editable = None          # 上次套用的可編輯狀態，避免每幀重設 widget
        self._scan = {'can': [], 'cameras': [], 'when': None, 'error': None}
        self._scan_busy = False
        self._status_tick = 0

        self.lock_frame = tk.Frame(parent, bg=BG)
        self.body = tk.Frame(parent, bg=BG)
        self._build_lock(self.lock_frame)
        self._build_body(self.body)
        self.lock_frame.pack(fill=tk.BOTH, expand=True)

        # 任何點擊或按鍵都算「有在操作」，用來算自動上鎖
        root = parent.winfo_toplevel()
        root.bind_all('<Button>', self._touch, add='+')
        root.bind_all('<Key>', self._touch, add='+')

    # ==================================================================
    # 鎖定畫面
    # ==================================================================

    def _build_lock(self, f):
        box = tk.Frame(f, bg=BG_PANEL, padx=40, pady=30)
        box.place(relx=0.5, rely=0.4, anchor=tk.CENTER)
        tk.Label(box, text='🔒 設定 / 硬體狀態', bg=BG_PANEL, fg=FG,
                 font=F(16, 'bold')).pack(pady=(0, 6))
        tk.Label(box, text='這一頁可以關閉安全檢查和修改參數，需要密碼。',
                 bg=BG_PANEL, fg=FG_DIM, font=F(10)).pack(pady=(0, 14))
        self.pw_var = tk.StringVar()
        self.pw_entry = tk.Entry(box, textvariable=self.pw_var, show='●',
                                 font=F(14), width=20, justify=tk.CENTER,
                                 bg='#141414', fg=FG, insertbackground=FG)
        self.pw_entry.pack()
        self.pw_entry.bind('<Return>', lambda e: self.try_unlock())
        tk.Button(box, text='解鎖', font=F(12, 'bold'),
                  bg=INFO, fg='white', width=12, height=1, takefocus=0,
                  command=self.try_unlock).pack(pady=(12, 0))
        self.pw_msg = tk.Label(box, text='', bg=BG_PANEL, fg=BAD,
                               font=F(10))
        self.pw_msg.pack(pady=(8, 0))

    def try_unlock(self):
        now = time.monotonic()
        if now < self._cooldown_until:
            self.pw_msg.config(text=f'輸錯太多次，{self._cooldown_until - now:.0f} 秒後再試')
            return
        if gui_settings.check_password(self.pw_var.get()):
            self._fails = 0
            self.pw_var.set('')
            self.pw_msg.config(text='')
            self.unlocked = True
            self.last_activity = now
            self._editable = None
            self._load_form(self.gui.settings)
            self.lock_frame.pack_forget()
            self.body.pack(fill=tk.BOTH, expand=True)
            self.gui.log('🔓 設定頁已解鎖')
            if self._scan['when'] is None:
                self.rescan()
        else:
            self._fails += 1
            self.pw_var.set('')
            if self._fails >= MAX_TRIES:
                self._fails = 0
                self._cooldown_until = now + TRY_COOLDOWN_S
                self.pw_msg.config(text=f'連續輸錯 {MAX_TRIES} 次，暫停 {TRY_COOLDOWN_S} 秒')
            else:
                self.pw_msg.config(text=f'密碼錯誤（{self._fails}/{MAX_TRIES}）')

    def lock(self, why=''):
        if not self.unlocked:
            return
        self.unlocked = False
        self.body.pack_forget()
        self.lock_frame.pack(fill=tk.BOTH, expand=True)
        self.pw_msg.config(text=why, fg=FG_DIM)
        self.gui.log('🔒 設定頁已上鎖' + (f'（{why}）' if why else ''))

    def _touch(self, _e=None):
        if self.unlocked:
            self.last_activity = time.monotonic()

    # ==================================================================
    # 解鎖後的版面
    # ==================================================================

    def _build_body(self, f):
        head = tk.Frame(f, bg=BG_PANEL, padx=10, pady=6)
        head.pack(fill=tk.X, pady=(0, 8))
        tk.Label(head, text='🔓 已解鎖', bg=BG_PANEL, fg=OK,
                 font=F(12, 'bold')).pack(side=tk.LEFT)
        self.lock_note = tk.Label(head, text='', bg=BG_PANEL, fg=FG_DIM,
                                  font=F(10))
        self.lock_note.pack(side=tk.LEFT, padx=(12, 0))
        tk.Button(head, text='立即上鎖', font=F(10, 'bold'),
                  bg='#5a5a5a', fg=FG, takefocus=0,
                  command=lambda: self.lock('手動上鎖')).pack(side=tk.RIGHT)

        cols = tk.PanedWindow(f, orient=tk.HORIZONTAL, bg=BG, sashwidth=8, bd=0,
                              sashrelief=tk.FLAT, opaqueresize=False)
        cols.pack(fill=tk.BOTH, expand=True)
        lscroll = ScrollFrame(cols, bg=BG)
        right = ttk.LabelFrame(cols, text='硬體狀態（即時）', padding=4)
        cols.add(lscroll, minsize=380, stretch='always')
        cols.add(right, minsize=260, stretch='always')
        left = lscroll.inner

        self.edit_msg = tk.Label(left, text='', bg=BG, fg=WARN, anchor=tk.W,
                                 justify=tk.LEFT,
                                 font=F(10, 'bold'))
        auto_wrap(self.edit_msg)
        self.edit_msg.pack(fill=tk.X, pady=(0, 6))

        self._inputs = []      # 所有可編輯的 widget，鎖定時一起 disable
        self._build_bypass(left)
        self._build_params(left)
        self._build_mapping(left)

        btns = tk.Frame(left, bg=BG)
        btns.pack(fill=tk.X, pady=(8, 0))
        self.save_btn = tk.Button(btns, text='儲存並套用', font=F(11, 'bold'),
                                  bg=OK, fg='white', width=12, takefocus=0,
                                  command=self.save_settings)
        self.save_btn.pack(side=tk.LEFT)
        b2 = tk.Button(btns, text='還原成目前設定', font=F(10),
                       bg='#5a5a5a', fg=FG, takefocus=0,
                       command=lambda: self._load_form(self.gui.settings))
        b2.pack(side=tk.LEFT, padx=(8, 0))
        b3 = tk.Button(btns, text='填入預設值', font=F(10),
                       bg='#5a5a5a', fg=FG, takefocus=0,
                       command=lambda: self._load_form(gui_settings.DEFAULTS))
        b3.pack(side=tk.LEFT, padx=(8, 0))
        self._inputs += [self.save_btn, b2, b3]
        self.save_msg = tk.Label(left, text='', bg=BG, fg=FG_DIM, anchor=tk.W,
                                 justify=tk.LEFT, font=F(9))
        auto_wrap(self.save_msg)
        self.save_msg.pack(fill=tk.X, pady=(4, 0))

        self.status = tk.Text(right, bg='#141414', fg='#c8c8c8', font=MONO_SM,
                              wrap=tk.NONE, relief=tk.FLAT)
        sb = ttk.Scrollbar(right, orient=tk.VERTICAL, command=self.status.yview)
        self.status.configure(yscrollcommand=sb.set, state=tk.DISABLED)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.status.pack(fill=tk.BOTH, expand=True)
        for tag, color in (('ok', OK), ('warn', WARN), ('bad', BAD),
                           ('dim', FG_DIM), ('head', INFO)):
            self.status.tag_configure(tag, foreground=color)
        self.status.tag_configure('head', font=F(10, 'bold', mono=True))

    def _section(self, parent, title):
        frame = ttk.LabelFrame(parent, text=title, padding=6)
        frame.pack(fill=tk.X, pady=(0, 6))
        return frame

    def _build_bypass(self, parent):
        f = self._section(parent, 'Bypass（略過的項目，第一頁不再檢查）')
        self.arms_var = tk.StringVar(value='both')
        row = tk.Frame(f, bg=BG)
        row.pack(fill=tk.X)
        tk.Label(row, text='手臂', bg=BG, fg=FG, width=10, anchor=tk.W).pack(side=tk.LEFT)
        for val in gui_settings.ARM_CHOICES:
            rb = tk.Radiobutton(row, text=gui_settings.ARM_LABELS[val], value=val,
                                variable=self.arms_var, bg=BG, fg=FG, selectcolor='#3a3a3a',
                                activebackground=BG, activeforeground=FG, takefocus=0)
            rb.pack(side=tk.LEFT, padx=(0, 10))
            self._inputs.append(rb)
        self.grip_bp_var = tk.BooleanVar()
        self.cam_bp_var = tk.BooleanVar()
        for var, text in ((self.grip_bp_var, '不用夾爪（不啟動 gripper_node，也不檢查夾爪）'),
                          (self.cam_bp_var, '相機可缺（沒接的相機錄成黑畫面）')):
            cb = tk.Checkbutton(f, text=text, variable=var, bg=BG, fg=FG,
                                selectcolor='#3a3a3a', activebackground=BG,
                                activeforeground=FG, anchor=tk.W, takefocus=0)
            cb.pack(fill=tk.X)
            self._inputs.append(cb)

    def _build_params(self, parent):
        self.param_vars = {}
        for group, title in (('safety', '安全參數'), ('gripper', '夾爪參數')):
            f = self._section(parent, title)
            for (g, key), (lo, hi, _t, label, unit) in gui_settings.LIMITS.items():
                if g != group:
                    continue
                row = tk.Frame(f, bg=BG)
                row.pack(fill=tk.X, pady=1)
                tk.Label(row, text=label, bg=BG, fg=FG, width=12,
                         anchor=tk.W).pack(side=tk.LEFT)
                var = tk.StringVar()
                ent = tk.Entry(row, textvariable=var, width=9, bg='#141414', fg=FG,
                               insertbackground=FG, disabledbackground='#2a2a2a',
                               font=MONO_SM)
                ent.pack(side=tk.LEFT)
                default = gui_settings.DEFAULTS[g][key]
                tk.Label(row, text=f'{unit}   範圍 {lo:g}~{hi:g}，預設 {default:g}',
                         bg=BG, fg=FG_DIM, font=F(9)).pack(side=tk.LEFT, padx=6)
                self.param_vars[(g, key)] = var
                self._inputs.append(ent)
            if group == 'gripper':
                self.oc_var = tk.BooleanVar()
                cb = tk.Checkbutton(f, text='過載凍結（夾到東西負載超過門檻時停住）',
                                    variable=self.oc_var, bg=BG, fg=FG,
                                    selectcolor='#3a3a3a', activebackground=BG,
                                    activeforeground=FG, anchor=tk.W, takefocus=0)
                cb.pack(fill=tk.X)
                self._inputs.append(cb)

    def _build_mapping(self, parent):
        f = self._section(parent, '裝置對應（存到 hardware_map.<主機名稱>.json）')
        self.map_vars = {}
        self.map_boxes = {}
        for key, label in (('can:left', '左臂 CAN'), ('can:right', '右臂 CAN'),
                           ('cam:left_gripper', '左夾爪相機'),
                           ('cam:right_gripper', '右夾爪相機'),
                           ('cam:side', '側面相機')):
            row = tk.Frame(f, bg=BG)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=label, bg=BG, fg=FG, width=12, anchor=tk.W).pack(side=tk.LEFT)
            var = tk.StringVar(value=NONE_CHOICE)
            box = ttk.Combobox(row, textvariable=var, state='readonly', width=44,
                               values=[NONE_CHOICE], font=MONO_SM)
            box.pack(side=tk.LEFT)
            self.map_vars[key] = var
            self.map_boxes[key] = box
            self._inputs.append(box)
        row = tk.Frame(f, bg=BG)
        row.pack(fill=tk.X, pady=(4, 0))
        self.scan_btn = tk.Button(row, text='重新掃描', font=F(10),
                                  bg='#5a5a5a', fg=FG, takefocus=0, command=self.rescan)
        self.scan_btn.pack(side=tk.LEFT)
        swap = tk.Button(row, text='左右 CAN 對調', font=F(10),
                         bg='#5a5a5a', fg=FG, takefocus=0, command=self._swap_can)
        swap.pack(side=tk.LEFT, padx=(8, 0))
        self.map_save_btn = tk.Button(row, text='儲存對應', font=F(10, 'bold'),
                                      bg=INFO, fg='white', takefocus=0,
                                      command=self.save_mapping)
        self.map_save_btn.pack(side=tk.LEFT, padx=(8, 0))
        self._inputs += [swap, self.map_save_btn]
        self.map_msg = tk.Label(f, text='', bg=BG, fg=FG_DIM, anchor=tk.W, justify=tk.LEFT,
                                font=F(9))
        auto_wrap(self.map_msg)
        self.map_msg.pack(fill=tk.X, pady=(4, 0))
        auto_wrap(tk.Label(f, text='U2D2（leader / 夾爪）的序列埠用 udev 規則固定名稱，'
                                   '要改請在主機跑 setup_u2d2_udev.py。目前狀態見右邊。',
                           bg=BG, fg=FG_DIM, anchor=tk.W, justify=tk.LEFT,
                           font=F(9))).pack(fill=tk.X)

    # ==================================================================
    # 表單 ↔ 設定
    # ==================================================================

    def _load_form(self, cfg):
        self.arms_var.set(cfg['bypass']['arms'])
        self.grip_bp_var.set(cfg['bypass']['gripper'])
        self.cam_bp_var.set(cfg['bypass']['cameras'])
        for (g, key), var in self.param_vars.items():
            var.set(f'{cfg[g][key]:g}')
        self.oc_var.set(cfg['gripper']['oc_protect'])
        self.save_msg.config(text='', fg=FG_DIM)

    def _read_form(self):
        data = {'bypass': {'arms': self.arms_var.get(),
                           'gripper': self.grip_bp_var.get(),
                           'cameras': self.cam_bp_var.get()},
                'safety': {}, 'gripper': {'oc_protect': self.oc_var.get()}}
        for (g, key), var in self.param_vars.items():
            data[g][key] = var.get().strip()
        # 相機方向在 ③ 相機頁設定，這頁不改，但存檔時要保留，不然會被蓋回預設值
        data['cameras'] = dict(self.gui.settings.get('cameras') or {})
        return data

    def nodes_running(self):
        st = self.gui.supervisor.status()
        return [k for k, v in st.items() if v.get('alive')]

    def save_settings(self):
        running = self.nodes_running()
        if running:
            self.save_msg.config(text=f'✗ {"、".join(running)} 還在執行，不能修改', fg=BAD)
            return
        cfg, errors = gui_settings.validate(self._read_form())
        if errors:
            self.save_msg.config(text='✗ ' + '；'.join(errors), fg=BAD)
            return
        old = self.gui.settings
        if self.gui.demo:
            where = 'demo：只在這次有效，不寫檔'
        else:
            try:
                where = '已存到 ' + gui_settings.save(cfg)
            except Exception as e:
                self.save_msg.config(text=f'✗ 存檔失敗：{e}', fg=BAD)
                return
        self.gui.apply_settings(cfg)
        changes = self._describe_changes(old, cfg)
        self.save_msg.config(text=f'✓ {where}。' + (f'變更：{changes}' if changes else '沒有變更'),
                             fg=OK)

    @staticmethod
    def _describe_changes(old, new):
        out = []
        if old['bypass'] != new['bypass']:
            items = gui_settings.bypass_items(new)
            out.append('bypass=' + ('、'.join(items) if items else '無'))
        for (g, key), (_lo, _hi, _t, label, unit) in gui_settings.LIMITS.items():
            if old[g][key] != new[g][key]:
                out.append(f'{label} {old[g][key]:g}→{new[g][key]:g}{unit}')
        if old['gripper']['oc_protect'] != new['gripper']['oc_protect']:
            out.append('過載凍結 ' + ('開' if new['gripper']['oc_protect'] else '關'))
        return '；'.join(out)

    # ==================================================================
    # 裝置對應
    # ==================================================================

    def rescan(self):
        if self._scan_busy:
            return
        self._scan_busy = True
        self.map_msg.config(text='掃描中…', fg=FG_DIM)

        def work():
            try:
                import identify_hardware as ih
                can = ih.list_can_interfaces()
                cams = ih.list_cameras()
                cur_can, can_basis = ih.resolve_can(partial=True)
                cur_cam, cam_basis = ih.resolve_cameras()
                self._scan = {'can': can, 'cameras': cams, 'when': time.time(),
                              'error': None, 'cur_can': cur_can or {},
                              'cur_cam': cur_cam or {}, 'map': ih.active_map_path(),
                              'u2d2': self._u2d2_state()}
            except Exception as e:
                self._scan = {'can': [], 'cameras': [], 'when': time.time(),
                              'error': str(e), 'cur_can': {}, 'cur_cam': {},
                              'map': None, 'u2d2': self._u2d2_state()}
            self._scan_busy = False
            self._scan_fresh = True
        threading.Thread(target=work, daemon=True).start()

    @staticmethod
    def _u2d2_state():
        out = {}
        for name in ('/dev/u2d2_leader', '/dev/u2d2_gripper'):
            out[name] = os.path.realpath(name) if os.path.exists(name) else None
        return out

    @staticmethod
    def _can_label(item):
        bits = [item['name'], item.get('state') or '']
        if item.get('serial'):
            bits.append(f"序號 {item['serial']}")
        elif item.get('port'):
            bits.append(f"埠 {item['port']}")
        return '  '.join(b for b in bits if b)

    @staticmethod
    def _cam_label(item):
        bits = [item['node'], item.get('product') or item.get('name') or '']
        if item.get('serial'):
            bits.append(f"序號 {item['serial']}")
        elif item.get('port'):
            bits.append(f"埠 {item['port']}")
        return '  '.join(b for b in bits if b)

    def _fill_mapping(self):
        """掃描結果回來後，在主執行緒填下拉選單。"""
        sc = self._scan
        can_labels = [NONE_CHOICE] + [self._can_label(i) for i in sc['can']]
        cam_labels = [NONE_CHOICE] + [self._cam_label(i) for i in sc['cameras']]
        for key, box in self.map_boxes.items():
            kind, name = key.split(':')
            box.config(values=can_labels if kind == 'can' else cam_labels)
            items = sc['can'] if kind == 'can' else sc['cameras']
            cur = (sc.get('cur_can') if kind == 'can' else sc.get('cur_cam')) or {}
            node = cur.get(name)
            pick = NONE_CHOICE
            for item in items:
                if (item.get('name') or item.get('node')) == node:
                    pick = self._can_label(item) if kind == 'can' else self._cam_label(item)
            self.map_vars[key].set(pick)
        if sc.get('error'):
            self.map_msg.config(text=f'✗ 掃描失敗：{sc["error"]}', fg=BAD)
        else:
            self.map_msg.config(
                text=f'找到 {len(sc["can"])} 個 CAN、{len(sc["cameras"])} 支相機。'
                     f'目前對應表：{sc.get("map") or "（沒有）"}', fg=FG_DIM)

    def _swap_can(self):
        a, b = self.map_vars['can:left'].get(), self.map_vars['can:right'].get()
        self.map_vars['can:left'].set(b)
        self.map_vars['can:right'].set(a)

    def _picked(self, key):
        kind = key.split(':')[0]
        label = self.map_vars[key].get()
        if label == NONE_CHOICE:
            return None
        items = self._scan['can'] if kind == 'can' else self._scan['cameras']
        fn = self._can_label if kind == 'can' else self._cam_label
        for item in items:
            if fn(item) == label:
                return item
        return None

    def save_mapping(self):
        running = self.nodes_running()
        if running:
            self.map_msg.config(text=f'✗ {"、".join(running)} 還在執行，不能修改', fg=BAD)
            return
        can = {s: self._picked(f'can:{s}') for s in ('left', 'right')}
        cams = {k: self._picked(f'cam:{k}') for k in ('left_gripper', 'right_gripper', 'side')}
        if can['left'] and can['right'] and can['left']['name'] == can['right']['name']:
            self.map_msg.config(text='✗ 左右臂選了同一個 CAN 介面', fg=BAD)
            return
        nodes = [c['node'] for c in cams.values() if c]
        if len(nodes) != len(set(nodes)):
            self.map_msg.config(text='✗ 兩個位置選了同一支相機', fg=BAD)
            return
        weak = [k for k, v in list(can.items()) + list(cams.items())
                if v and not v.get('serial')]
        if self.gui.demo:
            self.map_msg.config(text='demo 模式不寫入對應表', fg=WARN)
            return
        try:
            import identify_hardware as ih
            path = ih.set_mapping(can=can, cameras=cams)
        except Exception as e:
            self.map_msg.config(text=f'✗ 寫入失敗：{e}', fg=BAD)
            return
        note = f'✓ 已寫入 {path}。重新執行第一頁步驟③ 才會用新的 CAN 對應；' \
               f'相機要重開 GUI 才會用新的對應。'
        if weak:
            note += f'\n⚠ {weak} 沒有序號，是用 USB 埠記的，換孔就會跑掉。'
        self.map_msg.config(text=note, fg=OK if not weak else WARN)
        self.gui.log(f'裝置對應已更新：{path}')
        self.rescan()

    # ==================================================================
    # 每幀更新（只在這頁顯示中且已解鎖時呼叫）
    # ==================================================================

    def update(self, snap):
        if not self.unlocked:
            return
        now = time.monotonic()
        left = AUTO_LOCK_S - (now - self.last_activity)
        if left <= 0:
            self.lock('超過 5 分鐘沒有操作，自動上鎖')
            return
        self.lock_note.config(text=f'離開這一頁或 {int(left // 60)}:{int(left % 60):02d} '
                                   f'後沒操作會自動上鎖')

        if getattr(self, '_scan_fresh', False):
            self._scan_fresh = False
            self._fill_mapping()

        running = self.nodes_running()
        editable = not running
        if editable != self._editable:
            self._editable = editable
            for w in self._inputs:
                try:
                    w.config(state=(tk.NORMAL if editable else tk.DISABLED)
                             if not isinstance(w, ttk.Combobox)
                             else ('readonly' if editable else 'disabled'))
                except Exception:
                    pass
        if running:
            self.edit_msg.config(
                text=f'{"、".join(running)} 執行中，設定只能看不能改。'
                     f'要修改請先回第一頁按「全部停止並斷開」。', fg=WARN)
        else:
            self.edit_msg.config(text='可以修改。參數會在下次啟動節點時帶入。', fg=FG_DIM)

        self._status_tick += 1
        if self._status_tick % 3 == 0:
            self._render_status(snap)

    # ---- 狀態文字 ----

    def _render_status(self, snap):
        lines = []   # (文字, tag)

        def add(text='', tag=None):
            lines.append((text, tag))

        cfg = self.gui.settings
        add('■ 目前生效的設定', 'head')
        items = gui_settings.bypass_items(cfg)
        add('  bypass   : ' + ('、'.join(items) if items else '無'), 'warn' if items else 'dim')
        s, g = cfg['safety'], cfg['gripper']
        add(f"  安全     : 零位±{s['zero_tol_deg']:g}°  對位±{s['match_tol_deg']:g}°  "
            f"逾時{s['cmd_timeout_s']:g}s  速度{s['max_speed_deg_s']:g}°/s  "
            f"接合{s['engage_speed_deg_s']:g}°/s")
        add(f"  夾爪     : PWM {g['pwm_limit']}  門檻 {g['load_threshold']}  "
            f"過載凍結 {'開' if g['oc_protect'] else '關'}")
        add()

        add('■ 節點', 'head')
        st = self.gui.supervisor.status()
        for key, label in (('leader', 'leader_publisher'), ('bridge', 'bridge'),
                           ('gripper', 'gripper_node')):
            p = st.get(key)
            if p and p['alive']:
                up = p.get('uptime') or 0
                add(f'  {label:<17}執行中  pid {p["pid"]}  已跑 {int(up // 60)}分{int(up % 60):02d}秒', 'ok')
            elif p:
                add(f'  {label:<17}已停止（exit {p.get("exit_code")}）', 'warn')
            else:
                skip = key == 'gripper' and cfg['bypass']['gripper']
                add(f'  {label:<17}' + ('bypass，不啟動' if skip else '未啟動'), 'dim')
        add()

        ld = snap['leader']
        add('■ Leader', 'head')
        if ld.get('online'):
            hz = ld.get('read_hz')
            add(f"  連線，{ld['motor_count']}/{ld['expected']} 顆可讀"
                + (f'，讀取 {hz:.0f} Hz' if hz else '')
                + ('，發布中' if ld.get('publishing') else '，未發布'),
                'ok' if ld['motor_count'] >= ld['expected'] else 'warn')
            found = ld.get('found') or {}
            miss = [m for m in ld.get('active_ids', []) if not found.get(m)]
            if miss:
                add(f'  讀不到 ID：{miss}', 'bad')
        else:
            add('  離線', 'dim')
        add()

        arm = snap['arm']
        add('■ 手臂', 'head')
        if not arm.get('online'):
            add('  離線（bridge 沒有在發布診斷）', 'dim')
        else:
            loop = arm.get('loop') or {}
            add(f"  狀態 {arm.get('state')}   控制迴圈 "
                f"{(loop.get('hz') or 0):.0f}/{(loop.get('target_hz') or 0):.0f} Hz   "
                f"掉包 L {arm['tx_drop'][0]:.2f}% R {arm['tx_drop'][1]:.2f}%")
            add('  關節  狀態      實測°    目標°   MOS°C  線圈°C', 'dim')
            tags = arm.get('active_tags') or ['L', 'R']
            for tag in ('L', 'R'):
                if tag not in tags:
                    add(f'  {tag}臂  bypass', 'dim')
                    continue
                for j in range(1, 8):
                    d = arm['joints'].get((tag, j))
                    if d is None:
                        add(f'  {tag}{j}    沒有資料', 'bad')
                        continue
                    code = d.get('status')
                    code = int(code) if code is not None else -1
                    text = DM_STATUS_TEXT.get(code, f'碼{code}')
                    tmax = max(d.get('temp_mos') or 0, d.get('temp_rotor') or 0)
                    tag_c = 'bad' if code != 1 or tmax >= 85 else ('warn' if tmax >= 70 else None)
                    add(f"  {tag}{j}    {text:<6}{_f(d.get('pos_deg')):>9}{_f(d.get('target_deg')):>9}"
                        f"{_i(d.get('temp_mos')):>7}{_i(d.get('temp_rotor')):>8}", tag_c)
        add()

        grip = snap['gripper']
        add('■ 夾爪', 'head')
        if cfg['bypass']['gripper']:
            add('  bypass，不使用', 'dim')
        elif not grip.get('online'):
            add('  離線（gripper_node 沒有在發布診斷）', 'dim')
        else:
            add(f"  生效中的設定：PWM {_i(grip.get('pwm_limit'))}  門檻 {_i(grip.get('load_threshold'))}"
                f"  過載凍結 {'開' if grip.get('oc_enabled') else '關'}", 'dim')
            for side in ('left', 'right'):
                d = (grip.get('sides') or {}).get(side) or {}
                name = '左' if side == 'left' else '右'
                if side not in grip.get('required', []):
                    add(f'  {name}  不需要（單臂）', 'dim')
                    continue
                if not d.get('online'):
                    add(f'  {name}  離線', 'bad')
                    continue
                err = d.get('hw_error')
                bad = bool(err) or d.get('overcurrent')
                add(f"  {name}  溫度 {_i(d.get('temp_c'))}°C  負載 {_i(d.get('load_raw'))}"
                    f"  硬體錯誤 {_i(err)}" + ('  過載凍結中' if d.get('overcurrent') else ''),
                    'bad' if bad else 'ok')
        add()

        sc = self._scan
        add('■ CAN / 相機 / U2D2（按「重新掃描」更新）', 'head')
        if sc.get('when') is None:
            add('  尚未掃描', 'dim')
        else:
            cur_can = sc.get('cur_can') or {}
            for item in sc['can']:
                role = [('左臂' if s == 'left' else '右臂') for s, n in cur_can.items()
                        if n == item['name']]
                up = (item.get('state') or '').startswith('UP')
                add(f"  {self._can_label(item)}" + (f'  → {role[0]}' if role else ''),
                    'ok' if up else 'warn')
            if not sc['can']:
                add('  沒有 CAN 介面', 'warn')
            cur_cam = sc.get('cur_cam') or {}
            for item in sc['cameras']:
                role = [k for k, n in cur_cam.items() if n == item['node']]
                add(f"  {self._cam_label(item)}" + (f'  → {role[0]}' if role else ''),
                    'ok' if role else 'dim')
            if not sc['cameras']:
                add('  沒有相機', 'warn')
            for name, real in (sc.get('u2d2') or {}).items():
                add(f'  {name} → {real}' if real else f'  {name} 不存在',
                    'ok' if real else 'bad')

        self._write_status(lines)

    def _write_status(self, lines):
        t = self.status
        y = t.yview()[0]
        t.config(state=tk.NORMAL)
        t.delete('1.0', tk.END)
        for text, tag in lines:
            if tag:
                t.insert(tk.END, text + '\n', tag)
            else:
                t.insert(tk.END, text + '\n')
        t.config(state=tk.DISABLED)
        t.yview_moveto(y)


def _f(v):
    return '---' if v is None else f'{v:+.1f}'


def _i(v):
    return '---' if v is None else f'{int(v)}'
