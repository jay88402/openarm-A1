#!/usr/bin/env python3
"""
camera_page.py - GUI 的相機頁，以及點畫面放大的顯示層

相機頁：
  * 三支相機的畫面和狀態（裝置、對應依據、要求 / 實際解析度、格式、幀率、錯誤）
  * 每支相機可以選方向（不翻轉 / 旋轉 180° / 左右鏡像 / 上下翻轉），
    選了馬上生效，錄製也用同樣的方向。錄製中不能改。
  * 下方列出這台電腦偵測到的所有相機裝置

放大顯示（ZoomOverlay）：
  * 點相機畫面 → 蓋住分頁區域放大顯示（頂部的緊急停止不會被蓋住）
  * 點畫面以外的黑色區域 → 回到一般畫面
  * 相機頁和錄製頁共用
"""

import os as _os
import sys as _sys
_PKG_DIR = _os.path.dirname(_os.path.abspath(__file__))
if _PKG_DIR not in _sys.path:
    _sys.path.insert(0, _PKG_DIR)

import threading
import tkinter as tk
from tkinter import ttk

from ui_scale import F, auto_wrap
import gui_settings
from camera_hub import CAMERA_LABELS, fit_size, to_photo

BG = '#1e1e1e'
BG_PANEL = '#2b2b2b'
FG = '#e0e0e0'
FG_DIM = '#808080'
OK = '#4CAF50'
WARN = '#FFB300'
BAD = '#f44336'
INFO = '#42A5F5'


class ZoomOverlay:
    """蓋在分頁區上的放大畫面。"""

    def __init__(self, root, cover, hub):
        self.root = root
        self.cover = cover          # 要蓋住的 widget（notebook）
        self.hub = hub
        self.key = None
        self._photo = None
        self._img_rect = (0, 0, 0, 0)
        self.frame = tk.Frame(root, bg='#000000')
        self.title = tk.Label(self.frame, text='', bg='#000000', fg=FG,
                              font=F(12, 'bold'), anchor=tk.W, padx=10, pady=4)
        self.title.pack(fill=tk.X)
        self.canvas = tk.Canvas(self.frame, bg='#000000', highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind('<Button-1>', self._on_click)
        self.title.bind('<Button-1>', lambda e: self.hide())

    @property
    def shown(self):
        return self.key is not None

    def show(self, key):
        self.key = key
        self.title.config(text=f'{CAMERA_LABELS.get(key, key)}　'
                               f'（點畫面以外的地方回到一般畫面）')
        self.frame.place(in_=self.cover, relx=0, rely=0, relwidth=1, relheight=1)
        self.frame.lift()
        self._photo = None

    def hide(self):
        self.key = None
        self._photo = None
        self.frame.place_forget()

    def _on_click(self, e):
        x0, y0, x1, y1 = self._img_rect
        if not (x0 <= e.x <= x1 and y0 <= e.y <= y1):
            self.hide()

    def update(self):
        if self.key is None:
            return
        w = max(self.canvas.winfo_width(), 1)
        h = max(self.canvas.winfo_height(), 1)
        img = self.hub.processed(self.key) if self.hub.opened else None
        self.canvas.delete('all')
        if img is None or w < 40 or h < 40:
            self._img_rect = (0, 0, 0, 0)
            self.canvas.create_text(w // 2, h // 2, text='沒有畫面', fill=FG_DIM, font=F(14))
            return
        size = fit_size(img, w - 20, h - 20)
        try:
            self._photo = to_photo(img, *size)
        except Exception:
            return
        self.canvas.create_image(w // 2, h // 2, image=self._photo)
        self._img_rect = (w // 2 - size[0] // 2, h // 2 - size[1] // 2,
                          w // 2 + size[0] // 2, h // 2 + size[1] // 2)


class CameraPage:

    def __init__(self, parent, gui):
        self.parent = parent
        self.gui = gui
        self.hub = gui.camera_hub
        self._photos = {}
        self._opening = False
        self._devices = None
        self._dev_fresh = False
        self._n = 0
        self._build()

    # ---- 版面 ----

    def _build(self):
        head = tk.Frame(self.parent, bg=BG_PANEL, padx=10, pady=6)
        head.pack(fill=tk.X, pady=(0, 6))
        self.open_btn = tk.Button(head, text='開啟相機', font=F(11, 'bold'), bg=INFO,
                                  fg='white', takefocus=0, command=self.open_cameras)
        self.open_btn.pack(side=tk.LEFT)
        self.head_msg = auto_wrap(tk.Label(
            head, text='相機在第一次進入這一頁或錄製頁時開啟。點畫面可以放大。',
            bg=BG_PANEL, fg=FG_DIM, font=F(10), anchor=tk.W, justify=tk.LEFT))
        self.head_msg.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(12, 0))

        self.grid = tk.Frame(self.parent, bg=BG)
        self.grid.pack(fill=tk.BOTH, expand=True)
        self.tiles = {}
        for i, key in enumerate(self.hub.KEYS):
            self.grid.columnconfigure(i, weight=1, uniform='cam')
            tile = ttk.LabelFrame(self.grid, text=CAMERA_LABELS.get(key, key), padding=4)
            tile.grid(row=0, column=i, sticky='nsew', padx=3)
            canvas = tk.Canvas(tile, bg='#101010', highlightthickness=0,
                               width=160, height=120, cursor='hand2')
            canvas.pack(fill=tk.BOTH, expand=True)
            canvas.bind('<Button-1>', lambda e, k=key: self.gui.show_zoom(k))
            row = tk.Frame(tile, bg=BG)
            row.pack(fill=tk.X, pady=(4, 0))
            tk.Label(row, text='方向', bg=BG, fg=FG, font=F(10)).pack(side=tk.LEFT)
            var = tk.StringVar(value=gui_settings.ORIENT_LABELS[
                self.gui.settings['cameras'].get(key, 'none')])
            box = ttk.Combobox(row, textvariable=var, state='readonly', width=10,
                               values=[gui_settings.ORIENT_LABELS[m]
                                       for m in gui_settings.ORIENT_CHOICES],
                               font=F(10))
            box.pack(side=tk.LEFT, padx=(6, 0))
            box.bind('<<ComboboxSelected>>', lambda e, k=key: self._on_orient(k))
            info = auto_wrap(tk.Label(tile, text='', bg=BG, fg=FG_DIM, font=F(9, mono=True),
                                      anchor=tk.W, justify=tk.LEFT), margin=8)
            info.pack(fill=tk.X, pady=(4, 0))
            self.tiles[key] = {'canvas': canvas, 'var': var, 'box': box, 'info': info}
        self.grid.rowconfigure(0, weight=1)

        self.orient_msg = auto_wrap(tk.Label(
            self.parent, text='', bg=BG, fg=FG_DIM, font=F(10), anchor=tk.W, justify=tk.LEFT))
        self.orient_msg.pack(fill=tk.X, pady=(6, 0))
        auto_wrap(tk.Label(
            self.parent,
            text='注意：部署端 openarm_deploy/arm_io.py 固定把側面相機轉 180°、其他不轉。'
                 '這裡改了方向，部署端也要改成一樣，不然訓練和推論看到的畫面方向不同。',
            bg=BG, fg=WARN, font=F(9), anchor=tk.W, justify=tk.LEFT)).pack(fill=tk.X)

        devs = ttk.LabelFrame(self.parent, text='這台電腦偵測到的相機裝置', padding=4)
        devs.pack(fill=tk.X, pady=(6, 0))
        top = tk.Frame(devs, bg=BG)
        top.pack(fill=tk.X)
        tk.Button(top, text='重新掃描', font=F(10), bg='#5a5a5a', fg=FG, takefocus=0,
                  command=self.scan_devices).pack(side=tk.LEFT)
        self.dev_text = tk.Text(devs, bg='#141414', fg='#c8c8c8', font=F(9, mono=True),
                                height=5, wrap=tk.NONE, relief=tk.FLAT)
        self.dev_text.pack(fill=tk.X, pady=(4, 0))
        self.dev_text.config(state=tk.DISABLED)

    # ---- 動作 ----

    def on_show(self):
        """切到這一頁時呼叫。"""
        if not self.hub.opened:
            self.open_cameras()
        if self._devices is None:
            self.scan_devices()

    def open_cameras(self):
        if self.hub.opened or self._opening:
            return
        self._opening = True
        self.open_btn.config(state=tk.DISABLED, text='開啟中…')

        def work():
            try:
                self.hub.ensure_open()
            except Exception as e:
                self.gui.log(f'✗ 相機開啟失敗：{e}')
            self._opening = False
        threading.Thread(target=work, daemon=True).start()

    def scan_devices(self):
        def work():
            try:
                import identify_hardware as ih
                self._devices = ih.list_cameras()
            except Exception as e:
                self._devices = [{'node': f'掃描失敗：{e}'}]
            self._dev_fresh = True
        threading.Thread(target=work, daemon=True).start()

    def _on_orient(self, key):
        label = self.tiles[key]['var'].get()
        mode = next(m for m, lb in gui_settings.ORIENT_LABELS.items() if lb == label)
        cur = self.gui.settings['cameras'].get(key, 'none')
        if mode == cur:
            return
        rp = self.gui.record_page
        if rp is not None and (rp.is_recording or rp.pending_save):
            self.tiles[key]['var'].set(gui_settings.ORIENT_LABELS[cur])
            self.orient_msg.config(text='✗ 錄製中（或有還沒儲存的一集）不能改相機方向', fg=BAD)
            return
        cfg = dict(self.gui.settings)
        cfg['cameras'] = dict(cfg['cameras'], **{key: mode})
        cfg, errors = gui_settings.validate(cfg)
        if errors:
            self.orient_msg.config(text='✗ ' + '；'.join(errors), fg=BAD)
            return
        if self.gui.demo:
            where = 'demo：不寫檔'
        else:
            try:
                where = '已存到 ' + gui_settings.save(cfg)
            except Exception as e:
                self.tiles[key]['var'].set(gui_settings.ORIENT_LABELS[cur])
                self.orient_msg.config(text=f'✗ 存檔失敗：{e}', fg=BAD)
                return
        self.gui.settings = cfg
        self.gui.log(f'相機方向：{key} → {gui_settings.ORIENT_LABELS[mode]}')
        self.orient_msg.config(
            text=f'✓ {CAMERA_LABELS.get(key, key)} 改成「{gui_settings.ORIENT_LABELS[mode]}」，'
                 f'馬上生效，之後錄的資料也用這個方向。（{where}）', fg=OK)

    # ---- 每幀 ----

    def update(self):
        self._n += 1
        if self.hub.opened and not self._opening:
            self.open_btn.config(state=tk.DISABLED, text='相機已開啟')
        if self._dev_fresh:
            self._dev_fresh = False
            self._render_devices()
        for key, t in self.tiles.items():
            st = self.hub.status(key) if self.hub.opened else {}
            self._render_info(key, t, st)
            self._render_frame(key, t['canvas'])

    def _render_info(self, key, t, st):
        if not self.hub.opened:
            t['info'].config(text='尚未開啟', fg=FG_DIM)
            return
        lines = [f"裝置  {st.get('path') or '—'}",
                 f"依據  {st.get('basis') or '—'}"]
        req, act = st.get('req'), st.get('actual')
        color = FG_DIM
        if act:
            res = f"解析度 {act[0]}x{act[1]}（要求 {req[0]}x{req[1]}）"
            if req and tuple(act) != tuple(req):
                res += ' ⚠ 不符，可能被相機裁切'
                color = WARN
            lines.append(res)
            lines.append(f"格式 {st.get('fourcc') or '?'}   幀率 {st.get('fps') or 0:.1f}   "
                         f"已收 {st.get('frames', 0)} 張")
        if st.get('error'):
            lines.append(f"錯誤  {st['error']}")
            color = BAD
        t['info'].config(text='\n'.join(lines), fg=color)

    def _render_frame(self, key, canvas):
        w = max(canvas.winfo_width(), 1)
        h = max(canvas.winfo_height(), 1)
        img = self.hub.processed(key) if self.hub.opened else None
        canvas.delete('all')
        if img is None or w < 30 or h < 30:
            canvas.create_text(w // 2, h // 2, fill=FG_DIM, font=F(10),
                               text='開啟中…' if self._opening else '沒有畫面')
            return
        size = fit_size(img, w, h)
        try:
            photo = to_photo(img, *size)
        except Exception:
            return
        canvas.create_image(w // 2, h // 2, image=photo)
        self._photos[key] = photo     # 保留參考，不然會被回收變黑

    def _render_devices(self):
        used = {}
        if self.hub.opened:
            for k in self.hub.KEYS:
                p = (self.hub.info.get(k) or {}).get('path')
                if p:
                    used[_os.path.realpath(p)] = k
        lines = []
        for d in self._devices or []:
            node = d.get('node', '?')
            role = used.get(_os.path.realpath(node)) if node.startswith('/dev') else None
            bits = [node, d.get('product') or d.get('name') or '']
            if d.get('serial'):
                bits.append(f"序號 {d['serial']}")
            if d.get('port'):
                bits.append(f"埠 {d['port']}")
            if role:
                bits.append(f'→ {CAMERA_LABELS.get(role, role)}')
            lines.append('  '.join(b for b in bits if b))
        if not lines:
            lines = ['沒有偵測到相機（WSL2 預設核心沒有 UVC 驅動，見 DEPLOY.md）']
        self.dev_text.config(state=tk.NORMAL)
        self.dev_text.delete('1.0', tk.END)
        self.dev_text.insert(tk.END, '\n'.join(lines))
        self.dev_text.config(state=tk.DISABLED)
