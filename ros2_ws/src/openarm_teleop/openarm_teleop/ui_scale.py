#!/usr/bin/env python3
"""
ui_scale.py - 讓 GUI 跟著視窗大小縮放

做法：
  * 所有字型都用 F(大小, 'bold', mono=True) 取得「具名字型」。視窗大小改變時，
    統一改這些字型的大小。按鈕的 width / height 是以字元為單位，所以按鈕會跟著一起縮放。
  * 內容放不下時用 ScrollFrame 捲動，不會有東西被擠出視窗外（v3 的設零點按鈕就是這樣不見的）。
  * auto_wrap(label) 讓長文字依實際寬度換行。

快捷鍵：Ctrl + =  放大、Ctrl + -  縮小、Ctrl + 0  回到自動。
"""

import tkinter as tk

BASE_W, BASE_H = 1500, 980       # 設計時的視窗大小，比例 1.0
MIN_SCALE, MAX_SCALE = 0.75, 1.6
SANS = 'DejaVu Sans'
MONO = 'DejaVu Sans Mono'

_REG = {}          # 名稱 -> (字型, 基準大小, 粗細)
_FONTS = {}        # 名稱 -> tkinter.font.Font
_root = None
_state = {'auto': 1.0, 'user': 1.0, 'applied': None, 'pending': None}
_listeners = []


def F(size, weight='normal', mono=False):
    """回傳具名字型的名稱，可以直接給 font= 用。"""
    weight = 'bold' if 'bold' in str(weight) else 'normal'
    name = f"oa_{'m' if mono else 's'}{size}{'b' if weight == 'bold' else ''}"
    if name not in _REG:
        _REG[name] = (MONO if mono else SANS, size, weight)
        if _root is not None:
            _create(name)
    return name


def scale():
    return _state['applied'] or 1.0


def on_scale(cb):
    """比例改變時呼叫 cb(比例)。"""
    _listeners.append(cb)


def _size(base):
    return max(6, int(round(base * scale())))


def _create(name):
    import tkinter.font as tkfont
    family, size, weight = _REG[name]
    try:
        f = tkfont.Font(root=_root, name=name, family=family, size=_size(size),
                        weight=weight, exists=False)
    except tk.TclError:
        # 同一個 Tcl 直譯器裡已經有這個名字（例如重開視窗）
        f = tkfont.Font(root=_root, name=name, exists=True)
        f.configure(family=family, size=_size(size), weight=weight)
    _FONTS[name] = f


def install(root, fit_screen=True):
    """建立視窗後立刻呼叫，要在建立任何 widget 之前。"""
    global _root
    _root = root
    _FONTS.clear()
    if fit_screen:
        # 第一次開啟就配合螢幕大小，不要一開就超出螢幕
        try:
            sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
            w = min(BASE_W, int(sw * 0.96))
            h = min(BASE_H, int(sh * 0.90))
            root.geometry(f'{w}x{h}')
            _state['auto'] = _clamp(min(w / BASE_W, h / BASE_H))
        except Exception:
            pass
    _state['applied'] = _clamp(_state['auto'] * _state['user'])
    for name in list(_REG):
        _create(name)
    root.bind('<Configure>', _on_configure, add='+')
    for seq, fn in (('<Control-equal>', lambda e: zoom(1.1)),
                    ('<Control-plus>', lambda e: zoom(1.1)),
                    ('<Control-KP_Add>', lambda e: zoom(1.1)),
                    ('<Control-minus>', lambda e: zoom(1 / 1.1)),
                    ('<Control-KP_Subtract>', lambda e: zoom(1 / 1.1)),
                    ('<Control-0>', lambda e: zoom(None))):
        root.bind_all(seq, fn, add='+')


def _clamp(v):
    return max(MIN_SCALE, min(MAX_SCALE, v))


def _on_configure(event):
    if _root is None or event.widget is not _root:
        return
    w, h = event.width, event.height
    if w < 50 or h < 50:
        return
    _state['auto'] = _clamp(min(w / BASE_W, h / BASE_H))
    # 拖拉視窗時會連續觸發，等停下來再套用
    if _state['pending'] is not None:
        try:
            _root.after_cancel(_state['pending'])
        except Exception:
            pass
    _state['pending'] = _root.after(150, _apply)


def zoom(factor):
    """factor=None 回到自動；否則在自動比例上再乘一個倍數。"""
    if factor is None:
        _state['user'] = 1.0
    else:
        _state['user'] = max(0.5, min(2.0, _state['user'] * factor))
    _apply()


def _apply():
    _state['pending'] = None
    new = _clamp(_state['auto'] * _state['user'])
    old = _state['applied']
    if old is not None and abs(new - old) < 0.02:
        return
    _state['applied'] = new
    for name, f in _FONTS.items():
        try:
            f.configure(size=_size(_REG[name][1]))
        except Exception:
            pass
    for cb in list(_listeners):
        try:
            cb(new)
        except Exception:
            pass


def auto_wrap(label, margin=12, minimum=120):
    """label 依自己的實際寬度換行（label 要用 fill=X 排版）。"""
    def _cb(e):
        w = max(minimum, e.width - margin)
        if abs(int(label.cget('wraplength') or 0) - w) > 4:
            label.config(wraplength=w)
    label.bind('<Configure>', _cb, add='+')
    return label


_SCROLLERS = []
_WHEEL_BOUND = [False]


def _install_wheel(widget):
    """全域只綁一次滾輪，依滑鼠所在位置找最內層的 ScrollFrame 來捲。
    不在任何 ScrollFrame 裡（例如右側 log 的 Text）就不處理，維持原本行為。"""
    if _WHEEL_BOUND[0]:
        return
    _WHEEL_BOUND[0] = True

    def handler(e):
        try:
            w = widget.winfo_containing(e.x_root, e.y_root)
        except Exception:
            return
        while w is not None:
            for sf in _SCROLLERS:
                if w is sf:
                    num = getattr(e, 'num', None)
                    if num == 4:
                        step = -3
                    elif num == 5:
                        step = 3
                    else:
                        step = -3 if getattr(e, 'delta', 0) > 0 else 3
                    sf.scroll(step)
                    return
            w = getattr(w, 'master', None)

    for seq in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
        widget.bind_all(seq, handler, add='+')


class ScrollFrame(tk.Frame):
    """可以上下捲動的區塊。把子元件放進 .inner。

    內容寬度跟著外框寬度走，只有高度超出時才需要捲動。
    """

    def __init__(self, parent, bg, **kw):
        super().__init__(parent, bg=bg, **kw)
        self.canvas = tk.Canvas(self, bg=bg, highlightthickness=0, bd=0)
        self.vbar = tk.Scrollbar(self, orient=tk.VERTICAL, command=self.canvas.yview,
                                 width=14)
        self.canvas.configure(yscrollcommand=self._on_scroll_set)
        self.inner = tk.Frame(self.canvas, bg=bg)
        self._win = self.canvas.create_window(0, 0, window=self.inner, anchor='nw')
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self._bar_shown = False
        self.inner.bind('<Configure>', self._on_inner)
        self.canvas.bind('<Configure>', self._on_canvas)
        _SCROLLERS.append(self)
        _install_wheel(self)

    def _on_scroll_set(self, lo, hi):
        self.vbar.set(lo, hi)
        need = float(lo) > 0.0 or float(hi) < 1.0
        if need and not self._bar_shown:
            self.vbar.pack(side=tk.RIGHT, fill=tk.Y, before=self.canvas)
            self._bar_shown = True
        elif not need and self._bar_shown:
            self.vbar.pack_forget()
            self._bar_shown = False

    def _on_inner(self, _e):
        self.canvas.configure(scrollregion=self.canvas.bbox('all'))

    def _on_canvas(self, e):
        self.canvas.itemconfigure(self._win, width=e.width)

    def scroll(self, step):
        if self._bar_shown:
            self.canvas.yview_scroll(step, 'units')

    def see(self, widget):
        """捲到讓 widget 可見。"""
        try:
            self.update_idletasks()
            top = widget.winfo_rooty() - self.inner.winfo_rooty()
            total = max(1, self.inner.winfo_height())
            view_lo, view_hi = self.canvas.yview()
            h = widget.winfo_height()
            if top / total < view_lo or (top + h) / total > view_hi:
                self.canvas.yview_moveto(max(0.0, (top - 20) / total))
        except Exception:
            pass
