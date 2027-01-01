#!/usr/bin/env python3
"""
bug_page.py - GUI 的「回報問題」頁

填標題和描述按送出，GUI 會自動附上：當下各步驟狀態、手臂 / 夾爪 / leader 狀態、
bypass 與參數、最近 2000 行輸出、切到這一頁之前的畫面截圖。
先存在本機（config/bug_reports/），再上傳到 Google Drive。上傳失敗會留著之後補傳。
上傳方式：A. Apps Script（推薦，貼一段程式就好）　B. Google Cloud OAuth（進階）
也可以在任何一頁按 F12：先截圖，再跳到這一頁。
"""

import os as _os
import sys as _sys
_PKG_DIR = _os.path.dirname(_os.path.abspath(__file__))
if _PKG_DIR not in _sys.path:
    _sys.path.insert(0, _PKG_DIR)

import io
import os
import threading
import tkinter as tk
from tkinter import ttk

import bug_report
import gui_settings
from ui_scale import F, auto_wrap, ScrollFrame

BG = '#1e1e1e'
BG_PANEL = '#2b2b2b'
FG = '#e0e0e0'
FG_DIM = '#808080'
OK = '#4CAF50'
WARN = '#FFB300'
BAD = '#f44336'
INFO = '#42A5F5'

CATEGORIES = ('硬體連接', '零位 / leader', '手臂動作', '夾爪', '相機', '錄製 / 存檔',
              'GUI 畫面', '緊急停止 / 安全', '其他')
SEVERITIES = ('輕微', '影響操作', '危險（手臂異常動作）')


class BugPage:

    def __init__(self, parent, gui):
        self.parent = parent
        self.gui = gui
        self.drive = bug_report.Drive()           # 方式 B：Google Cloud OAuth
        self.script = bug_report.ScriptUploader() # 方式 A：Apps Script（推薦）
        self.screenshot = None
        self._busy = False
        self._link_stop = None
        self._msg = None            # 背景執行緒要顯示的訊息 (文字, 顏色)
        self._link_info = None
        self._refresh_list = True
        self._build()
        # 開 GUI 時補傳之前沒傳成功的
        self.root_after(3000, self.retry_pending_quiet)

    def root_after(self, ms, fn):
        self.parent.winfo_toplevel().after(ms, fn)

    # ==================================================================
    # 版面
    # ==================================================================

    def _build(self):
        pane = tk.PanedWindow(self.parent, orient=tk.HORIZONTAL, bg=BG, sashwidth=8, bd=0,
                              sashrelief=tk.FLAT, opaqueresize=False)
        pane.pack(fill=tk.BOTH, expand=True)
        lscroll = ScrollFrame(pane, bg=BG)
        right = tk.Frame(pane, bg=BG)
        pane.add(lscroll, minsize=380, stretch='always')
        pane.add(right, minsize=300, stretch='always')
        self._build_form(lscroll.inner)
        self._build_drive(right)
        self._build_list(right)

    def _row(self, parent, label):
        row = tk.Frame(parent, bg=BG)
        row.pack(fill=tk.X, pady=2)
        tk.Label(row, text=label, bg=BG, fg=FG, font=F(10), width=10,
                 anchor=tk.W).pack(side=tk.LEFT)
        return row

    def _build_form(self, f):
        box = ttk.LabelFrame(f, text='回報問題', padding=8)
        box.pack(fill=tk.X)
        auto_wrap(tk.Label(box, text='寫下看到什麼、正在做什麼。狀態、log、截圖會自動附上。',
                           bg=BG, fg=FG_DIM, font=F(10), anchor=tk.W,
                           justify=tk.LEFT)).pack(fill=tk.X, pady=(0, 6))

        self.title_var = tk.StringVar()
        row = self._row(box, '標題')
        tk.Entry(row, textvariable=self.title_var, font=F(11), bg='#141414', fg=FG,
                 insertbackground=FG).pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.reporter_var = tk.StringVar(value=os.environ.get('USER', ''))
        row = self._row(box, '回報人')
        tk.Entry(row, textvariable=self.reporter_var, font=F(11), bg='#141414', fg=FG,
                 insertbackground=FG, width=16).pack(side=tk.LEFT)

        self.cat_var = tk.StringVar(value=CATEGORIES[0])
        row = self._row(box, '類別')
        ttk.Combobox(row, textvariable=self.cat_var, values=CATEGORIES, state='readonly',
                     width=16, font=F(10)).pack(side=tk.LEFT)

        self.sev_var = tk.StringVar(value=SEVERITIES[0])
        row = self._row(box, '嚴重程度')
        for sv in SEVERITIES:
            tk.Radiobutton(row, text=sv, value=sv, variable=self.sev_var, bg=BG, fg=FG,
                           selectcolor='#3a3a3a', activebackground=BG, activeforeground=FG,
                           font=F(10), takefocus=0).pack(side=tk.LEFT, padx=(0, 8))

        self.where_var = tk.StringVar()
        row = self._row(box, '發生在')
        ttk.Combobox(row, textvariable=self.where_var, state='readonly', width=22, font=F(10),
                     values=[s.title for s in self.gui.steps] +
                            ['錄製頁', '相機頁', '設定頁', '其他']).pack(side=tk.LEFT)

        tk.Label(box, text='問題描述', bg=BG, fg=FG, font=F(10), anchor=tk.W).pack(
            fill=tk.X, pady=(6, 0))
        self.desc = tk.Text(box, height=6, font=F(11), bg='#141414', fg=FG,
                            insertbackground=FG, wrap=tk.WORD)
        self.desc.pack(fill=tk.X)
        tk.Label(box, text='怎麼發生的 / 重現步驟（可不填）', bg=BG, fg=FG, font=F(10),
                 anchor=tk.W).pack(fill=tk.X, pady=(6, 0))
        self.steps_txt = tk.Text(box, height=4, font=F(11), bg='#141414', fg=FG,
                                 insertbackground=FG, wrap=tk.WORD)
        self.steps_txt.pack(fill=tk.X)

        self.shot_var = tk.BooleanVar(value=True)
        self.shot_cb = tk.Checkbutton(box, text='附上畫面截圖（沒有截圖）', variable=self.shot_var,
                                      bg=BG, fg=FG, selectcolor='#3a3a3a', activebackground=BG,
                                      activeforeground=FG, font=F(10), anchor=tk.W, takefocus=0)
        self.shot_cb.pack(fill=tk.X, pady=(6, 0))

        row = tk.Frame(box, bg=BG)
        row.pack(fill=tk.X, pady=(8, 0))
        self.send_btn = tk.Button(row, text='送出回報', font=F(12, 'bold'), bg=OK, fg='white',
                                  width=12, takefocus=0, command=self.submit)
        self.send_btn.pack(side=tk.LEFT)
        tk.Button(row, text='清空', font=F(10), bg='#5a5a5a', fg=FG, takefocus=0,
                  command=self.clear).pack(side=tk.LEFT, padx=(8, 0))
        self.form_msg = auto_wrap(tk.Label(box, text='', bg=BG, fg=FG_DIM, font=F(10),
                                           anchor=tk.W, justify=tk.LEFT))
        self.form_msg.pack(fill=tk.X, pady=(6, 0))

    def _build_drive(self, f):
        box = ttk.LabelFrame(f, text='上傳到 Google Drive', padding=8)
        box.pack(fill=tk.X)
        self.drive_status = auto_wrap(tk.Label(box, text='', bg=BG, fg=FG, font=F(10, 'bold'),
                                               anchor=tk.W, justify=tk.LEFT))
        self.drive_status.pack(fill=tk.X)

        # ---- 方式 A：Apps Script ----
        a = tk.Frame(box, bg=BG)
        a.pack(fill=tk.X, pady=(6, 0))
        auto_wrap(tk.Label(
            a, text='設定方式（只要做一次）：\n'
                    '1. 按「複製 Apps Script 程式碼」\n'
                    '2. 打開 script.google.com →「新專案」→ 全部換成剛複製的內容 → 儲存\n'
                    '3. 「部署」→「新增部署作業」→ 類型「網頁應用程式」，'
                    '執行身分「我」、誰可以存取「任何人」→ 部署並授權\n'
                    '4. 把「網頁應用程式網址」貼到下面，按「儲存並測試」',
            bg=BG, fg=FG_DIM, font=F(9), anchor=tk.W, justify=tk.LEFT)).pack(fill=tk.X)
        row = tk.Frame(a, bg=BG)
        row.pack(fill=tk.X, pady=(4, 0))
        tk.Button(row, text='複製 Apps Script 程式碼', font=F(10, 'bold'), bg=INFO, fg='white',
                  takefocus=0, command=self.copy_script).pack(side=tk.LEFT)
        row = tk.Frame(a, bg=BG)
        row.pack(fill=tk.X, pady=(4, 0))
        tk.Label(row, text='網址', bg=BG, fg=FG, font=F(10), width=5,
                 anchor=tk.W).pack(side=tk.LEFT)
        self.url_var = tk.StringVar(value=self.script.config().get('url', ''))
        tk.Entry(row, textvariable=self.url_var, font=F(9, mono=True), bg='#141414', fg=FG,
                 insertbackground=FG).pack(side=tk.LEFT, fill=tk.X, expand=True)
        row = tk.Frame(a, bg=BG)
        row.pack(fill=tk.X, pady=(4, 0))
        self.test_btn = tk.Button(row, text='儲存並測試', font=F(10, 'bold'), bg=OK, fg='white',
                                  takefocus=0, command=self.save_script_url)
        self.test_btn.pack(side=tk.LEFT)
        tk.Button(row, text='清除網址', font=F(10), bg='#5a5a5a', fg=FG, takefocus=0,
                  command=self.clear_script_url).pack(side=tk.LEFT, padx=(8, 0))
        self.adv_btn = tk.Button(row, text='進階：改用 Google Cloud OAuth', font=F(9),
                                 bg='#3a3a3a', fg=FG_DIM, takefocus=0, command=self._toggle_adv)
        self.adv_btn.pack(side=tk.RIGHT)

        # ---- 方式 B：Google Cloud OAuth（預設收起來）----
        self.adv = tk.Frame(box, bg=BG)
        auto_wrap(tk.Label(self.adv, text='方式 B 需要在 Google Cloud 建立「電視和受限輸入裝置」'
                                          '用戶端，步驟見 DEPLOY.md。有設定方式 A 時優先用 A。',
                           bg=BG, fg=FG_DIM, font=F(9), anchor=tk.W,
                           justify=tk.LEFT)).pack(fill=tk.X, pady=(6, 0))
        self.id_var = tk.StringVar(value=self.drive.config().get('client_id', ''))
        self.secret_var = tk.StringVar(value=self.drive.config().get('client_secret', ''))
        for label, var, show in (('用戶端 ID', self.id_var, ''),
                                 ('用戶端密鑰', self.secret_var, '●')):
            row = tk.Frame(self.adv, bg=BG)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text=label, bg=BG, fg=FG, font=F(10), width=10,
                     anchor=tk.W).pack(side=tk.LEFT)
            tk.Entry(row, textvariable=var, show=show, font=F(9, mono=True), bg='#141414',
                     fg=FG, insertbackground=FG).pack(side=tk.LEFT, fill=tk.X, expand=True)
        row = tk.Frame(self.adv, bg=BG)
        row.pack(fill=tk.X, pady=(4, 0))
        tk.Button(row, text='儲存用戶端設定', font=F(10), bg='#5a5a5a', fg=FG,
                  takefocus=0, command=self.save_client).pack(side=tk.LEFT)
        self.link_btn = tk.Button(row, text='連結 Google Drive', font=F(10, 'bold'), bg=INFO,
                                  fg='white', takefocus=0, command=self.start_link)
        self.link_btn.pack(side=tk.LEFT, padx=(8, 0))
        self.unlink_btn = tk.Button(row, text='取消連結', font=F(10), bg='#5a5a5a', fg=FG,
                                    takefocus=0, command=self.unlink)
        self.unlink_btn.pack(side=tk.LEFT, padx=(8, 0))
        self.code_lbl = tk.Label(self.adv, text='', bg=BG, fg=WARN, font=F(16, 'bold'),
                                 anchor=tk.W, justify=tk.LEFT)
        self.code_lbl.pack(fill=tk.X, pady=(6, 0))
        self._adv_shown = False
        self._refresh_drive()

    def _toggle_adv(self):
        if self._adv_shown:
            self.adv.pack_forget()
        else:
            self.adv.pack(fill=tk.X)
        self._adv_shown = not self._adv_shown

    # ---- 方式 A ----

    def copy_script(self):
        code = self.script.script_code()
        path = os.path.join(bug_report.config_dir(), 'openarm_bug_upload.gs')
        try:
            with open(path, 'w') as fp:
                fp.write(code)
        except Exception:
            path = None
        try:
            root = self.parent.winfo_toplevel()
            root.clipboard_clear()
            root.clipboard_append(code)
            root.update_idletasks()
            msg = '✓ 已複製到剪貼簿，貼到 script.google.com 的新專案。'
        except Exception:
            msg = '剪貼簿無法使用。'
        if path:
            msg += f'\n（程式碼也存在 {path}，剪貼簿不能用時可以打開這個檔案複製）'
        self.form_msg.config(text=msg, fg=OK)

    def save_script_url(self):
        try:
            self.script.save_url(self.url_var.get())
        except ValueError as e:
            self.form_msg.config(text=f'✗ {e}', fg=BAD)
            return
        self.test_btn.config(state=tk.DISABLED, text='測試中…')
        self.form_msg.config(text='測試中…', fg=FG_DIM)

        def work():
            try:
                folder = self.script.test()
                self._msg = (f'✓ 連線成功，回報會上傳到：{folder}', OK)
                self._upload_after_link = True
            except Exception as e:
                self._msg = (f'✗ 測試失敗：{e}', BAD)
            self._test_done = True
        threading.Thread(target=work, daemon=True).start()

    def clear_script_url(self):
        self.script.clear()
        self.url_var.set('')
        self._msg = ('已清除 Apps Script 網址', FG_DIM)

    def _build_list(self, f):
        box = ttk.LabelFrame(f, text='回報紀錄（新的在上面）', padding=6)
        box.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        row = tk.Frame(box, bg=BG)
        row.pack(fill=tk.X)
        self.retry_btn = tk.Button(row, text='重新上傳未完成的', font=F(10), bg='#5a5a5a',
                                   fg=FG, takefocus=0, command=self.retry_pending)
        self.retry_btn.pack(side=tk.LEFT)
        tk.Label(row, text=f'本機位置：{bug_report.reports_dir()}', bg=BG, fg=FG_DIM,
                 font=F(9), anchor=tk.W).pack(side=tk.LEFT, padx=(8, 0))
        self.list_text = tk.Text(box, bg='#141414', fg='#c8c8c8', font=F(9, mono=True),
                                 wrap=tk.NONE, relief=tk.FLAT, height=8)
        self.list_text.pack(fill=tk.BOTH, expand=True, pady=(4, 0))
        self.list_text.tag_configure('ok', foreground=OK)
        self.list_text.tag_configure('bad', foreground=BAD)
        self.list_text.tag_configure('wait', foreground=WARN)
        self.list_text.config(state=tk.DISABLED)

    # ==================================================================
    # 截圖
    # ==================================================================

    def capture_screenshot(self):
        """在切到這一頁之前呼叫（GUI 的分頁切換 / F12）。抓不到就算了。"""
        self.screenshot = None
        try:
            from PIL import ImageGrab
            root = self.parent.winfo_toplevel()
            x, y = root.winfo_rootx(), root.winfo_rooty()
            w, h = root.winfo_width(), root.winfo_height()
            img = ImageGrab.grab(bbox=(x, y, x + w, y + h))
            buf = io.BytesIO()
            img.save(buf, format='PNG')
            self.screenshot = buf.getvalue()
        except Exception as e:
            self._shot_err = str(e)
        self.shot_cb.config(text='附上畫面截圖（已抓到切換前的畫面）' if self.screenshot
                            else '附上畫面截圖（這台電腦抓不到截圖）')
        self.shot_var.set(bool(self.screenshot))

    # ==================================================================
    # 送出
    # ==================================================================

    def _collect_state(self):
        g = self.gui
        snap = g._snap()
        steps = [{'key': s.key, 'title': s.title, 'state': s.state, 'message': s.message}
                 for s in g.steps]
        arm, grip, ld = snap['arm'], snap['gripper'], snap['leader']
        bad_joints = {f'{k[0]}{k[1]}': {'status': v.get('status'),
                                        'temp_mos': v.get('temp_mos'),
                                        'temp_rotor': v.get('temp_rotor')}
                      for k, v in (arm.get('joints') or {}).items()
                      if v.get('status') not in (1, None) or not v.get('driving')}
        summary = {
            'estop': snap.get('estop'),
            'leader': {'online': ld.get('online'), 'motors': f"{ld.get('motor_count')}/{ld.get('expected')}",
                       'zero_ok': ld.get('zero_ok')},
            'arm': {'online': arm.get('online'), 'state': arm.get('state'),
                    'count': f"{arm.get('count')}/{arm.get('expected')}",
                    'all_driving': arm.get('all_driving'), 'max_temp': arm.get('max_temp'),
                    'loop': arm.get('loop'), 'tx_drop': arm.get('tx_drop'),
                    'problem_joints': bad_joints},
            'gripper': {'online': grip.get('online'), 'ready': grip.get('ready'),
                        'sides': grip.get('sides')},
            'nodes': g.supervisor.status(),
            'recording': bool(g.record_page and g.record_page.is_recording),
            'cameras': {k: g.camera_hub.status(k) for k in g.camera_hub.KEYS}
            if g.camera_hub.opened else '未開啟',
        }
        return {'version': gui_settings.VERSION, 'demo': g.demo, 'steps': steps,
                'summary': summary, 'settings': g.settings,
                'bypass': gui_settings.bypass_items(g.settings),
                'param_diff': gui_settings.diff_from_defaults(g.settings)}

    def submit(self):
        if self._busy:
            return
        title = self.title_var.get().strip()
        desc = self.desc.get('1.0', tk.END).strip()
        if not title or not desc:
            self.form_msg.config(text='✗ 標題和問題描述要填', fg=BAD)
            return
        form = {'title': title, 'reporter': self.reporter_var.get().strip(),
                'category': self.cat_var.get(), 'severity': self.sev_var.get(),
                'where': self.where_var.get() or '—', 'description': desc,
                'steps': self.steps_txt.get('1.0', tk.END).strip()}
        try:
            state = self._collect_state()
            folder = bug_report.save_report(
                form, state, list(self.gui.log_history),
                self.screenshot if self.shot_var.get() else None)
        except Exception as e:
            self.form_msg.config(text=f'✗ 存檔失敗：{e}', fg=BAD)
            return
        self.gui.log(f'已存問題回報：{folder}')
        self.clear(keep_reporter=True)
        self._refresh_list = True
        if bug_report.get_uploader() is not None:
            self.form_msg.config(text='✓ 已存到本機，上傳中…', fg=OK)
            self._upload_bg([folder])
        else:
            self.form_msg.config(text='✓ 已存到本機。還沒設定 Google Drive 上傳，設定後會補傳。',
                                 fg=WARN)

    def clear(self, keep_reporter=True):
        self.title_var.set('')
        self.desc.delete('1.0', tk.END)
        self.steps_txt.delete('1.0', tk.END)
        self.where_var.set('')
        self.sev_var.set(SEVERITIES[0])
        if not keep_reporter:
            self.reporter_var.set('')

    # ==================================================================
    # 上傳 / 連結
    # ==================================================================

    def _upload_bg(self, folders):
        if self._busy:
            return
        self._busy = True

        uploader = bug_report.get_uploader()
        if uploader is None:
            self._busy = False
            return

        def work():
            ok = bad = 0
            last_err = None
            for folder in folders:
                rec = uploader.upload_report(folder)
                if rec.get('ok'):
                    ok += 1
                else:
                    bad += 1
                    last_err = rec.get('error')
                    if any(k in (last_err or '') for k in ('連不上網路', '授權', '密碼', '拒絕', '登入頁')):
                        break     # 沒網路或授權失效，後面的也不用試了
            if bad:
                self._msg = (f'上傳：成功 {ok}、失敗 {bad}。{last_err}', BAD)
            elif ok:
                self._msg = (f'✓ 已上傳 {ok} 筆到 Google Drive', OK)
            self._busy = False
            self._refresh_list = True
        threading.Thread(target=work, daemon=True).start()

    def retry_pending(self):
        pend = bug_report.pending_reports()
        if not pend:
            self.form_msg.config(text='沒有未上傳的回報', fg=FG_DIM)
            return
        if bug_report.get_uploader() is None:
            self.form_msg.config(text='✗ 還沒設定 Google Drive 上傳', fg=BAD)
            return
        self.form_msg.config(text=f'重新上傳 {len(pend)} 筆…', fg=FG_DIM)
        self._upload_bg(pend)

    def retry_pending_quiet(self):
        if bug_report.get_uploader() is not None and bug_report.pending_reports():
            self._upload_bg(bug_report.pending_reports())

    def save_client(self):
        try:
            self.drive.save_config(self.id_var.get(), self.secret_var.get())
        except Exception as e:
            self._msg = (f'✗ {e}', BAD)
            return
        self._msg = ('✓ 用戶端設定已存。接著按「連結 Google Drive」。', OK)
        self._refresh_drive()

    def start_link(self):
        if self.drive.status() == 'not_configured':
            self._msg = ('✗ 先填用戶端 ID / 密鑰並儲存', BAD)
            return
        if self._link_stop is not None:
            return
        self._link_stop = threading.Event()
        self.link_btn.config(state=tk.DISABLED, text='等待授權中…')

        def work():
            try:
                dev = self.drive.start_link()
                self._link_info = (dev.get('verification_url') or dev.get('verification_uri'),
                                   dev.get('user_code'))
                self.drive.wait_link(dev, self._link_stop)
                self._msg = ('✓ 已連結 Google Drive', OK)
                self._upload_after_link = True
            except Exception as e:
                self._msg = (f'✗ {e}', BAD)
            self._link_info = None
            self._link_stop = None
        threading.Thread(target=work, daemon=True).start()

    def unlink(self):
        if self._link_stop is not None:
            self._link_stop.set()
        self.drive.unlink()
        self._msg = ('已取消連結（本機的回報不會刪除）', FG_DIM)
        self._refresh_drive()

    # ==================================================================
    # 每幀（只在這頁顯示時）
    # ==================================================================

    def update(self):
        if getattr(self, '_test_done', False):
            self._test_done = False
            self.test_btn.config(state=tk.NORMAL, text='儲存並測試')
        if self._msg:
            text, color = self._msg
            self._msg = None
            self.form_msg.config(text=text, fg=color)
            self._refresh_drive()
        if getattr(self, '_upload_after_link', False):
            self._upload_after_link = False
            self.retry_pending_quiet()
        if self._link_info:
            url, code = self._link_info
            self.code_lbl.config(text=f'用手機或電腦打開 {url}\n輸入代碼：{code}')
        elif self.code_lbl.cget('text'):
            self.code_lbl.config(text='')
            self.link_btn.config(state=tk.NORMAL)
            self._refresh_drive()
        if self._refresh_list:
            self._refresh_list = False
            self._render_list()

    def _refresh_drive(self):
        up = bug_report.get_uploader()
        if isinstance(up, bug_report.ScriptUploader):
            url = up.folder_url()
            self.drive_status.config(
                text='✓ 已設定（Apps Script），回報會上傳到「' + bug_report.DEFAULT_FOLDER + '」'
                     + (f'\n{url}' if url else '\n（還沒測試成功過，按「儲存並測試」）'),
                fg=OK if url else WARN)
        elif isinstance(up, bug_report.Drive):
            url = self.drive.folder_url()
            self.drive_status.config(
                text='✓ 已連結（Google Cloud OAuth），回報會上傳到「' +
                     (self.drive.config().get('folder_name') or bug_report.DEFAULT_FOLDER) +
                     '」' + (f'\n{url}' if url else ''), fg=OK)
        else:
            self.drive_status.config(text='尚未設定：回報只會存在本機', fg=WARN)
        st = self.drive.status()
        if self._link_stop is None:
            self.link_btn.config(state=tk.NORMAL,
                                 text='重新連結' if st == 'linked' else '連結 Google Drive')
        self.unlink_btn.config(state=tk.NORMAL if st == 'linked' else tk.DISABLED)

    def _render_list(self):
        t = self.list_text
        t.config(state=tk.NORMAL)
        t.delete('1.0', tk.END)
        items = bug_report.list_reports()[:50]
        if not items:
            t.insert(tk.END, '還沒有回報')
        for path, rec in items:
            name = os.path.basename(path)
            if rec and rec.get('ok'):
                t.insert(tk.END, f'✓ 已上傳  {name}\n', 'ok')
            elif rec:
                t.insert(tk.END, f'✗ 失敗    {name}　{rec.get("error", "")}\n', 'bad')
            else:
                t.insert(tk.END, f'… 待上傳  {name}\n', 'wait')
        t.config(state=tk.DISABLED)
