#!/usr/bin/env python3
"""
bug_report.py - 問題回報：存到本機，並上傳到 Google Drive

每一筆回報會先存在 ros2_ws/config/bug_reports/<時間>_<主機>/：
    report.md      你填的內容 + 自動收集的狀態（人看的）
    state.json     同樣的資料（程式看的）
    gui_log.txt    GUI 與各節點的輸出（最近 2000 行）
    screenshot.png 切到回報頁之前的畫面（抓得到才有）
再打包成同名的 .zip。上傳成功後在資料夾裡留 upload.json 記錄。
沒網路或還沒連結 Google Drive 時先留在本機，之後按「重新上傳」或下次開 GUI 會自動補傳。

Google Drive 連結（一次性設定，見 DEPLOY.md「問題回報上傳」）：
    1. 在 Google Cloud 建立 OAuth 用戶端，類型選「電視和受限輸入裝置」
    2. 把用戶端 ID / 密鑰填進 GUI 回報頁（存到 config/google_drive.json）
    3. 按「連結 Google Drive」，用手機打開畫面上的網址、輸入代碼、同意
權限只要 drive.file：程式只能看到自己建立的檔案，碰不到雲端硬碟裡的其他東西。
程式會在你的雲端硬碟建立「OpenArm 問題回報」資料夾，之後都上傳到那裡。

憑證檔（google_drive.json、.google_drive_token.json）不要 commit，已列在 .gitignore。
"""

import datetime
import json
import os
import platform
import re
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
import zipfile

SCOPE = 'https://www.googleapis.com/auth/drive.file'
DEVICE_URL = 'https://oauth2.googleapis.com/device/code'
TOKEN_URL = 'https://oauth2.googleapis.com/token'
FILES_URL = 'https://www.googleapis.com/drive/v3/files'
UPLOAD_URL = 'https://www.googleapis.com/upload/drive/v3/files?uploadType=multipart'
DEFAULT_FOLDER = 'OpenArm 問題回報'
HTTP_TIMEOUT = 30


def config_dir():
    try:
        from identify_hardware import config_dir as _cd
        return _cd()
    except Exception:
        return os.environ.get('OPENARM_CONFIG_DIR') or \
            os.path.dirname(os.path.abspath(__file__))


def reports_dir():
    return os.path.join(config_dir(), 'bug_reports')


def is_wsl():
    try:
        with open('/proc/version') as f:
            return 'microsoft' in f.read().lower()
    except Exception:
        return False


def platform_info():
    info = {
        'host': socket.gethostname(),
        'platform': platform.platform(),
        'python': platform.python_version(),
        'wsl': is_wsl(),
        'in_container': os.path.exists('/.dockerenv'),
    }
    try:
        with open('/proc/device-tree/model') as f:
            info['board'] = f.read().strip('\x00\n ')
    except Exception:
        pass
    return info


# ==========================================
# 本機存檔
# ==========================================

def _slug(text, n=30):
    text = re.sub(r'[^\w\u4e00-\u9fff-]+', '_', text or '').strip('_')
    return text[:n] or 'report'


def save_report(form, state, log_lines, screenshot_png=None):
    """存一筆回報，回傳資料夾路徑。form / state 是 dict。"""
    now = datetime.datetime.now()
    host = socket.gethostname().split('.')[0]
    name = f"{now:%Y%m%d_%H%M%S}_{host}_{_slug(form.get('title'))}"
    folder = os.path.join(reports_dir(), name)
    os.makedirs(folder, exist_ok=True)

    state = dict(state)
    state['platform'] = platform_info()
    state['time'] = now.isoformat(timespec='seconds')
    payload = {'form': form, 'state': state}
    with open(os.path.join(folder, 'state.json'), 'w') as f:
        json.dump(payload, f, indent=2, ensure_ascii=False, default=str)
    with open(os.path.join(folder, 'gui_log.txt'), 'w') as f:
        f.write('\n'.join(log_lines))
    if screenshot_png:
        with open(os.path.join(folder, 'screenshot.png'), 'wb') as f:
            f.write(screenshot_png)
    with open(os.path.join(folder, 'report.md'), 'w') as f:
        f.write(render_markdown(form, state, log_lines))

    with zipfile.ZipFile(folder + '.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for fn in sorted(os.listdir(folder)):
            z.write(os.path.join(folder, fn), arcname=f'{name}/{fn}')
    return folder


def render_markdown(form, state, log_lines):
    p = state.get('platform', {})
    out = [f"# {form.get('title') or '(沒有標題)'}", '',
           f"- 時間：{state.get('time')}",
           f"- 回報人：{form.get('reporter') or '—'}",
           f"- 類別：{form.get('category')}　嚴重程度：{form.get('severity')}",
           f"- 發生在：{form.get('where')}",
           f"- 版本：{state.get('version')}",
           f"- 主機：{p.get('host')}　{p.get('board') or p.get('platform')}"
           + ('　**WSL2**' if p.get('wsl') else '')
           + ('　(容器內)' if p.get('in_container') else ''),
           '', '## 問題描述', '', form.get('description') or '—', '']
    if form.get('steps'):
        out += ['## 怎麼發生的 / 重現步驟', '', form['steps'], '']
    out += ['## 當下狀態', '']
    for st in state.get('steps', []):
        out.append(f"- {st['title']}：{st['state']}　{st.get('message', '')}".rstrip())
    s = state.get('summary', {})
    if s:
        out += ['', '```', json.dumps(s, indent=2, ensure_ascii=False, default=str), '```']
    bp = state.get('bypass') or []
    out += ['', f"- bypass：{'、'.join(bp) if bp else '無'}",
            f"- 參數變更：{'、'.join(state.get('param_diff') or []) or '無'}", '']
    out += ['## 最近的輸出（最後 80 行，完整的在 gui_log.txt）', '', '```']
    out += list(log_lines[-80:])
    out += ['```', '']
    return '\n'.join(out)


def list_reports():
    """回傳 [(資料夾, 上傳紀錄或 None)]，新的在前。"""
    root = reports_dir()
    if not os.path.isdir(root):
        return []
    out = []
    for name in sorted(os.listdir(root), reverse=True):
        path = os.path.join(root, name)
        if not os.path.isdir(path):
            continue
        rec = None
        up = os.path.join(path, 'upload.json')
        if os.path.exists(up):
            try:
                with open(up) as f:
                    rec = json.load(f)
            except Exception:
                rec = None
        out.append((path, rec))
    return out


def pending_reports():
    return [p for p, rec in list_reports() if not (rec and rec.get('ok'))]


# ==========================================
# Google Drive
# ==========================================

class DriveError(Exception):
    pass


def _post_form(url, fields):
    data = urllib.parse.urlencode(fields).encode()
    req = urllib.request.Request(url, data=data, method='POST',
                                 headers={'Content-Type': 'application/x-www-form-urlencoded'})
    return _send(req)


def _send(req):
    try:
        with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as r:
            body = r.read()
            return r.status, json.loads(body or b'{}')
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read() or b'{}')
        except Exception:
            return e.code, {'error': str(e)}
    except urllib.error.URLError as e:
        raise DriveError(f'連不上網路：{e.reason}')
    except (TimeoutError, socket.timeout):
        raise DriveError('連線逾時')


class Drive:
    def __init__(self):
        self.cfg_path = os.path.join(config_dir(), 'google_drive.json')
        self.tok_path = os.path.join(config_dir(), '.google_drive_token.json')
        self._access = None
        self._access_exp = 0.0
        self._lock = threading.Lock()

    # ---- 設定 ----

    def config(self):
        try:
            with open(self.cfg_path) as f:
                return json.load(f)
        except Exception:
            return {}

    def save_config(self, client_id, client_secret, folder_name=None):
        client_id, client_secret = client_id.strip(), client_secret.strip()
        if not client_id.endswith('.apps.googleusercontent.com'):
            raise ValueError('用戶端 ID 應該以 .apps.googleusercontent.com 結尾')
        if not client_secret:
            raise ValueError('用戶端密鑰是空的')
        old = self.config()
        data = {'client_id': client_id, 'client_secret': client_secret,
                'folder_name': folder_name or old.get('folder_name') or DEFAULT_FOLDER,
                '_note': '不要 commit 這個檔案'}
        os.makedirs(os.path.dirname(self.cfg_path), exist_ok=True)
        with open(self.cfg_path, 'w') as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
        _chmod600(self.cfg_path)
        if old.get('client_id') != client_id and os.path.exists(self.tok_path):
            os.remove(self.tok_path)      # 換了用戶端，舊授權不能用

    def token(self):
        try:
            with open(self.tok_path) as f:
                return json.load(f)
        except Exception:
            return {}

    def _save_token(self, data):
        with open(self.tok_path, 'w') as f:
            json.dump(data, f, indent=2)
        _chmod600(self.tok_path)

    def status(self):
        """not_configured / not_linked / linked"""
        c = self.config()
        if not (c.get('client_id') and c.get('client_secret')):
            return 'not_configured'
        if not self.token().get('refresh_token'):
            return 'not_linked'
        return 'linked'

    def unlink(self):
        if os.path.exists(self.tok_path):
            os.remove(self.tok_path)
        self._access = None

    def folder_url(self):
        fid = self.token().get('folder_id')
        return f'https://drive.google.com/drive/folders/{fid}' if fid else None

    # ---- 裝置授權（手機輸入代碼）----

    def start_link(self):
        c = self.config()
        code, r = _post_form(DEVICE_URL, {'client_id': c['client_id'], 'scope': SCOPE})
        if code != 200:
            raise DriveError(_explain(r, '取得授權代碼失敗'))
        return r   # device_code, user_code, verification_url, expires_in, interval

    def wait_link(self, dev, stop_event=None):
        """輪詢直到使用者同意。成功回 True；使用者拒絕或逾時丟 DriveError。"""
        c = self.config()
        interval = int(dev.get('interval', 5))
        deadline = time.monotonic() + int(dev.get('expires_in', 1800))
        while time.monotonic() < deadline:
            if stop_event is not None and stop_event.wait(interval):
                raise DriveError('已取消')
            if stop_event is None:
                time.sleep(interval)
            code, r = _post_form(TOKEN_URL, {
                'client_id': c['client_id'], 'client_secret': c['client_secret'],
                'device_code': dev['device_code'],
                'grant_type': 'urn:ietf:params:oauth:grant-type:device_code'})
            if code == 200 and r.get('refresh_token'):
                self._save_token({'refresh_token': r['refresh_token'],
                                  'linked_at': datetime.datetime.now().isoformat(timespec='seconds')})
                self._access = r.get('access_token')
                self._access_exp = time.monotonic() + int(r.get('expires_in', 3600)) - 60
                return True
            err = r.get('error')
            if err == 'authorization_pending':
                continue
            if err == 'slow_down':
                interval += 5
                continue
            raise DriveError(_explain(r, '授權失敗'))
        raise DriveError('代碼已過期，請重新連結')

    # ---- 上傳 ----

    def _access_token(self):
        with self._lock:
            if self._access and time.monotonic() < self._access_exp:
                return self._access
            c, t = self.config(), self.token()
            if not t.get('refresh_token'):
                raise DriveError('還沒連結 Google Drive')
            code, r = _post_form(TOKEN_URL, {
                'client_id': c['client_id'], 'client_secret': c['client_secret'],
                'refresh_token': t['refresh_token'], 'grant_type': 'refresh_token'})
            if code != 200:
                if r.get('error') == 'invalid_grant':
                    raise DriveError('授權已失效，請重新連結 Google Drive。'
                                     '（OAuth 同意畫面還在「測試中」時，授權每 7 天會過期，'
                                     '改成「正式版」就不會）')
                raise DriveError(_explain(r, '更新授權失敗'))
            self._access = r['access_token']
            self._access_exp = time.monotonic() + int(r.get('expires_in', 3600)) - 60
            return self._access

    def _api(self, method, url, body=None, headers=None):
        h = {'Authorization': f'Bearer {self._access_token()}'}
        h.update(headers or {})
        req = urllib.request.Request(url, data=body, method=method, headers=h)
        return _send(req)

    def _folder(self):
        t = self.token()
        fid = t.get('folder_id')
        if fid:
            code, r = self._api('GET', f'{FILES_URL}/{fid}?fields=id,trashed')
            if code == 200 and not r.get('trashed'):
                return fid
        name = self.config().get('folder_name') or DEFAULT_FOLDER
        meta = json.dumps({'name': name,
                           'mimeType': 'application/vnd.google-apps.folder'}).encode()
        code, r = self._api('POST', f'{FILES_URL}?fields=id', meta,
                            {'Content-Type': 'application/json; charset=UTF-8'})
        if code != 200:
            raise DriveError(_explain(r, '建立資料夾失敗'))
        t['folder_id'] = r['id']
        self._save_token(t)
        return r['id']

    def upload_file(self, path, name=None, mime='application/octet-stream', parent=None):
        name = name or os.path.basename(path)
        parent = parent or self._folder()
        boundary = '==openarm' + uuid.uuid4().hex
        meta = json.dumps({'name': name, 'parents': [parent]}).encode()
        with open(path, 'rb') as f:
            data = f.read()
        body = b''.join([
            f'--{boundary}\r\nContent-Type: application/json; charset=UTF-8\r\n\r\n'.encode(),
            meta, b'\r\n',
            f'--{boundary}\r\nContent-Type: {mime}\r\n\r\n'.encode(),
            data, b'\r\n',
            f'--{boundary}--\r\n'.encode()])
        code, r = self._api('POST', UPLOAD_URL + '&fields=id,webViewLink', body,
                            {'Content-Type': f'multipart/related; boundary={boundary}'})
        if code != 200:
            raise DriveError(_explain(r, f'上傳 {name} 失敗'))
        return r

    def upload_report(self, folder):
        """上傳 report.md 和 .zip，在資料夾裡寫 upload.json。"""
        name = os.path.basename(folder)
        rec = {'ok': False, 'time': datetime.datetime.now().isoformat(timespec='seconds')}
        try:
            md = self.upload_file(os.path.join(folder, 'report.md'), f'{name}.md',
                                  'text/markdown')
            zp = self.upload_file(folder + '.zip', f'{name}.zip', 'application/zip')
            rec.update(ok=True, md=md.get('webViewLink'), zip=zp.get('webViewLink'))
        except DriveError as e:
            rec['error'] = str(e)
        with open(os.path.join(folder, 'upload.json'), 'w') as f:
            json.dump(rec, f, indent=2, ensure_ascii=False)
        return rec


def _explain(r, prefix):
    err = r.get('error')
    if isinstance(err, dict):
        msg = err.get('message') or json.dumps(err, ensure_ascii=False)
    else:
        msg = f"{err or ''} {r.get('error_description', '')}".strip()
    hints = {
        'invalid_client': '用戶端 ID / 密鑰錯誤，或用戶端類型不是「電視和受限輸入裝置」',
        'access_denied': '在手機上按了拒絕',
        'org_internal': '這個 OAuth 應用程式只限組織內帳號使用',
        'admin_policy_enforced': '學校或公司的 Google 管理員禁止這個權限',
    }
    if isinstance(err, str) and err in hints:
        msg += f'（{hints[err]}）'
    return f'{prefix}：{msg or r}'


def _chmod600(path):
    try:
        os.chmod(path, 0o600)
    except Exception:
        pass
