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

上傳到 Google Drive 有兩種方式（見 DEPLOY.md「問題回報上傳」）：

  A. Apps Script（推薦）：在 script.google.com 貼一段程式、部署成網頁應用程式，
     把網址貼進 GUI。不用開 Google Cloud 專案，也不會每 7 天過期。
     設定存在 config/bug_upload.json。
  B. Google Cloud OAuth：建立「電視和受限輸入裝置」用戶端，用手機輸入代碼授權。
     設定存在 config/google_drive.json、.google_drive_token.json。
兩種都設定時用 A。兩種都會把檔案放進雲端硬碟的「OpenArm 問題回報」資料夾。
設定檔不要 commit，已列在 .gitignore。
"""

import datetime
import json
import os
import platform
import re
import secrets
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
        return _upload_report(self, folder)


# ==========================================
# 方式 A：Apps Script 網頁應用程式
# ==========================================

APPS_SCRIPT = r"""// OpenArm 問題回報上傳
// 貼到 script.google.com 的新專案，取代原本的內容，然後：
//   部署 → 新增部署作業 → 類型選「網頁應用程式」
//   執行身分：我　　誰可以存取：任何人
// 按「部署」並授權，把「網頁應用程式網址」貼回 OpenArm GUI 的回報頁。
//
// SECRET 是 GUI 產生的密碼。沒有這組密碼的人，就算拿到網址也傳不進來。

const SECRET = '__SECRET__';
const FOLDER_NAME = '__FOLDER__';

function doPost(e) {
  try {
    const req = JSON.parse(e.postData.contents);
    if (req.secret !== SECRET) return reply({ok: false, error: '密碼錯誤'});
    const folder = getFolder();
    if (req.action === 'ping') return reply({ok: true, folder: folder.getUrl()});
    const blob = Utilities.newBlob(Utilities.base64Decode(req.data),
                                   req.mime || 'application/octet-stream', req.name);
    const file = folder.createFile(blob);
    return reply({ok: true, url: file.getUrl(), folder: folder.getUrl()});
  } catch (err) {
    return reply({ok: false, error: String(err)});
  }
}

function doGet() {
  return reply({ok: true, app: 'openarm-bug-upload'});
}

function getFolder() {
  const lock = LockService.getScriptLock();
  lock.waitLock(20000);
  try {
    const props = PropertiesService.getScriptProperties();
    const id = props.getProperty('FOLDER_ID');
    if (id) {
      try {
        const f = DriveApp.getFolderById(id);
        if (!f.isTrashed()) return f;
      } catch (err) {}
    }
    const f = DriveApp.createFolder(FOLDER_NAME);
    props.setProperty('FOLDER_ID', f.getId());
    return f;
  } finally {
    lock.releaseLock();
  }
}

function reply(obj) {
  return ContentService.createTextOutput(JSON.stringify(obj))
      .setMimeType(ContentService.MimeType.JSON);
}
"""

SCRIPT_URL_RE = re.compile(r'^https://script\.google\.com/(?:a/macros/[^/]+|macros)/s/[\w-]+/exec$')


class ScriptUploader:
    """方式 A。GUI 把檔案用 base64 包在 JSON 裡 POST 給 Apps Script，
    Apps Script 用你的帳號把檔案存進雲端硬碟。"""

    def __init__(self):
        self.path = os.path.join(config_dir(), 'bug_upload.json')

    def config(self):
        try:
            with open(self.path) as f:
                return json.load(f)
        except Exception:
            return {}

    def _write(self, data):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        with open(self.path, 'w') as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
        _chmod600(self.path)

    def secret(self):
        """這台電腦用的密碼，第一次呼叫時產生並存起來。"""
        c = self.config()
        if not c.get('secret'):
            c['secret'] = secrets.token_urlsafe(16)
            c['_note'] = '不要 commit 這個檔案'
            self._write(c)
        return c['secret']

    def script_code(self, folder_name=DEFAULT_FOLDER):
        return (APPS_SCRIPT.replace('__SECRET__', self.secret())
                .replace('__FOLDER__', folder_name))

    def save_url(self, url):
        url = url.strip()
        if url.endswith('/dev'):
            raise ValueError('這是測試用網址（結尾 /dev），請用部署後的網址（結尾 /exec）')
        if not SCRIPT_URL_RE.match(url):
            raise ValueError('網址格式不對，應該像 https://script.google.com/macros/s/……/exec')
        c = self.config()
        c['url'] = url
        c.pop('folder_url', None)
        self._write(c)

    def status(self):
        c = self.config()
        return 'configured' if c.get('url') and c.get('secret') else 'not_configured'

    def folder_url(self):
        return self.config().get('folder_url')

    def clear(self):
        c = self.config()
        c.pop('url', None)
        c.pop('folder_url', None)
        self._write(c)

    def _call(self, payload):
        c = self.config()
        if not c.get('url'):
            raise DriveError('還沒設定 Apps Script 網址')
        body = json.dumps(dict(payload, secret=c.get('secret'))).encode()
        # Apps Script 會先回 302 轉到 script.googleusercontent.com，urllib 會自動跟過去取結果
        req = urllib.request.Request(c['url'], data=body, method='POST',
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT * 2) as r:
                raw = r.read()
        except urllib.error.HTTPError as e:
            if e.code in (401, 403):
                raise DriveError('Google 拒絕存取：部署時「誰可以存取」要選「任何人」')
            if e.code == 404:
                raise DriveError('找不到這個網址：確認是部署後的網址，而且部署沒有被刪除')
            raise DriveError(f'Apps Script 回應 HTTP {e.code}')
        except urllib.error.URLError as e:
            raise DriveError(f'連不上網路：{e.reason}')
        except (TimeoutError, socket.timeout):
            raise DriveError('連線逾時')
        try:
            r = json.loads(raw)
        except Exception:
            text = raw[:200].decode('utf-8', 'replace')
            if '<html' in text.lower():
                raise DriveError('網址回傳的是登入頁，不是結果：部署時「執行身分」選「我」、'
                                 '「誰可以存取」選「任何人」')
            raise DriveError(f'看不懂 Apps Script 的回應：{text}')
        if not r.get('ok'):
            err = r.get('error') or r
            if err == '密碼錯誤':
                err = ('密碼錯誤：Apps Script 裡的 SECRET 跟這台電腦的不同。'
                       '重新按「複製 Apps Script 程式碼」貼上，再部署一次')
            raise DriveError(str(err))
        if r.get('folder'):
            c = self.config()
            if c.get('folder_url') != r['folder']:
                c['folder_url'] = r['folder']
                self._write(c)
        return r

    def test(self):
        """確認網址、密碼都正確，回傳資料夾網址。不會建立檔案。"""
        return self._call({'action': 'ping'}).get('folder')

    def upload_file(self, path, name=None, mime='application/octet-stream'):
        import base64
        with open(path, 'rb') as f:
            data = base64.b64encode(f.read()).decode()
        r = self._call({'name': name or os.path.basename(path), 'mime': mime, 'data': data})
        return {'webViewLink': r.get('url')}

    def upload_report(self, folder):
        return _upload_report(self, folder)


def get_uploader():
    """回傳目前要用的上傳方式；都沒設定回 None。Apps Script 優先。"""
    s = ScriptUploader()
    if s.status() == 'configured':
        return s
    d = Drive()
    if d.status() == 'linked':
        return d
    return None


def _upload_report(uploader, folder):
    """上傳 report.md 和 .zip，在資料夾裡寫 upload.json。"""
    name = os.path.basename(folder)
    rec = {'ok': False, 'time': datetime.datetime.now().isoformat(timespec='seconds'),
           'via': type(uploader).__name__}
    try:
        md = uploader.upload_file(os.path.join(folder, 'report.md'), f'{name}.md',
                                  'text/markdown')
        zp = uploader.upload_file(folder + '.zip', f'{name}.zip', 'application/zip')
        rec.update(ok=True, md=md.get('webViewLink'), zip=zp.get('webViewLink'))
    except DriveError as e:
        rec['error'] = str(e)
    except Exception as e:
        rec['error'] = f'{type(e).__name__}: {e}'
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
