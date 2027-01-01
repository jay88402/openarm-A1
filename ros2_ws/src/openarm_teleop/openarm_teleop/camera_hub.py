#!/usr/bin/env python3
"""
camera_hub.py - 相機共用管理（相機頁、錄製頁都從這裡拿畫面）

同一支相機只開一次，相機頁和錄製頁看到的是同一份畫面。
畫面處理順序跟原版 collect_gui.py 與部署端 arm_io.py 一致：

    擷取（MJPG）→ BGR 轉 RGB → 翻轉 / 旋轉 → 等比縮到 640x480，上下或左右補黑邊

v2/v3 的錄製頁少了其中幾步（沒設 MJPG、BUFFERSIZE=1、沒轉向、沒縮放），
側面相機的 1080p 要不到就會退回相機的「中央裁切」模式，畫面因此被裁掉。

翻轉設定存在 gui_settings（每台電腦一份）。預設側面相機轉 180°，
跟原版收資料程式和部署端 arm_io.py 相同。
"""

import threading
import time

import numpy as np

ORIENT_CHOICES = ('none', 'rot180', 'hflip', 'vflip')
STALE_S = 1.0        # 超過這麼久沒有新畫面就當作沒有畫面（線鬆了、相機當掉）
ORIENT_LABELS = {'none': '不翻轉', 'rot180': '旋轉 180°',
                 'hflip': '左右鏡像', 'vflip': '上下翻轉'}
CAMERA_LABELS = {'left_gripper': '左夾爪相機', 'right_gripper': '右夾爪相機',
                 'side': '側面相機'}


def orient(img, mode):
    if mode == 'rot180':
        return img[::-1, ::-1]
    if mode == 'hflip':
        return img[:, ::-1]
    if mode == 'vflip':
        return img[::-1]
    return img


def _resize(img, w, h):
    try:
        import cv2
        return cv2.resize(np.ascontiguousarray(img), (w, h), interpolation=cv2.INTER_AREA)
    except ImportError:
        ys = (np.arange(h) * img.shape[0] / h).astype(int)
        xs = (np.arange(w) * img.shape[1] / w).astype(int)
        return img[ys][:, xs]


def letterbox(img, out_w, out_h):
    """等比縮放後置中補黑邊，保留完整視野（不裁切、不變形）。同原版 collect_gui.letterbox。"""
    h, w = img.shape[:2]
    if (w, h) == (out_w, out_h):
        return np.ascontiguousarray(img)
    s = min(out_w / w, out_h / h)
    nw, nh = max(1, int(round(w * s))), max(1, int(round(h * s)))
    small = _resize(img, nw, nh)
    canvas = np.zeros((out_h, out_w, 3), dtype=np.uint8)
    x0, y0 = (out_w - nw) // 2, (out_h - nh) // 2
    canvas[y0:y0 + nh, x0:x0 + nw] = small
    return canvas


class CameraGrabber:
    """一路相機，背景執行緒持續讀最新一張。"""

    def __init__(self, key, path, width, height, fps):
        self.key = key
        self.path = path
        self.req = (width, height)
        self.fps_req = fps
        self.actual = None          # 相機實際給的解析度
        self.fourcc = None
        self.cap = None
        self.frame = None
        self.error = None
        self.frame_count = 0
        self.fps = 0.0
        self.stamp = 0.0             # 最新一張的時間（monotonic）
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

    def open(self):
        import cv2
        try:
            cap = cv2.VideoCapture(self.path, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(self.path)
            if not cap.isOpened():
                self.error = '無法開啟（裝置不存在或被其他程式占用）'
                return False
            # MJPG 一定要在設解析度之前。沒有 MJPG 時 USB 頻寬撐不住 1080p，
            # 相機會退回低解析度模式，而這款相機的低解析度是「中央裁切」→ 畫面被裁。
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.req[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.req[1])
            cap.set(cv2.CAP_PROP_FPS, self.fps_req)
            # 不可設 1：單一 buffer 時處理期間下一張會被丟掉，幀率砍半（原版實測 14.9 → 29.7fps）
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 4)
            self.actual = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                           int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            code = int(cap.get(cv2.CAP_PROP_FOURCC))
            self.fourcc = ''.join(chr((code >> (8 * i)) & 0xFF) for i in range(4)).strip('\x00')
            self.cap = cap
        except Exception as e:
            self.error = str(e)
            return False
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return True

    def _loop(self):
        import cv2
        fails = 0
        t_last = time.monotonic()
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                fails += 1
                if fails > 60:
                    self.error = '連續讀取失敗（USB 頻寬不足或線鬆了）'
                    break
                time.sleep(0.02)
                continue
            fails = 0
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            now = time.monotonic()
            dt = now - t_last
            t_last = now
            with self._lock:
                self.frame = rgb
                self.frame_count += 1
                self.stamp = now
                if dt > 0:
                    self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt) if self.fps else 1.0 / dt
                if self.actual is None or self.actual != (rgb.shape[1], rgb.shape[0]):
                    self.actual = (rgb.shape[1], rgb.shape[0])

    def latest(self):
        with self._lock:
            return self.frame, self.frame_count

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.cap:
            try:
                self.cap.release()
            except Exception:
                pass


class CameraHub:
    """開啟並管理三支相機。第一次有人要畫面時才開（ensure_open）。"""

    KEYS = ('left_gripper', 'right_gripper', 'side')

    def __init__(self, get_orient, log=print, out_size=(640, 480)):
        self._get_orient = get_orient      # () -> {key: mode}
        self._log = log
        self.out_w, self.out_h = out_size
        self.grabbers = {}                 # 成功開啟的
        self.info = {}                     # key -> 路徑、依據、要求解析度、錯誤
        self.opened = False
        self._open_lock = threading.Lock()
        self._cache = {}                   # key -> (frame_count, mode, 處理後影像)

    def ensure_open(self):
        with self._open_lock:
            if self.opened:
                return
            self.opened = True
            self._open_all()

    def _open_all(self):
        from gui_backend import import_common
        Config = import_common().Config
        self.out_w, self.out_h = Config.IMAGE_WIDTH, Config.IMAGE_HEIGHT
        resolved, basis = {}, {}
        try:
            from identify_hardware import resolve_cameras
            resolved, basis = resolve_cameras()
        except Exception as e:
            self._log(f'相機對應表略過（{e}），改用 Config.USB_CAMERAS')
        for key in self.KEYS:
            path = resolved.get(key) or Config.USB_CAMERAS.get(key)
            src = basis.get(key) or ('Config.USB_CAMERAS' if path else None)
            res = Config.CAPTURE_RESOLUTIONS.get(key, (Config.IMAGE_WIDTH, Config.IMAGE_HEIGHT))
            self.info[key] = {'path': path, 'basis': src, 'req': tuple(res), 'error': None}
            if not path:
                self.info[key]['error'] = '沒有設定（對應表與 Config.USB_CAMERAS 都沒有）'
                continue
            cam = CameraGrabber(key, path, res[0], res[1], Config.TARGET_FPS)
            if cam.open():
                self.grabbers[key] = cam
                note = ''
                if cam.actual and tuple(cam.actual) != tuple(res):
                    note = (f'  ⚠ 要求 {res[0]}x{res[1]}，相機給 {cam.actual[0]}x{cam.actual[1]}'
                            f'，畫面可能被相機裁切')
                self._log(f'相機 {key} 已開啟：{path}（依據 {src}，{cam.fourcc}）{note}')
                if src == 'by_path':
                    self._log(f'  ⚠ {key} 是靠 USB 埠比對的，換孔會跑掉')
            else:
                self.info[key]['error'] = cam.error
                self._log(f'✗ 相機 {key} 開啟失敗：{cam.error}（{path}）')

    def keys_open(self):
        return [k for k in self.KEYS if k in self.grabbers]

    def processed(self, key):
        """翻轉 + letterbox 後的畫面（錄製和畫面顯示都用這個）。沒有畫面回 None。"""
        cam = self.grabbers.get(key)
        if cam is None:
            return None
        frame, n = cam.latest()
        if frame is None:
            return None
        # 相機斷線時 frame 會停在最後一張。不能把凍結的畫面當成新畫面錄進去
        stamp = getattr(cam, 'stamp', None)
        if stamp is not None and time.monotonic() - stamp > STALE_S:
            return None
        mode = self._get_orient().get(key, 'none')
        hit = self._cache.get(key)
        if hit and hit[0] == n and hit[1] == mode:
            return hit[2]
        img = letterbox(orient(frame, mode), self.out_w, self.out_h)
        self._cache[key] = (n, mode, img)
        return img

    def status(self, key):
        """給相機頁顯示的狀態。"""
        inf = dict(self.info.get(key) or {})
        cam = self.grabbers.get(key)
        inf['open'] = cam is not None and cam.error is None
        if cam is not None:
            err = cam.error or inf.get('error')
            stamp = getattr(cam, 'stamp', None)
            if not err and stamp is not None and cam.frame_count and \
                    time.monotonic() - stamp > STALE_S:
                err = f'{time.monotonic() - stamp:.0f} 秒沒有新畫面'
            inf.update(actual=cam.actual, fourcc=cam.fourcc, fps=cam.fps,
                       frames=cam.frame_count, error=err)
        return inf

    def close(self):
        for cam in self.grabbers.values():
            cam.close()
        self.grabbers.clear()


class DemoCameraHub(CameraHub):
    """demo 用：產生假畫面。左上角有白色三角形，用來看翻轉方向是否正確。"""

    def __init__(self, get_orient, log=print, out_size=(640, 480)):
        super().__init__(get_orient, log, out_size)
        self._t0 = time.monotonic()
        self._n = 0

    def _open_all(self):
        sizes = {'left_gripper': (320, 240), 'right_gripper': (320, 240), 'side': (480, 270)}
        for key in self.KEYS:
            w, h = sizes[key]
            self.info[key] = {'path': f'（demo）{key}', 'basis': 'demo',
                              'req': (w, h), 'error': None}
            self.grabbers[key] = _DemoGrabber(key, w, h)
        self._log('demo：已產生三支假相機畫面（左上角白色三角形代表畫面的左上）')


class _DemoGrabber:
    def __init__(self, key, w, h):
        self.key, self.actual, self.fourcc = key, (w, h), 'DEMO'
        self.fps, self.error = 20.0, None
        self.frame_count = 0
        self._t0 = time.monotonic()
        base = {'left_gripper': (40, 70, 120), 'right_gripper': (120, 60, 40),
                'side': (40, 110, 60)}[key]
        y = np.linspace(0.6, 1.0, h)[:, None, None]
        self._bg = (np.ones((h, w, 3)) * np.array(base) * y).astype(np.uint8)
        tri = min(w, h) // 3
        for i in range(tri):
            self._bg[i, :tri - i] = 255            # 左上角三角形

    def latest(self):
        n = int((time.monotonic() - self._t0) * 20)
        self.frame_count = n
        img = self._bg.copy()
        w = img.shape[1]
        x = (n * 4) % w
        img[:, x:x + 6] = (255, 210, 0)            # 移動的黃色直線
        return img, n

    def close(self):
        pass


def fit_size(img, box_w, box_h):
    """等比縮放到框內的大小。"""
    ih, iw = img.shape[:2]
    s = min(box_w / iw, box_h / ih)
    return max(1, int(iw * s)), max(1, int(ih * s))


def to_photo(img, w, h):
    """numpy RGB → Tk 可顯示的圖。有 PIL 用 PIL，沒有就用 Tk 內建的 PPM 格式。"""
    try:
        from PIL import Image as PILImage, ImageTk
        return ImageTk.PhotoImage(PILImage.fromarray(np.ascontiguousarray(img)).resize((w, h)))
    except ImportError:
        import tkinter as tk
        small = _resize(img, w, h) if (img.shape[1], img.shape[0]) != (w, h) else img
        small = np.ascontiguousarray(small, dtype=np.uint8)
        data = f'P6 {w} {h} 255 '.encode() + small.tobytes()
        return tk.PhotoImage(width=w, height=h, data=data, format='PPM')
