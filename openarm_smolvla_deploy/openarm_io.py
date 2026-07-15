#!/usr/bin/env python3
"""
OpenArm 部署共用：控制介面（ROS2 bridge）+ USB 相機 + canonical 16 維對映。

對齊 follower_data_collect_lerobot_gui.py（2026-06-29 控制介面更新後）：
  - 控制：/arm_command（14 臂，交錯，rad）+ /gripper_command（2 夾爪，rad）
  - state：/follower_left_state、/follower_right_state（各取前 7 臂）+ /follower_gripper_state（2 夾爪）
  - 相機：USB cv2.VideoCapture（side 轉 180°、BGR→RGB、letterbox 640x480；
    side 以原生 1920x1080 擷取避免韌體 4:3 裁切視野）
canonical 16 維 = [L1..L7, L夾(7), R1..R7, R夾(15)]，與資料集 observation.state/action 同序。
"""
import threading

import numpy as np
import cv2
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Cfg:
    LEFT_STATE_TOPIC = "/follower_left_state"
    RIGHT_STATE_TOPIC = "/follower_right_state"
    GRIPPER_STATE_TOPIC = "/follower_gripper_state"
    ARM_COMMAND_TOPIC = "/arm_command"
    GRIPPER_COMMAND_TOPIC = "/gripper_command"

    # canonical 16 維 state 特徵名（= 資料集 observation.state 的 names）
    STATE_NAMES = (
        [f"follower_left_joint{i}" for i in range(1, 8)] + ["follower_left_gripper"]
        + [f"follower_right_joint{i}" for i in range(1, 8)] + ["follower_right_gripper"]
    )

    # canonical idx → /arm_command 交錯名稱（14 臂，= leader publish_arm_states）
    ARM_INTERLEAVE = []
    for _i in range(7):
        ARM_INTERLEAVE.append((_i, f"openarm_left_joint{_i + 1}"))       # 左臂 canonical 0..6
        ARM_INTERLEAVE.append((8 + _i, f"openarm_right_joint{_i + 1}"))  # 右臂 canonical 8..14
    # canonical idx → /gripper_command 名稱（2 夾爪，= leader publish_gripper_states）
    GRIPPER_MAP = [(7, "openarm_left_finger_joint1"), (15, "openarm_right_finger_joint1")]

    # 相機鍵（= 資料集 observation.images.<key>）+ USB 裝置路徑
    # （與 Jetson Thor 收資料腳本 dual_machine/follower_lerobot_common.py 一致）
    # Jetson Thor：left/right 在 hub 4.2 底下，side 掛在 root port 2（原 RealSense 孔）。
    # 這款相機（0c45:6368）韌體不管解析度都預約最大 USB 頻寬檔位，三台共用同一條 hub
    # 上行鏈路時第三台會餓死（開得起來但 read() 全失敗）。side 改插 root port 2 後三台
    # 分屬不同上行鏈路，實測可同時串流、零失敗幀，不需 uvcvideo quirks。
    # → side 務必插在 root port 2，插回 4.x 的 hub 會重現餓死問題。
    CAM_KEYS = ["left_gripper", "right_gripper", "side"]
    # 右臂-only 資料集（openarm_3task_right，8 維）只錄這兩路——部署 8 維 ckpt 時相機也只開這兩路
    RIGHT_CAM_KEYS = ["right_gripper", "side"]
    # 右臂 8 維 = canonical [8:16]（R1..R7 + R夾），與 8 維資料集 state/action 同序
    RIGHT_SLICE = slice(8, 16)
    SIDE_CAM_KEY = "side"
    USB_CAMERAS = {
        "left_gripper":  "/dev/v4l/by-path/platform-a80aa10000.usb-usb-0:4.2.4.1:1.0-video-index0",
        "right_gripper": "/dev/v4l/by-path/platform-a80aa10000.usb-usb-0:4.2.3:1.0-video-index0",
        "side":          "/dev/v4l/by-path/platform-a80aa10000.usb-usb-0:2.1:1.0-video-index0",
    }
    IMG_W, IMG_H, CAM_FPS = 640, 480, 30
    # side 以原生 1920x1080 擷取後 letterbox 成 640x480（與收資料腳本一致）。
    # 務必用 1080p，不要用 720p：這顆相機的低解析度模式是感光元件的「中央裁切」而非
    # 縮放——720p 只涵蓋 1080p 畫面的 67%x67%（實測模板比對相關度 0.997 @ (320,174)，
    # 正好是中央裁切位置），視野會少掉三分之一。
    # 1080p 三支同時串流可跑滿 ~30fps、零失敗幀（前提是 BUFFERSIZE 不能設 1，見下方）。
    CAPTURE_RESOLUTIONS = {
        "side": (1920, 1080),
    }
    # 必須等於收資料端 follower_lerobot_common.py 的 TARGET_FPS：action 是絕對關節位置，
    # 兩邊不一致等於把學到的動作放快/放慢。
    # 20 是刻意的選擇，不是相機限制（相機可跑滿 30fps）。
    CONTROL_HZ = 20.0


# =========================================================================
# USB 相機（cv2.VideoCapture，與收資料腳本同處理）
# =========================================================================
def letterbox(img, out_w, out_h):
    """等比例縮放後置中補黑邊到 (out_h, out_w)，保留完整視野（不裁切、不變形）。"""
    h, w = img.shape[:2]
    if (w, h) == (out_w, out_h):
        return img
    scale = min(out_w / w, out_h / h)
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    img = cv2.resize(img, (new_w, new_h))
    canvas = np.zeros((out_h, out_w, 3), dtype=img.dtype)
    x0, y0 = (out_w - new_w) // 2, (out_h - new_h) // 2
    canvas[y0:y0 + new_h, x0:x0 + new_w] = img
    return canvas


class USBCameras:
    def __init__(self, keys=None):
        """keys=None 開全部（Cfg.CAM_KEYS）；右臂-only 模式傳 Cfg.RIGHT_CAM_KEYS 就不碰左相機。"""
        self.frames, self.caps, self.keys = {}, {}, []
        self._lock = threading.Lock()
        self._run = True
        wanted = Cfg.CAM_KEYS if keys is None else list(keys)
        for key, dev in Cfg.USB_CAMERAS.items():
            if key not in wanted:
                continue
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)  # 與收資料腳本一致，避免選到 GStreamer 後端
            # 務必設 MJPG：三台 YUYV（尤其 side 1080p）會超出 USB 2.0 頻寬 → select() timeout
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap_w, cap_h = Cfg.CAPTURE_RESOLUTIONS.get(key, (Cfg.IMG_W, Cfg.IMG_H))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, cap_w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cap_h)
            cap.set(cv2.CAP_PROP_FPS, Cfg.CAM_FPS)
            # 不可設 1：V4L2 佇列只有一個 buffer 時，本執行緒握著它處理的期間驅動程式
            # 沒有空 buffer 可放下一張影格，那張就被丟掉 → 實得幀率剛好砍半
            # （實測 side 1080p：BUFFERSIZE=1 → 14.9fps，=4 → 29.7fps）。
            # 背景執行緒持續 drain，佇列不會積壓，所以加深 buffer 不會增加延遲。
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 4)
            if not cap.isOpened():
                print(f"[cam] {key}: 開啟失敗 {dev}，略過")
                cap.release()
                continue
            self.caps[key] = cap
            self.keys.append(key)
            threading.Thread(target=self._poll, args=(key, cap), daemon=True).start()
            print(f"[cam] {key} ← {dev}")

    def _poll(self, key, cap):
        while self._run:
            ret, frame = cap.read()
            if not ret:
                if not self._run:
                    break
                continue
            img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            if key == Cfg.SIDE_CAM_KEY:
                img = cv2.rotate(img, cv2.ROTATE_180)
            img = letterbox(img, Cfg.IMG_W, Cfg.IMG_H)
            with self._lock:
                self.frames[key] = np.ascontiguousarray(img)

    def get(self, key):
        with self._lock:
            f = self.frames.get(key)
            return None if f is None else f.copy()

    def stop(self):
        self._run = False
        for c in self.caps.values():
            try:
                c.release()
            except Exception:
                pass


# =========================================================================
# 相機畫面監控視窗（部署時確認視野 / 左右對應 / 畫面有無卡死）
# =========================================================================
class CameraMonitor:
    """tkinter 即時預覽 USBCameras 的畫面（三路併排、各縮半、標鏡頭名）。

    用 tkinter 而非 cv2.imshow：docker/thor 容器內的 cv2 是 headless 版沒有 GUI，
    tkinter + PIL 則與收資料 GUI 同一套、已驗證可用。
    整個 tk 迴圈跑在獨立 daemon 執行緒，所有 GUI 呼叫都留在該執行緒內；
    無 DISPLAY 時印警告後自動略過，不影響控制迴圈。
    """

    def __init__(self, cams, title="OpenArm 相機監控", fps=15.0):
        self.cams = cams
        self.title = title
        self.period_ms = max(int(1000.0 / fps), 1)
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        try:
            import tkinter as tk
            from PIL import Image, ImageTk
        except ImportError as e:
            print(f"[monitor] 缺 tkinter/PIL，略過監控：{e!r}")
            return
        try:
            root = tk.Tk()
        except Exception as e:  # noqa: BLE001  無 DISPLAY（純 ssh 等）
            print(f"[monitor] 開不了視窗（無 DISPLAY？），略過監控：{e!r}")
            return
        root.title(self.title)
        labels, photos = {}, {}
        for col, k in enumerate(self.cams.keys):
            tk.Label(root, text=k).grid(row=0, column=col)
            labels[k] = tk.Label(root)
            labels[k].grid(row=1, column=col, padx=2, pady=2)
        root.protocol("WM_DELETE_WINDOW", self.stop)  # 關視窗 = 停監控，客戶端照跑

        def tick():
            if not self._run:
                root.destroy()
                return
            for k in self.cams.keys:
                img = self.cams.get(k)  # RGB，PIL 直接吃
                if img is not None:
                    photos[k] = ImageTk.PhotoImage(
                        Image.fromarray(img).resize((Cfg.IMG_W // 2, Cfg.IMG_H // 2)))
                    labels[k].configure(image=photos[k])
            root.after(self.period_ms, tick)

        tick()
        root.mainloop()
        # tk 物件必須在本執行緒內回收：tick↔root 的參考循環若留給 interpreter
        # shutdown 時的主執行緒 GC，會觸發 Tcl_AsyncDelete abort（exit 134）
        photos.clear()
        labels.clear()
        del tick, root
        import gc
        gc.collect()

    def stop(self):
        self._run = False
        if threading.current_thread() is not self._t:  # 從 WM_DELETE 回呼進來時不能 join 自己
            self._t.join(timeout=2.0)


# =========================================================================
# 控制介面 = ROS2 bridge（讀 state、發 /arm_command + /gripper_command）
# =========================================================================
class OpenArmIO(Node):
    def __init__(self, node_name="openarm_deploy_client"):
        super().__init__(node_name)
        self.arm_left = np.zeros(7, np.float32)
        self.arm_right = np.zeros(7, np.float32)
        self.grip = np.zeros(2, np.float32)  # [left, right]
        self.left_ok = self.right_ok = self.grip_ok = False
        self.create_subscription(JointState, Cfg.LEFT_STATE_TOPIC, self._left_cb, 10)
        self.create_subscription(JointState, Cfg.RIGHT_STATE_TOPIC, self._right_cb, 10)
        self.create_subscription(JointState, Cfg.GRIPPER_STATE_TOPIC, self._grip_cb, 10)
        self.arm_pub = self.create_publisher(JointState, Cfg.ARM_COMMAND_TOPIC, 10)
        self.gripper_pub = self.create_publisher(JointState, Cfg.GRIPPER_COMMAND_TOPIC, 10)

    def _left_cb(self, msg):
        n = min(len(msg.position), 7)  # 只取前 7 臂（夾爪在 /follower_gripper_state）
        self.arm_left[:n] = np.array(msg.position[:n], np.float32)
        self.left_ok = True

    def _right_cb(self, msg):
        n = min(len(msg.position), 7)
        self.arm_right[:n] = np.array(msg.position[:n], np.float32)
        self.right_ok = True

    def _grip_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name == "left_gripper":
                self.grip[0] = float(pos)
            elif name == "right_gripper":
                self.grip[1] = float(pos)
        self.grip_ok = True

    def ready(self):
        return self.left_ok and self.right_ok and self.grip_ok

    def state16(self):
        """canonical 16 維實測 θ：[左7臂, 左夾, 右7臂, 右夾]。"""
        s = np.zeros(16, np.float32)
        s[0:7] = self.arm_left
        s[7] = self.grip[0]
        s[8:15] = self.arm_right
        s[15] = self.grip[1]
        return s

    def publish_command(self, theta16):
        """canonical 16 維 θ（rad）→ /arm_command(14) + /gripper_command(2)，= leader 替身。"""
        stamp = self.get_clock().now().to_msg()
        arm = JointState()
        arm.header.stamp = stamp
        arm.name = [name for _, name in Cfg.ARM_INTERLEAVE]
        arm.position = [float(theta16[idx]) for idx, _ in Cfg.ARM_INTERLEAVE]
        self.arm_pub.publish(arm)
        grip = JointState()
        grip.header.stamp = stamp
        grip.name = [name for _, name in Cfg.GRIPPER_MAP]
        grip.position = [float(theta16[idx]) for idx, _ in Cfg.GRIPPER_MAP]
        self.gripper_pub.publish(grip)
