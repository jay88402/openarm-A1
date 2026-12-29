#!/usr/bin/env python3
"""
follower_lerobot_common.py - 筆電（收資料）與桌機（寫資料集）共用的模組。

拆分原因：
  - 收資料改為雙機架構後，桌機端的 writer service（follower_dataset_writer_server.py）
    需要 Config 與 LeRobotWriter，但不能去 import 會啟動 tkinter/ROS 的 GUI 檔。
  - 因此把「兩台機器都要用」的東西集中在此：
      * Config           —— 關節/相機/資料集設定（純資料，無副作用）
      * LeRobotWriter    —— 封裝 LeRobotDataset 的建立/載入/寫入（只有桌機用到）
      * ZMQ 線路協定工具 —— send_obj/recv_obj（pickle over zmq）、jpeg_encode/jpeg_decode

筆電端只 import Config + jpeg/線路工具（不需要 lerobot）；桌機端才 import LeRobotWriter。
"""

import inspect
import os
import pickle  # nosec  内部 LAN、自控兩端
from pathlib import Path

import cv2
import numpy as np


# ==========================================
# 任務資料集登記表
# ==========================================
# 一個任務一組：raw 落地目錄、LeRobot 資料集目錄、repo_id、語言指令。
# 用環境變數 OPENARM_TASK 選擇，**沒有預設值**——不設就直接報錯。
# （刻意不給預設：舊的 200 集全部帶著泛用的 "dual arm manipulation task"，
#   就是因為換任務時沒人記得改那句字串。強迫每次明講收的是哪個任務。）
#
#     OPENARM_TASK=red_can ros2 run openarm_data collect_gui --local
#     OPENARM_TASK=red_can python3 convert_raw_to_lerobot.py
#
# ⚠ raw / dataset 路徑必須留在 docker 掛載點「底下」。容器裡 ~ = /home/<主機帳號>
#   （容器以跟主機同 UID 的使用者執行），而只有這兩個目錄掛到主機：
#       /home/iclab/follower_raw_episodes    → ~/follower_raw_episodes
#       /home/iclab/follower_lerobot_dataset → ~/follower_lerobot_dataset
#   新任務一律開子目錄，別在 ~ 底下另開平行目錄——否則資料只存在容器內部的 overlay fs，
#   容器一重建就整包消失。
#   （raw/dataset 的掃描都是非遞迴 glob("ep_*")，子目錄不會被誤掃到。）

TASKS = {
    "yarn": {
        "raw":         "~/follower_raw_episodes/yarn",
        "dataset":     "~/follower_lerobot_dataset/yarn",
        "repo_id":     "openarm/follower_yarn_ball",
        "instruction": "pick up the yarn ball and place it in the box",
        "pick":        "pick up the yarn ball",
        "place":       "place the yarn ball in the box",
    },
    "red_can": {
        "raw":         "~/follower_raw_episodes/red_can",
        "dataset":     "~/follower_lerobot_dataset/red_can",
        "repo_id":     "openarm/follower_red_can",
        "instruction": "pick up the red can and place it in the box",
        "pick":        "pick up the red can",
        "place":       "place the red can in the box",
    },
    "greenpepper": {
        "raw":         "~/follower_raw_episodes/greenpepper",
        "dataset":     "~/follower_lerobot_dataset/greenpepper",
        "repo_id":     "openarm/follower_greenpepper",
        "instruction": "pick up the green pepper and place it in the box",
        "pick":        "pick up the green pepper",
        "place":       "place the green pepper in the box",
    },
    "banana": {
        "raw":         "~/follower_raw_episodes/banana",
        "dataset":     "~/follower_lerobot_dataset/banana",
        "repo_id":     "openarm/follower_banana",
        "instruction": "pick up the banana and place it in the box",
        "pick":        "pick up the banana",
        "place":       "place the banana in the box",
    },
    # ---- 醫院藥品任務（論文用）----
    # "extras": True → 這個資料集會額外記錄力矩 / 速度 / follower 目標 / 夾爪凍結旗標
    # （見 Config.EXTRA_FEATURES）。舊任務沒有這個旗標，行為完全不變。
    # 任務名稱與指令只是範例，請依實際任務修改。
    "med_bottle": {
        "raw":         "~/follower_raw_episodes/med_bottle",
        "dataset":     "~/follower_lerobot_dataset/med_bottle",
        "repo_id":     "openarm/follower_med_bottle",
        "instruction": "pick up the medicine bottle and place it in the tray",
        "extras":      True,
    },
    "med_box_push": {
        "raw":         "~/follower_raw_episodes/med_box_push",
        "dataset":     "~/follower_lerobot_dataset/med_box_push",
        "repo_id":     "openarm/follower_med_box_push",
        "instruction": "push the medicine box into the cabinet slot",
        "extras":      True,
    },
    "med_drawer": {
        "raw":         "~/follower_raw_episodes/med_drawer",
        "dataset":     "~/follower_lerobot_dataset/med_drawer",
        "repo_id":     "openarm/follower_med_drawer",
        "instruction": "open the medicine drawer",
        "extras":      True,
    },
    # 舊的 200 集 / 11GB，raw 仍在頂層、尚未轉檔。要轉那批就用這個：
    #     OPENARM_TASK=legacy_dual python3 convert_raw_to_lerobot.py
    "legacy_dual": {
        "raw":         "~/follower_raw_episodes",
        "dataset":     "~/follower_lerobot_dataset",
        "repo_id":     "openarm/follower_dual",
        "instruction": "dual arm manipulation task",
    },
}

_ACTIVE_TASK = os.environ.get("OPENARM_TASK")
if _ACTIVE_TASK not in TASKS:
    _got = f"收到 OPENARM_TASK={_ACTIVE_TASK!r}，不在登記表裡" if _ACTIVE_TASK else "未設定 OPENARM_TASK"
    raise SystemExit(
        f"\n✗ {_got}\n"
        f"  可用任務：{', '.join(TASKS)}\n"
        f"  例如：OPENARM_TASK=red_can ros2 run openarm_data collect_gui --local\n"
        f"  新增任務請直接在 openarm_data/common.py 的 TASKS 裡加一筆。\n"
    )
_T = TASKS[_ACTIVE_TASK]


# ==========================================
# 配置參數（筆電/桌機共用）
# ==========================================

class Config:
    # 目前作用中的任務（由 OPENARM_TASK 選定）
    ACTIVE_TASK = _ACTIVE_TASK

    # 關節配置（Follower 雙臂）
    LEFT_JOINT_NAMES = [
        "follower_left_joint1", "follower_left_joint2", "follower_left_joint3", "follower_left_joint4",
        "follower_left_joint5", "follower_left_joint6", "follower_left_joint7", "follower_left_gripper"
    ]

    RIGHT_JOINT_NAMES = [
        "follower_right_joint1", "follower_right_joint2", "follower_right_joint3", "follower_right_joint4",
        "follower_right_joint5", "follower_right_joint6", "follower_right_joint7", "follower_right_gripper"
    ]

    ALL_JOINT_NAMES = LEFT_JOINT_NAMES + RIGHT_JOINT_NAMES

    NUM_JOINTS = 16  # 左右各 8 個
    NUM_JOINTS_PER_ARM = 8

    # ROS2 Topics - 訂閱 Follower 狀態（state 來源）
    LEFT_STATE_TOPIC = "/follower_left_state"
    RIGHT_STATE_TOPIC = "/follower_right_state"

    # ROS2 Topic - 訂閱 Leader 指令（action 來源 = 真實關節角 θ）
    # leader_dual_arm_ros2_publisher.py 把 J1-J7 發布到 /arm_command（左右交錯順序）
    LEADER_COMMAND_TOPIC  = "/arm_command"
    # 夾爪 action：leader 發布的原始夾爪角度（J8，openarm_left/right_finger_joint1）
    GRIPPER_COMMAND_TOPIC = "/gripper_command"
    # 夾爪 state 來自夾爪控制器的實測回饋（follower_gripper_node.py 發布）
    GRIPPER_STATE_TOPIC   = "/follower_gripper_state"

    # Leader 指令關節名 → action 16 維索引（canonical：左 8 + 右 8，對齊 ALL_JOINT_NAMES）。
    # 夾爪（index 7, 15）由 GRIPPER_COMMAND_TOPIC 填入，不在此表。
    LEADER_TO_ACTION_INDEX = {
        "openarm_left_joint1": 0, "openarm_left_joint2": 1, "openarm_left_joint3": 2,
        "openarm_left_joint4": 3, "openarm_left_joint5": 4, "openarm_left_joint6": 5,
        "openarm_left_joint7": 6,
        "openarm_right_joint1": 8, "openarm_right_joint2": 9, "openarm_right_joint3": 10,
        "openarm_right_joint4": 11, "openarm_right_joint5": 12, "openarm_right_joint6": 13,
        "openarm_right_joint7": 14,
    }

    # 相機在 LeRobot 資料集中的特徵鍵名（observation.images.<key>）
    LEFT_GRIPPER_CAM_KEY = "left_gripper"
    RIGHT_GRIPPER_CAM_KEY = "right_gripper"
    SIDE_CAM_KEY = "side"

    # === USB 相機設定（cv2.VideoCapture 直抓）=====================================
    # key → 裝置索引（int，如 0/1/2）或路徑（如 "/dev/video0"），None 表示自動指派。
    #   - 填 int 或路徑字串：綁定特定裝置。
    #   - 填 None          ：自動指派「下一台尚未被用到的」可用裝置。
    #   - 對應不到裝置    ：該路自動停用，資料集就不含這台（不會報錯）。
    # 不知道索引？啟動時 log 會印出偵測到的裝置清單，照著填即可。
    # Jetson Thor：left/right 在 hub 4.2 底下，side 掛在 root port 2（原 RealSense 孔）。
    # 這款相機（0c45:6368）韌體不管解析度都預約最大 USB 頻寬檔位，三台共用同一條 hub
    # 上行鏈路時第三台會餓死（開得起來但 read() 全失敗）。side 改插 root port 2 後三台
    # 分屬不同上行鏈路，實測可同時串流、零失敗幀，不需 uvcvideo quirks。
    # → side 務必插在 root port 2，插回 4.x 的 hub 會重現餓死問題。
    # left/right 以畫面中的紅色急停鈕辨識（看得到急停鈕的是 left）。
    USB_CAMERAS = {
        LEFT_GRIPPER_CAM_KEY:  "/dev/v4l/by-path/platform-a80aa10000.usb-usb-0:4.2.4.1:1.0-video-index0",
        SIDE_CAM_KEY:          "/dev/v4l/by-path/platform-a80aa10000.usb-usb-0:2.1:1.0-video-index0",
        RIGHT_GRIPPER_CAM_KEY: "/dev/v4l/by-path/platform-a80aa10000.usb-usb-0:4.2.3:1.0-video-index0",
    }

    # 錄製設定
    # 20 是刻意的選擇，不是相機限制：三支相機（side 1080p 全幅）實測可跑滿 30fps，
    # 但這個準靜態的抓放任務用 20fps 已足夠（DROID 15Hz、Bridge 5Hz），
    # 換得較小的資料量與較長的 action chunk 實際秒數（推論更寬裕）。
    # → 部署端 openarm_deploy/arm_io.py 的 CONTROL_HZ 必須同為 20。
    TARGET_FPS = 20
    IMAGE_WIDTH = 640
    IMAGE_HEIGHT = 480

    # 相機擷取解析度（key→(w, h)，未列出的用 IMAGE_WIDTH x IMAGE_HEIGHT）。
    # side 相機感光元件原生 16:9，直接要 4:3 會被韌體裁掉左右視野，故以 16:9 擷取，
    # 再等比縮小＋上下補黑邊（letterbox）成 640x480。
    # 務必用 1920x1080，不要用 1280x720：這顆相機的低解析度模式是感光元件的「中央裁切」
    # 而非縮放——720p 只涵蓋 1080p 畫面的 67%x67%（實測模板比對相關度 0.997 @ (320,174)，
    # 正好是中央裁切位置），視野會少掉三分之一。
    # 1080p 三支同時可跑滿 ~30fps、零失敗幀（前提是 BUFFERSIZE 不能設 1）。
    CAPTURE_RESOLUTIONS = {
        SIDE_CAM_KEY: (1920, 1080),
    }

    # 以下四項由 TASKS[OPENARM_TASK] 決定，不要在這裡硬編——換任務請改上面的登記表。
    # 單機模式（GUI --local）：raw episodes 落地目錄；convert_raw_to_lerobot.py 從這裡讀
    RAW_EPISODES_DIR = os.path.expanduser(_T["raw"])

    # LeRobot 資料集
    DATASET_DIR = os.path.expanduser(_T["dataset"])
    REPO_ID = _T["repo_id"]
    ROBOT_TYPE = "openarm_dual"

    # === 桌機影像編碼器（GPU 硬編）==============================================
    # 桌機 = RTX 5070 Ti，lerobot310 內建 PyAV(ffmpeg 7.1.1) 直接支援下列 NVENC，不需另裝程式。
    #   - "hevc_nvenc"：H.265，實測檔案約 h264 的一半、編碼更快、可正常解碼（預設，重視省空間）
    #   - "h264_nvenc"：H.264，相容性最高（瀏覽器/HF viewer 都能播），檔案較大
    #   - "auto"      ：讓 lerobot 自動挑硬編（0.4.4 會選到 h264_nvenc），無 GPU 則 fallback 軟編
    #   - "libsvtav1" ：純 CPU 軟編（無 GPU 時的保底）
    # 注意：av1_nvenc 這台 GPU 有、但 lerobot 0.4.4 不接受（要升 0.5.x），故未列。
    #
    # ★ 在 Jetson（Orin / Thor）的容器裡 NVENC 不能用：run.sh 刻意不掛 nvidia runtime，
    #   而且 Jetson 的硬體編碼器本來就不是以 hevc_nvenc 的名字給 ffmpeg 用。
    #   所以 LeRobotWriter 會先實際試編一張圖，不能用就依序退回 h264（libx264）→
    #   libsvtav1，並印出實際用了哪一個。不想自動判斷就直接指定：
    #       export OPENARM_VCODEC=h264
    VIDEO_CODEC = os.environ.get("OPENARM_VCODEC", "hevc_nvenc")
    VIDEO_CODEC_FALLBACKS = ("h264", "libsvtav1")

    # 寫進資料集的語言指令（VLA 就是靠這句 condition），同樣來自登記表
    DEFAULT_TASK = _T["instruction"]

    # pick / place 兩段各自的語言指令（follower_data_collect_pickplace_gui.py 用）。
    # 同一段實演在 pick→place 邊界切成兩個 episode，各帶下面這句 task。
    # 登記表沒設 pick/place 就退回整段 instruction（不會壞，只是兩段同一句）。
    PICK_TASK = _T.get("pick", _T["instruction"])
    PLACE_TASK = _T.get("place", _T["instruction"])

    # === 力矩相關欄位（只有 TASKS 裡標 "extras": True 的任務才會記錄）==========
    # 順序一律 [左 J1-J7, (左夾爪), 右 J1-J7, (右夾爪)]，與 ALL_JOINT_NAMES 對齊。
    #   observation.effort            16 維：手臂 J1-J7 為 DM 馬達回授力矩（Nm），
    #                                  夾爪為 XL430 Present Load 原始讀值（0.1% 單位，非 Nm）
    #   observation.velocity          14 維：手臂 J1-J7 角速度（rad/s）
    #   observation.follower_target   14 維：bridge 實際送給馬達的目標角（rad，濾波/限速後）
    #                                  與實測角的差 ≈ 力矩 / Kp（本系統無重力補償、純 PD）
    #   observation.gripper_overcurrent 2 維：夾爪過載凍結旗標（0/1）
    # ⚠ 鍵名以 "observation." 開頭：訓練「無力矩」基準模型前，請先印出 policy 的
    #   input_features，確認這些欄位沒有被自動帶入。
    RECORD_EXTRAS = bool(_T.get("extras", False))
    ARM_JOINT_NAMES = [n for n in ALL_JOINT_NAMES if not n.endswith("gripper")]
    EXTRA_FEATURES = {
        "observation.effort":              [n + "_effort" for n in ALL_JOINT_NAMES],
        "observation.velocity":            [n + "_vel" for n in ARM_JOINT_NAMES],
        "observation.follower_target":     [n + "_target" for n in ARM_JOINT_NAMES],
        "observation.gripper_overcurrent": ["left_gripper_overcurrent",
                                            "right_gripper_overcurrent"],
    }

    # === 雙機收集：桌機 writer service 的預設位址（host:port）====================
    # 筆電端連這台桌機；可用 --server 覆寫。桌機端 bind 用 --bind（預設 0.0.0.0:此port）。
    REMOTE_WRITER = "127.0.0.1:5556"

    # 桌機編碼佇列積壓 ≥ 此段數時，筆電端在儲存後跳警告（提醒操作者稍等讓桌機消化）。
    QUEUE_WARN_THRESHOLD = 5


# ==========================================
# ZMQ 線路協定工具（pickle over zmq + JPEG 影像）
# ==========================================

JPEG_QUALITY = 85  # 上行影像 JPEG 品質（桌機解碼後才用 GPU 編 h264；85 比 90 小約 3-4 成，640x480 視覺無感）


def jpeg_encode(img, quality=JPEG_QUALITY):
    """RGB uint8 np.ndarray → JPEG bytes。失敗回 None。"""
    if img is None:
        return None
    # cv2 以 BGR 存檔；影像在收集端是 RGB，先轉回 BGR 再編碼，桌機 decode 後轉回 RGB。
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return buf.tobytes() if ok else None


def jpeg_decode(buf):
    """JPEG bytes → RGB uint8 np.ndarray。buf 為 None 時回 None。"""
    if buf is None:
        return None
    arr = np.frombuffer(buf, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None:
        return None
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def send_obj(sock, obj):
    """把 python 物件 pickle 後透過 zmq socket 送出。"""
    sock.send(pickle.dumps(obj, protocol=pickle.HIGHEST_PROTOCOL))


def recv_obj(sock):
    """從 zmq socket 收一則訊息並 unpickle。"""
    return pickle.loads(sock.recv())  # nosec  内部 LAN、自控兩端


# ==========================================
# LeRobot 資料集封裝（只有桌機 writer service 會用到）
# ==========================================

def probe_video_encoder(name, size=256):
    """實際用 PyAV 編幾張空白影格，確認這台機器上 `name` 真的能用。

    回傳 True（可用）/ False（不可用）/ None（無法判斷，例如沒裝 av 或 name='auto'）。

    為什麼要真的編，而不是查清單：hevc_nvenc 這個名字在沒有 NVIDIA 驅動的機器上
    照樣「存在」於 ffmpeg 裡，要等到 open 時才會失敗 —— 也就是錄完一整集、按下
    儲存的那一刻。那時候才發現就是一集資料白錄。
    """
    if not name or name == "auto":
        return None
    try:
        import av
        from fractions import Fraction
    except Exception:  # noqa: BLE001
        return None
    try:
        ctx = av.CodecContext.create(name, "w")
        ctx.width = size
        ctx.height = size
        ctx.pix_fmt = "yuv420p"
        ctx.time_base = Fraction(1, 20)
        ctx.framerate = Fraction(20, 1)
        rgb = np.zeros((size, size, 3), dtype=np.uint8)
        for i in range(3):
            frame = av.VideoFrame.from_ndarray(rgb, format="rgb24").reformat(format="yuv420p")
            frame.pts = i
            ctx.encode(frame)
        ctx.encode(None)
        return True
    except Exception:  # noqa: BLE001
        return False


# 相容新舊匯入路徑（2025 後移除了 `common` 層級）。延遲到桌機端 import 才觸發，
# 筆電端只 import Config / jpeg 工具時不需要 lerobot。
def _load_lerobot_dataset():
    last_err = None
    for _path in (
        "lerobot.datasets.lerobot_dataset",
        "lerobot.common.datasets.lerobot_dataset",
    ):
        try:
            _mod = __import__(_path, fromlist=["LeRobotDataset"])
            return _mod.LeRobotDataset
        except Exception as e:  # noqa: BLE001
            last_err = e
    raise ImportError(f"找不到 lerobot 套件（LeRobotDataset）。請先安裝 lerobot。原始錯誤：{last_err}")


class LeRobotWriter:
    """封裝 LeRobotDataset 的建立 / 載入 / 寫入，並吸收新舊版 API 差異。

    唯一與原 GUI 版差異：影像編碼 vcodec 由寫死的 "h264"（軟編）改為 "auto"
    ——lerobot 0.4.4 會自動挑 NVIDIA 硬編 h264_nvenc，偵測不到硬編就 fallback libsvtav1。
    """

    def __init__(self, root, repo_id, camera_keys, joint_names=None, fps=None):
        self.LeRobotDataset = _load_lerobot_dataset()
        self.root = Path(root)
        self.repo_id = repo_id
        self.camera_keys = list(camera_keys)  # 在資料集存活期間固定
        # joint_names/fps 可覆寫（如單臂轉檔、raw meta 記錄的實際收集 fps）；
        # 不帶則沿用 Config 預設，收資料端行為不變。
        self.joint_names = list(joint_names) if joint_names else list(Config.ALL_JOINT_NAMES)
        self.fps = int(fps) if fps else Config.TARGET_FPS
        # 這個資料集實際要寫的額外欄位：新建時依 Config.RECORD_EXTRAS 決定，
        # 載入既有資料集時以 info.json 裡實際存在的欄位為準（舊資料集 → 空）。
        self.extra_keys = []
        self.dataset = self._open_or_create()

        # 偵測 add_frame / save_episode 是否接受 task 參數（版本差異）
        self._task_in_add = 'task' in inspect.signature(self.dataset.add_frame).parameters
        self._task_in_save = 'task' in inspect.signature(self.dataset.save_episode).parameters

    def _build_features(self):
        features = {
            "observation.state": {
                "dtype": "float32",
                "shape": (len(self.joint_names),),
                "names": self.joint_names,
            },
            "action": {
                "dtype": "float32",
                "shape": (len(self.joint_names),),
                "names": self.joint_names,
            },
        }
        for key in self.extra_keys:
            names = Config.EXTRA_FEATURES[key]
            features[key] = {
                "dtype": "float32",
                "shape": (len(names),),
                "names": names,
            }
        for key in self.camera_keys:
            features[f"observation.images.{key}"] = {
                "dtype": "video",
                "shape": (Config.IMAGE_HEIGHT, Config.IMAGE_WIDTH, 3),
                "names": ["height", "width", "channels"],
            }
        return features

    @staticmethod
    def _resolve_supported_codec(vcodec):
        """挑一個「lerobot 認得」且「這台機器真的編得出來」的編碼器。

        依序嘗試 vcodec → Config.VIDEO_CODEC_FALLBACKS，第一個通過的就用。
        兩項都檢查是因為它們會各自失敗：lerobot 版本不認得名字（建立資料集時就報錯），
        或名字合法但硬體不支援（錄完按儲存才報錯）。
        """
        try:
            from lerobot.datasets.video_utils import VALID_VIDEO_CODECS as valid
        except Exception:  # noqa: BLE001  取不到清單就不擋名字，只做實際試編
            valid = None

        candidates = [vcodec] + [c for c in Config.VIDEO_CODEC_FALLBACKS if c != vcodec]
        for c in candidates:
            if valid is not None and c not in valid:
                print(f"[writer] lerobot 不接受編碼器 '{c}'，略過")
                continue
            works = probe_video_encoder(c)
            if works is False:
                print(f"[writer] 編碼器 '{c}' 在這台機器上無法使用（試編失敗），略過")
                continue
            if c != vcodec:
                print(f"[writer] ⚠ 要求的 '{vcodec}' 不能用，改用 '{c}'。"
                      f"（同一個資料集混用編碼器可以正常讀取，只是檔案大小不同）")
            else:
                print(f"[writer] 影像編碼器：{c}")
            return c
        print(f"[writer] ⚠ 候選編碼器 {candidates} 全部不可用，交給 lerobot 的 'auto'")
        return "auto"

    def _open_or_create(self):
        info_path = self.root / "meta" / "info.json"
        tasks_path = self.root / "meta" / "tasks.parquet"
        # GPU 硬編選擇（Config.VIDEO_CODEC，預設 hevc_nvenc）——載入與新建共用同一組解析
        vcodec = self._resolve_supported_codec(Config.VIDEO_CODEC)

        if info_path.exists() and tasks_path.exists():
            # 既有資料集完整 → 載入並續錄
            print(f"載入既有 LeRobot 資料集：{self.root}")
            try:
                # 重要：LeRobotDataset.__init__ 的 vcodec 預設是 "libsvtav1"（CPU 軟編）。
                # 載入既有資料集續錄時，新 episode 的編碼吃的是 self.vcodec，若不帶就會掉回
                # 軟編 AV1，導致同一資料集編碼器混用、且失去 GPU 加速。故載入時也要指定 vcodec。
                load_kwargs = dict(root=str(self.root))
                init_allowed = inspect.signature(self.LeRobotDataset.__init__).parameters
                if "vcodec" in init_allowed:
                    load_kwargs["vcodec"] = vcodec
                    print(f"[writer] 續錄沿用編碼器 vcodec={vcodec}")
                elif "camera_encoder" in init_allowed:
                    try:
                        from lerobot.configs.video import VideoEncoderConfig
                        load_kwargs["camera_encoder"] = VideoEncoderConfig(vcodec=vcodec)
                        print(f"[writer] 續錄沿用編碼器 camera_encoder vcodec={vcodec}")
                    except Exception as e:  # noqa: BLE001
                        print(f"[writer] 無法建立 VideoEncoderConfig，續錄用預設編碼器：{e}")
                dataset = self.LeRobotDataset(self.repo_id, **load_kwargs)
                # 保險：直接覆寫實例上的具體編碼器屬性（0.4.x 的 encode 路徑讀 self.vcodec）
                if hasattr(dataset, "vcodec"):
                    dataset.vcodec = vcodec
                existing_cams = [
                    k.split("observation.images.")[-1]
                    for k in dataset.features
                    if k.startswith("observation.images.")
                ]
                if existing_cams:
                    self.camera_keys = existing_cams
                self.extra_keys = [k for k in Config.EXTRA_FEATURES if k in dataset.features]
                if self.extra_keys:
                    print(f"[writer] 既有資料集含額外欄位：{self.extra_keys}")
                elif Config.RECORD_EXTRAS:
                    print("[writer] ⚠ 任務標了 extras，但既有資料集沒有這些欄位 → 不寫力矩。"
                          "要記錄力矩請改用新的 dataset 目錄。")
                return dataset
            except Exception as e:
                print(f"載入失敗：{e}")
                print("將建立新資料集（舊目錄請手動備份或刪除後重試）")
                raise

        print(f"建立新的 LeRobot 資料集：{self.root}")
        self.extra_keys = list(Config.EXTRA_FEATURES) if Config.RECORD_EXTRAS else []
        if self.extra_keys:
            print(f"[writer] 新資料集含額外欄位：{self.extra_keys}")
        num_cams = max(len(self.camera_keys), 1)
        create_kwargs = dict(
            repo_id=self.repo_id,
            fps=self.fps,
            root=str(self.root),
            robot_type=Config.ROBOT_TYPE,
            features=self._build_features(),
            use_videos=True,
            image_writer_processes=0,
            image_writer_threads=4 * num_cams,
            metadata_buffer_size=1,
        )
        allowed = inspect.signature(self.LeRobotDataset.create).parameters

        # GPU 硬編選擇（vcodec 已於函式開頭解析）——吸收 lerobot 版本差異：
        #   - 0.4.x：create(vcodec=...)；若該版不認得此 codec 則退回 "auto"
        #   - 0.5.x：create(camera_encoder=VideoEncoderConfig(vcodec=...))
        if "camera_encoder" in allowed:
            try:
                from lerobot.configs.video import VideoEncoderConfig
                create_kwargs["camera_encoder"] = VideoEncoderConfig(vcodec=vcodec)
                print(f"[writer] lerobot 0.5.x：camera_encoder vcodec="
                      f"{create_kwargs['camera_encoder'].vcodec}")
            except Exception as e:  # noqa: BLE001
                print(f"[writer] 無法建立 VideoEncoderConfig，改用預設編碼器：{e}")
        elif "vcodec" in allowed:
            create_kwargs["vcodec"] = vcodec
            print(f"[writer] lerobot 0.4.x：vcodec={vcodec}")

        # 依此版本 create 的實際簽名過濾，吸收其餘版本差異
        create_kwargs = {k: v for k, v in create_kwargs.items() if k in allowed}
        return self.LeRobotDataset.create(**create_kwargs)

    @property
    def num_episodes(self):
        for attr in ("num_episodes",):
            if hasattr(self.dataset, attr):
                try:
                    return int(getattr(self.dataset, attr))
                except Exception:
                    pass
        try:
            return int(self.dataset.meta.total_episodes)
        except Exception:
            return 0

    def _blank_image(self):
        return np.zeros((Config.IMAGE_HEIGHT, Config.IMAGE_WIDTH, 3), dtype=np.uint8)

    def save_episode(self, episode_data, task):
        """把一個 episode 緩衝寫入資料集。回傳寫入的 frame 數。

        episode_data 的相機欄位是「已解碼的 RGB uint8 np.ndarray list」
        （桌機 writer service 在收到 JPEG 後已 decode），語義與原 GUI 版一致。
        """
        states = episode_data['states']
        actions = episode_data['actions']
        num_frames = len(states)
        if num_frames == 0:
            return 0

        extras = episode_data.get('extras') or {}
        for key in self.extra_keys:
            seq = extras.get(key)
            got = 0 if seq is None else len(seq)
            if got != num_frames:
                raise ValueError(
                    f"資料集需要欄位 {key}，但這一集只有 {got}/{num_frames} 幀有值"
                    f"——拒絕寫入（不默默補 0，避免污染力矩資料）")

        cam_buffers = {
            Config.LEFT_GRIPPER_CAM_KEY: episode_data['left_gripper_images'],
            Config.RIGHT_GRIPPER_CAM_KEY: episode_data['right_gripper_images'],
            Config.SIDE_CAM_KEY: episode_data['side_images'],
        }

        for i in range(num_frames):
            frame = {
                "observation.state": np.asarray(states[i], dtype=np.float32),
                "action": np.asarray(actions[i], dtype=np.float32),
            }
            for key in self.extra_keys:
                frame[key] = np.asarray(extras[key][i], dtype=np.float32)
            for key in self.camera_keys:
                imgs = cam_buffers.get(key, [])
                img = imgs[i] if i < len(imgs) else None
                if img is None:
                    img = self._blank_image()
                frame[f"observation.images.{key}"] = np.ascontiguousarray(img, dtype=np.uint8)

            if self._task_in_add:
                self.dataset.add_frame(frame, task=task)
            elif not self._task_in_save:
                # lerobot 0.4.x：add_frame/save_episode 都不收 task → 放進 frame dict
                frame["task"] = task
                self.dataset.add_frame(frame)
            else:
                self.dataset.add_frame(frame)

        if self._task_in_save:
            self.dataset.save_episode(task=task)
        else:
            self.dataset.save_episode()

        return num_frames

    def finalize(self):
        """收尾：lerobot 0.4.x 有 metadata buffer，結束時必須 finalize() 才會把緩衝寫出。
        舊版改用 consolidate()。都沒有則 save_episode 已自動處理。"""
        for name in ("finalize", "consolidate"):
            fn = getattr(self.dataset, name, None)
            if callable(fn):
                try:
                    fn()
                except Exception as e:  # noqa: BLE001
                    print(f"{name}() 略過：{e}")
                return
