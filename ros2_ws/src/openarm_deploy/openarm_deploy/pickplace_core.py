#!/usr/bin/env python3
"""
OpenArm 分段取放的共用核心：任務表、ZMQ link、階段完成偵測、RTC 推論排程 + 控制輸出。

由兩支 entry point 共用，兩邊跑的是同一份偵測與排程邏輯（改閾值只要改這裡）：
  - smolvla_pickplace_client  ：console 互動版（選單 / h / p / r / d / q），除錯用
  - pickplace_action_server   ：ROS2 action 版，一個 goal = 一段（PICK 或 PLACE）

本模組刻意不含「階段決策」——誰決定進 pick/hold/place 由呼叫端負責（console 是使用者按鍵，
action server 是收到 goal）。這裡只提供：偵測條件成立與否、以及每個控制拍要送出的關節角。

⚠️ 夾爪號誌（openarm_teleop/gripper_node.py 的 RIGHT_GRIPPER_RANGE_DEG = (0, -60)）：
    **0 rad = 全合，-1.047 rad = 全開——越負越開**，不是直覺的反過來。
    /follower_gripper_state 發的是 XL430 實測角轉 rad，資料集的 state[7] 就是這個值。
    實測語義：靜止/空夾 0.00 ~ -0.06、夾取前張最開 -0.39 ~ -0.84、**夾著物件 -0.16 ~ -0.43**
    （夾不到底是因為物件擋著——這正是「有沒有夾到東西」的判準）。

夾取完成判定（閾值由 yarn/red_can/greenpepper 三個資料集共 250 個 pick episode 量出來）：
  1. 夾爪先張開到 <= grip_open_rad
  2. 再回收：相對「這一輪張最開的值」回收 >= grip_close_delta，且沒有回到全合
     （<= grip_grasp_max）→ 判定夾住物件，錨定 j4 基準
     （用相對回收量而非固定門檻：實測回收量 >= 0.14 rad 是 250/250 集成立，而「張最開」
       最淺 -0.39 與「夾著物件」最深 -0.43 會重疊，固定門檻分不開）
  3. 且 j4 相對「夾住當下」上升 >= lift_rad（**j4 是抬升關節**：夾住→pick 段結尾
     Δj4 = +0.74 ~ +0.92 rad、同號率 100%；其餘關節 |Δ| <= 0.2 或方向不定）
  4. 以上同時成立持續 confirm_sec 秒
  以預設值逐格重播 250 個 pick episode：觸發點中位數落在示範 pick 段的 87~91%，最早也在
  64% 之後，觸發當下夾爪一律在 -0.16 ~ -0.30（確實夾著物件），零過早誤判。

放置完成判定：夾爪張開放掉物件（<= grip_open_rad）→ **手臂收回接近打直的 home**
（七關節距 0 的 L2 <= home_dist_rad）且夾爪收回全合（>= grip_closed_rad），持續 confirm_sec 秒。
  ⚠️ 不能只看夾爪：放開物件後還有整整三分之一的示範是把手臂收回打直，只等夾爪的話
  會在 episode 的 63~76% 就結束推論、把回正動作剪斷，手臂僵在箱子上方。
"""
import os
import threading
import time
from dataclasses import dataclass

import numpy as np
import cv2

from openarm_deploy.arm_io import Cfg


# =========================================================================
# 任務登記表（唯一真實來源 = 收資料端的 TASKS，避免部署字串與資料集漂移）
# =========================================================================
def load_tasks():
    """回 [(key, pick_str, place_str), ...]；只取有 pick/place 兩句的任務。

    openarm_data.common 在 import 時會強制檢查 OPENARM_TASK（收資料時刻意要求每次明講
    收哪個任務）。這裡是部署端、任務由呼叫端指定，所以先塞一個合法值讓 import 過，
    _ACTIVE_TASK 的結果我們不用。
    """
    os.environ.setdefault("OPENARM_TASK", "yarn")  # 只為讓 import 通過；不會用到它
    try:
        from openarm_data.common import TASKS
    except ImportError as e:
        raise SystemExit(
            f"\n✗ 找不到任務登記表 openarm_data.common（{e}）\n"
            f"  部署端從收資料端的 TASKS 讀語言指令（確保與資料集一字不差）。\n"
            f"  請確認 openarm_data 套件已 build 並 source overlay：\n"
            f"    cd /workspace/ros2_ws && colcon build && source install/setup.bash\n") from e

    out = [(k, t["pick"], t["place"]) for k, t in TASKS.items()
           if "pick" in t and "place" in t]
    if not out:
        raise SystemExit("✗ TASKS 裡沒有任何帶 pick/place 兩句的任務。")
    return out


# =========================================================================
# 偵測閾值（console 版直接餵 argparse.Namespace，action 版餵這個 dataclass）
# =========================================================================
@dataclass
class DetectorParams:
    """欄位名與 console client 的 argparse 旗標一一對應，兩邊 Detector 吃同一組語義。"""
    grip_open_rad: float = -0.30      # 夾爪視為「張開」的門檻（實測夾取前張最開 -0.39 ~ -0.84）
    grip_close_delta: float = 0.10    # 相對「張最開」回收多少才算夾住（實測 >= 0.14，250/250 集）
    grip_grasp_max: float = -0.10     # 夾住物件的閉合上限：比這更合 = 夾空了
    grip_closed_rad: float = -0.08    # 夾爪視為「收回全合」的門檻（place 段結尾回到 0.00 左右）
    home_dist_rad: float = 0.50       # 放置完成要求手臂回到 home（七關節距 0 的 L2 <= 此值）
    lift_rad: float = 0.40            # j4 相對夾住當下的抬升量門檻（實測 Δj4 = +0.74 ~ +0.92）
    confirm_sec: float = 0.3          # 完成條件需連續成立的秒數（濾掉瞬時抖動）


# feedback.stage 的值（與 PickPlaceSegment.action 的 STAGE_* 常數必須一致）
STAGE_OPENING, STAGE_GRASPED, STAGE_LIFTING = 0, 1, 2
STAGE_CARRYING, STAGE_RELEASED, STAGE_HOMING = 3, 4, 5


# =========================================================================
# ZMQ link（REQ/REP，僅 infer 執行緒使用 → 單執行緒安全）
# =========================================================================
class ZMQLink:
    def __init__(self, server, timeout_ms=10000):  # server = "host:port"
        import zmq
        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.REQ)
        self.sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self.sock.setsockopt(zmq.SNDTIMEO, timeout_ms)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.connect(f"tcp://{server}")
        self.reset()
        print(f"[zmq] 已連線 tcp://{server}，policy 已 reset")

    def _rpc(self, obj):
        import pickle  # nosec
        self.sock.send(pickle.dumps(obj))
        resp = pickle.loads(self.sock.recv())  # nosec
        if not resp.get("ok"):
            raise RuntimeError("server: " + str(resp.get("error")))
        return resp

    def reset(self):
        self._rpc({"cmd": "reset"})

    def get_chunk(self, state, images, task, n):
        """送觀測 → 取 action chunk（list[np.float32(8,)]）。影像 JPEG 壓縮省上行頻寬。"""
        jpg = {}
        for k, img in images.items():
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                jpg[k] = buf.tobytes()
        resp = self._rpc({"cmd": "chunk", "state": state, "images": jpg,
                          "task": task, "n": int(n)})
        out = [np.asarray(a, np.float32).reshape(-1) for a in resp["chunk"]]
        if out and out[0].size != 8:
            raise RuntimeError(
                f"server 回傳 action {out[0].size} 維，只支援右臂-only 8 維 ckpt——"
                f"檢查 server 載入的 ckpt")
        return out

    def close(self):
        self.sock.close(0)
        self.ctx.term()


# =========================================================================
# 階段完成偵測（state = 右臂 8 維 [j1..j7, grip]）
# =========================================================================
class PickDetector:
    """夾爪夾住物件 + 手臂(j4)抬升 → 夾取完成。

    夾爪三態（號誌見檔頭：0=全合、越負越開）：
      張開(<= grip_open_rad) → 回收夾住物件(相對最開值回收 >= grip_close_delta，
      且沒有回到全合 <= grip_grasp_max) → 錨定 j4 基準 → 等 j4 抬升 >= lift_rad。
    夾爪若回到全合（夾空了）或再次張開（放掉了）→ 整個重來，等下一次夾取。
    """

    def __init__(self, params, log=print):
        self.a = params
        self.log = log
        self.reset()

    def reset(self):
        self.g_open = None    # 這一輪張到最開的值（running min），回收量的基準
        self.base = None      # 夾住當下的 j4，抬升量的基準
        self.t_ok = None      # 抬升條件開始連續成立的時刻
        self.done = False

    def update(self, s):
        if self.done:
            return True
        grip, lift_j = float(s[7]), float(s[3])   # j4 = 抬升關節（實測 Δj4 同號率 100%）

        if self.base is None:                     # ---- 還沒夾住：等「張開 → 回收」----
            if grip <= self.a.grip_open_rad:      # 張開中，持續追蹤最開的值
                self.g_open = grip if self.g_open is None else min(self.g_open, grip)
                return False
            if self.g_open is None:               # 還沒張開過（例如起始就全合）
                return False
            if grip - self.g_open >= self.a.grip_close_delta and grip <= self.a.grip_grasp_max:
                self.base = lift_j                # 夾住物件了 → 錨定抬升基準
                self.log(f"[pick] 夾住物件：grip={grip:.2f}（最開 {self.g_open:.2f}），"
                         f"抬升基準 j4={lift_j:.2f}")
            elif grip > self.a.grip_grasp_max:    # 回到全合 = 夾空了 → 等下一次張開
                self.g_open = None
            return False

        # ---- 已夾住：確認沒鬆手，等抬升 ----
        if grip > self.a.grip_grasp_max:          # 全合 = 物件掉了/夾空
            self.log(f"[pick] 夾爪回到全合 grip={grip:.2f}（沒夾到？），重置偵測")
            self.reset()
            return False
        if grip <= self.a.grip_open_rad:          # 又張開 = 放掉了
            self.log(f"[pick] 夾爪重新張開 grip={grip:.2f}，重置偵測")
            self.reset()
            self.g_open = grip
            return False
        if lift_j - self.base < self.a.lift_rad:  # 夾著但還沒抬夠
            self.t_ok = None
            return False
        now = time.time()
        self.t_ok = now if self.t_ok is None else self.t_ok
        if now - self.t_ok >= self.a.confirm_sec:
            self.log(f"[pick] 夾取完成：grip={grip:.2f} 抬升 Δj4=+{lift_j - self.base:.2f} rad")
            self.done = True
        return self.done

    def describe(self, s):
        """回 (stage, detail, lift_delta)，給 action feedback 用。"""
        lift_j = float(s[3])
        if self.base is None:
            if self.g_open is None:
                return STAGE_OPENING, "等夾爪張開", 0.0
            return STAGE_OPENING, f"已張開至 {self.g_open:.2f}，等回收夾住", 0.0
        delta = lift_j - self.base
        if self.t_ok is None:
            return STAGE_GRASPED, f"已夾住，等抬升（Δj4={delta:+.2f}/{self.a.lift_rad:.2f}）", delta
        return STAGE_LIFTING, f"抬升達標，確認中（{time.time() - self.t_ok:.1f}"\
                              f"/{self.a.confirm_sec:.1f}s）", delta


class PlaceDetector:
    """夾爪張開放掉物件 → 手臂收回接近打直的 home 姿態 → 放置完成。

    ⚠️ 完成點必須等到「手臂回正」，不能只看夾爪：示範 place 段在放開物件後還有整整
    三分之一是把手臂收回打直（實測夾爪收回全合只在 episode 的 63~76% 處，就結束推論
    等於把回正動作剪斷，手臂會僵在箱子上方）。
    home = 七關節全 0：實測 place 段結尾 j1~j7 全部 ±0.1 內、與 pick 段起始姿態一致，
    L2 距 0 的中位數 0.18~0.29、p90 <= 0.43。
    """

    def __init__(self, params, log=print):
        self.a = params
        self.log = log
        self.reset()

    def reset(self):
        self.released = False
        self.t_ok = None
        self.done = False

    def update(self, s):
        if self.done:
            return True
        grip = float(s[7])
        if not self.released:
            if grip <= self.a.grip_open_rad:      # 張開 = 物件放掉了
                self.released = True
                self.log(f"[place] 夾爪張開放掉物件 grip={grip:.2f}，等手臂收回打直 …")
            return False
        dist = float(np.linalg.norm(s[:7]))       # 距 home（七關節全 0）的 L2
        if grip < self.a.grip_closed_rad or dist > self.a.home_dist_rad:
            self.t_ok = None                      # 夾爪還沒收合、或手臂還沒回正
            return False
        now = time.time()
        self.t_ok = now if self.t_ok is None else self.t_ok
        if now - self.t_ok >= self.a.confirm_sec:
            self.log(f"[place] 放置完成：手臂已回正（距 home {dist:.2f} rad）、夾爪全合 {grip:.2f}")
            self.done = True
        return self.done

    def describe(self, s):
        """回 (stage, detail, lift_delta=0)，給 action feedback 用。"""
        dist = float(np.linalg.norm(s[:7]))
        if not self.released:
            return STAGE_CARRYING, "搬運中，等夾爪張開放掉物件", 0.0
        if self.t_ok is None:
            return STAGE_RELEASED, f"已放掉，等手臂回正（距 home {dist:.2f}"\
                                   f"/{self.a.home_dist_rad:.2f}）", 0.0
        return STAGE_HOMING, f"已回正，確認中（{time.time() - self.t_ok:.1f}"\
                             f"/{self.a.confirm_sec:.1f}s）", 0.0


# =========================================================================
# RTC 推論排程 + 控制輸出
# =========================================================================
AGGREGATE_FUNCTIONS = {
    "weighted_average": lambda o, n: 0.3 * o + 0.7 * n,
    "latest_only":      lambda o, n: n,
    "average":          lambda o, n: 0.5 * o + 0.5 * n,
    "conservative":     lambda o, n: 0.7 * o + 0.3 * n,
}


class PickPlaceRuntime:
    """推論排程（背景執行緒）+ 每個控制拍的關節輸出。階段決策由呼叫端負責。

    RTC 排程（與 smolvla_client.py 同邏輯）：
      - 全域 timestep：obs 錨定在 max(latest_executed, 0)，chunk[i] 的 timestep = obs_ts + i
      - 新 chunk「整段重建」佇列：重疊 timestep 用 aggregate_fn 融合、<= latest 的丟棄
      - 佇列剩餘比例 <= chunk_threshold 才送觀測（不每拍送圖，省 Jetson 上行頻寬）

    phase 只有三種語義：
      "pick" / "place" → 推論中，佇列有動作就送
      其他（"idle"）   → 完全不推論，凍結在最後一筆指令
                         （= 原 console 版的 menu / HOLD：夾爪停在抓著物件的角度）

    epoch：階段序號。infer 執行緒拿著舊 epoch 回來的 chunk 一律丟棄，避免上一段的動作
    在換段後才落地（ZMQ 往返期間階段可能已經被切走）。
    """

    def __init__(self, io, cams, link, *, actions_per_chunk=50, max_step_rad=0.15,
                 aggregate_fn="weighted_average", chunk_threshold=0.5,
                 execute=False, log=print):
        self.io, self.cams, self.link = io, cams, link
        self.actions_per_chunk = actions_per_chunk
        self.max_step_rad = max_step_rad
        self.aggregate_fn = AGGREGATE_FUNCTIONS[aggregate_fn]
        self.chunk_threshold = chunk_threshold
        self.log = log
        self.period = 1.0 / Cfg.CONTROL_HZ

        self._execute = bool(execute)
        self._lock = threading.Lock()
        self._sched = {"queue": {}, "latest": -1, "chunk_len": 1,
                       "phase": "idle", "task": None, "epoch": 0}
        self._run = True
        # ZMQ REQ socket 非執行緒安全，reset 只能由 infer 執行緒發 → 其他執行緒下旗標
        self._reset_pending = threading.Event()
        self._thread = None

        self.last_cmd = self.obs_state().copy()
        # 左臂 7 關節 + 左夾爪鎖在啟動當下的實測姿勢（模型沒學左臂，不能讓它動）
        self.left_hold = io.state16()[:8].copy()
        self.log(f"[run] 左臂鎖定 θ={np.round(self.left_hold, 3)}")

    # ---------------- 狀態 ----------------
    def obs_state(self):
        """餵模型的 state = 右臂 canonical [8:16]（j1..j7 + 夾爪），與 8 維資料集同序。"""
        return self.io.state16()[Cfg.RIGHT_SLICE]

    @property
    def phase(self):
        with self._lock:
            return self._sched["phase"]

    def set_execute(self, execute):
        """dry-run / 真的送命令。只在階段之間切換，控制迴圈讀到的是切換後的值。"""
        self._execute = bool(execute)

    def set_phase(self, phase, task=None):
        """切換階段：清佇列、重置 timestep、reset server policy。

        pick 與 place 是兩個獨立 episode，action queue 與 server 端 policy 內部狀態
        都不能跨段沿用。
        """
        with self._lock:
            self._sched["phase"], self._sched["task"] = phase, task
            self._sched["queue"], self._sched["latest"], self._sched["chunk_len"] = {}, -1, 1
            self._sched["epoch"] += 1
        if phase in ("pick", "place"):
            self._reset_pending.set()

    # ---------------- 推論執行緒 ----------------
    def start(self):
        self._thread = threading.Thread(target=self._infer_loop, daemon=True)
        self._thread.start()

    def _infer_loop(self):
        while self._run:
            with self._lock:
                phase, task, epoch = (self._sched["phase"], self._sched["task"],
                                      self._sched["epoch"])
                ready = (len(self._sched["queue"]) / max(self._sched["chunk_len"], 1)
                         <= self.chunk_threshold)
                obs_ts = max(self._sched["latest"], 0)
            if phase not in ("pick", "place"):   # idle：完全不推論
                time.sleep(0.05)
                continue
            if self._reset_pending.is_set():
                self._reset_pending.clear()
                try:
                    self.link.reset()           # 新 episode：清 server policy 內部狀態
                except Exception as e:          # noqa: BLE001
                    self.log(f"[zmq] reset error: {e!r}")
            if not ready:
                time.sleep(0.002)
                continue
            state = self.obs_state()
            images = {k: self.cams.get(k) for k in self.cams.keys
                      if self.cams.get(k) is not None}
            try:
                chunk = self.link.get_chunk(state, images, task, self.actions_per_chunk)
            except Exception as e:  # noqa: BLE001  網路打嗝 → 稍候重試，佇列照常排空
                self.log(f"[zmq] error: {e!r}")
                time.sleep(0.2)
                continue
            if not chunk:
                continue
            with self._lock:
                if self._sched["epoch"] != epoch:   # 這段 chunk 屬於上一個階段 → 丟棄
                    continue
                self._sched["chunk_len"] = max(self._sched["chunk_len"], len(chunk))
                current, latest = dict(self._sched["queue"]), self._sched["latest"]
                new_q = {}
                for i, theta in enumerate(chunk):
                    ts = obs_ts + i
                    if ts <= latest:
                        continue
                    new_q[ts] = theta if ts not in current else \
                        self.aggregate_fn(current[ts], theta).astype(np.float32)
                self._sched["queue"] = new_q

    # ---------------- 控制拍 ----------------
    def step(self):
        """一個控制拍：取一步動作 → 限速 → publish。回 (theta_right_8, phase)。

        呼叫端負責節流到 Cfg.CONTROL_HZ（self.period）。
        """
        theta = None
        with self._lock:
            phase = self._sched["phase"]
            if phase in ("pick", "place") and self._sched["queue"]:
                ts = min(self._sched["queue"])      # 下一個未執行（最小全域 timestep）
                theta = self._sched["queue"].pop(ts)
                self._sched["latest"] = ts
        # idle / 佇列空 → hold 最後一筆（夾爪就停在抓著物件的角度）
        if theta is None:
            theta = self.last_cmd
        theta = np.clip(theta, self.last_cmd - self.max_step_rad,
                        self.last_cmd + self.max_step_rad)
        self.last_cmd = theta

        if self._execute:
            # publish 前才組回 canonical 16 維
            self.io.publish_command(np.concatenate([self.left_hold, theta]))
        return theta, phase

    def stop(self):
        self._run = False
