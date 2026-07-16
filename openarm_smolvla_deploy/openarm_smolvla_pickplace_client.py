#!/usr/bin/env python3
"""
OpenArm SmolVLA — pick/place 分段互動 client（右臂-only 8 維 ckpt）。

搭配 pick/place 拆段訓練的 ckpt（openarm_3task_right，每個物件有獨立的 pick 句與 place 句），
把「一次完整搬運」拆成使用者主導的四個階段：

    選單 ──選任務──▶ PICK ──偵測到夾取完成──▶ HOLD ──使用者按 p──▶ PLACE ──放完──▶ 選單
                       ▲                       │                          │
                       └────────── r 重來 ─────┘◀──────── q 回選單 ───────┘

- 語言指令不再是啟動參數，而是選單選項：任務表直接讀收資料端的 TASKS 登記表
  （openarm_control/dual_machine/follower_lerobot_common.py），確保部署字串與資料集一字不差。
- 每次階段切換都會 reset server 端 policy 並清空 RTC 佇列——pick 與 place 是兩個獨立
  episode，action queue 不能跨段沿用。
- HOLD 期間完全停止推論、凍結在最後一筆指令，夾爪維持閉合抓著物件，直到使用者選擇放置。

⚠️ 夾爪號誌（follower_gripper_node.py 的 RIGHT_GRIPPER_RANGE_DEG = (0, -60)）：
    **0 rad = 全合，-1.047 rad = 全開——越負越開**，不是直覺的反過來。
    /follower_gripper_state 發的是 XL430 實測角轉 rad，資料集的 state[7] 就是這個值。
    實測語義：靜止/空夾 0.00 ~ -0.06、夾取前張最開 -0.39 ~ -0.84、**夾著物件 -0.16 ~ -0.43**
    （夾不到底是因為物件擋著——這正是「有沒有夾到東西」的判準）。

夾取完成判定（閾值由 yarn/red_can/greenpepper 三個資料集共 250 個 pick episode 量出來）：
  1. 夾爪先張開到 <= --grip-open-rad
  2. 再回收：相對「這一輪張最開的值」回收 >= --grip-close-delta，且沒有回到全合
     （<= --grip-grasp-max）→ 判定夾住物件，錨定 j4 基準
     （用相對回收量而非固定門檻：實測回收量 >= 0.14 rad 是 250/250 集成立，而「張最開」
       最淺 -0.39 與「夾著物件」最深 -0.43 會重疊，固定門檻分不開）
  3. 且 j4 相對「夾住當下」上升 >= --lift-rad（**j4 是抬升關節**：夾住→pick 段結尾
     Δj4 = +0.74 ~ +0.92 rad、同號率 100%；其餘關節 |Δ| <= 0.2 或方向不定）
  4. 以上同時成立持續 --confirm-sec 秒
  以預設值逐格重播 250 個 pick episode：觸發點中位數落在示範 pick 段的 87~91%（= 夾住並
  抬起來之後、示範正要結束處），最早也在 64% 之後，觸發當下夾爪一律在 -0.16 ~ -0.30
  （確實夾著物件），零過早誤判。
  觸發率：--confirm-sec=0 時 95~100%，預設 0.3 秒約再少幾個百分點——那是重播的假象
  （示範 episode 在抬到頂後就結束，持續確認的秒數跑不完；實機上 policy 不會停）。
  真正漏判的是少數「Δj4 沒到 0.40」的示範（greenpepper 約 5%），按 h 手動強制 HOLD 即可。
  夾爪回到全合（夾空了）或重新張開（放掉了）會自動重置，等下一次夾取。

放置完成判定：夾爪張開放掉物件（<= --grip-open-rad）→ **手臂收回接近打直的 home**
（七關節距 0 的 L2 <= --home-dist-rad）且夾爪收回全合（>= --grip-closed-rad），持續
--confirm-sec 秒。
  ⚠️ 不能只看夾爪：放開物件後還有整整三分之一的示範是把手臂收回打直，只等夾爪的話
  會在 episode 的 63~76% 就結束推論、把回正動作剪斷，手臂僵在箱子上方。
  加了 home 條件後觸發點中位數 93~96%（回正跑完）。重播觸發率 92~100%（--confirm-sec=0
  的數字；上限就是「示範結尾真的收在 home 附近」的比例 92~97%，其餘示範本身沒回正）。
  漏判時按 d 手動完成。

跑在 Jetson 的 ROS2 Humble + lerobot 環境（需 pyzmq）。server 端沿用既有的
smolvla_policy_server.py，不用改：

  # GPU 機
  python smolvla_policy_server.py --ckpt <8維ckpt> --host 0.0.0.0 --port 5555
  # Jetson（先 dry-run 只印不發）
  source /opt/ros/humble/setup.bash
  python openarm_smolvla_pickplace_client.py --server <GPU機IP>:5555
  # 接馬達：加 --execute
"""
import argparse
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import cv2

import rclpy

from openarm_io import Cfg, USBCameras, OpenArmIO, CameraMonitor


# =========================================================================
# 任務登記表（唯一真實來源 = 收資料端的 TASKS，避免部署字串與資料集漂移）
# =========================================================================
def load_tasks():
    """回 [(key, pick_str, place_str), ...]；只取有 pick/place 兩句的任務。

    follower_lerobot_common 在 import 時會強制檢查 OPENARM_TASK（收資料時刻意要求每次明講
    收哪個任務）。這裡是部署端、任務由選單選，所以先塞一個合法值讓 import 過，_ACTIVE_TASK
    的結果我們不用。
    """
    root = Path(__file__).resolve().parents[1] / "openarm_control" / "dual_machine"
    if not (root / "follower_lerobot_common.py").exists():
        raise SystemExit(
            f"\n✗ 找不到任務登記表 {root / 'follower_lerobot_common.py'}\n"
            f"  這支 client 從收資料端的 TASKS 讀語言指令（確保與資料集一字不差）。\n"
            f"  請從 repo 根目錄跑，或確認容器有掛整個 repo。\n")
    sys.path.insert(0, str(root))
    os.environ.setdefault("OPENARM_TASK", "yarn")  # 只為讓 import 通過；選單不用它
    from follower_lerobot_common import TASKS

    out = [(k, t["pick"], t["place"]) for k, t in TASKS.items()
           if "pick" in t and "place" in t]
    if not out:
        raise SystemExit("✗ TASKS 裡沒有任何帶 pick/place 兩句的任務。")
    return out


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
        resp = self._rpc({"cmd": "chunk", "state": state, "images": jpg, "task": task, "n": int(n)})
        out = [np.asarray(a, np.float32).reshape(-1) for a in resp["chunk"]]
        if out and out[0].size != 8:
            raise RuntimeError(
                f"server 回傳 action {out[0].size} 維，這支 client 只支援右臂-only 8 維 ckpt——"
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

    def __init__(self, args):
        self.a = args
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
                print(f"[pick] 夾住物件：grip={grip:.2f}（最開 {self.g_open:.2f}），"
                      f"抬升基準 j4={lift_j:.2f}")
            elif grip > self.a.grip_grasp_max:    # 回到全合 = 夾空了 → 等下一次張開
                self.g_open = None
            return False

        # ---- 已夾住：確認沒鬆手，等抬升 ----
        if grip > self.a.grip_grasp_max:          # 全合 = 物件掉了/夾空
            print(f"[pick] 夾爪回到全合 grip={grip:.2f}（沒夾到？），重置偵測")
            self.reset()
            return False
        if grip <= self.a.grip_open_rad:          # 又張開 = 放掉了
            print(f"[pick] 夾爪重新張開 grip={grip:.2f}，重置偵測")
            self.reset()
            self.g_open = grip
            return False
        if lift_j - self.base < self.a.lift_rad:  # 夾著但還沒抬夠
            self.t_ok = None
            return False
        now = time.time()
        self.t_ok = now if self.t_ok is None else self.t_ok
        if now - self.t_ok >= self.a.confirm_sec:
            print(f"[pick] 夾取完成：grip={grip:.2f} 抬升 Δj4=+{lift_j - self.base:.2f} rad")
            self.done = True
        return self.done


class PlaceDetector:
    """夾爪張開放掉物件 → 手臂收回接近打直的 home 姿態 → 放置完成。

    ⚠️ 完成點必須等到「手臂回正」，不能只看夾爪：示範 place 段在放開物件後還有整整
    三分之一是把手臂收回打直（實測夾爪收回全合只在 episode 的 63~76% 處，就結束推論
    等於把回正動作剪斷，手臂會僵在箱子上方）。
    home = 七關節全 0：實測 place 段結尾 j1~j7 全部 ±0.1 內、與 pick 段起始姿態一致，
    L2 距 0 的中位數 0.18~0.29、p90 <= 0.43。
    """

    def __init__(self, args):
        self.a = args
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
                print(f"[place] 夾爪張開放掉物件 grip={grip:.2f}，等手臂收回打直 …")
            return False
        dist = float(np.linalg.norm(s[:7]))       # 距 home（七關節全 0）的 L2
        if grip < self.a.grip_closed_rad or dist > self.a.home_dist_rad:
            self.t_ok = None                      # 夾爪還沒收合、或手臂還沒回正
            return False
        now = time.time()
        self.t_ok = now if self.t_ok is None else self.t_ok
        if now - self.t_ok >= self.a.confirm_sec:
            print(f"[place] 放置完成：手臂已回正（距 home {dist:.2f} rad）、夾爪全合 {grip:.2f}")
            self.done = True
        return self.done


# =========================================================================
# 主控台輸入（背景執行緒；控制迴圈只 poll 不阻塞）
# =========================================================================
class Console:
    def __init__(self):
        self._line = None
        self._lock = threading.Lock()
        self.run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.run:
            try:
                line = sys.stdin.readline()
            except Exception:  # noqa: BLE001
                break
            if not line:       # stdin 關了（nohup / pipe）→ 之後全靠自動偵測
                break
            with self._lock:
                self._line = line.strip().lower()

    def take(self):
        """取出一筆輸入（沒有就 None）。"""
        with self._lock:
            line, self._line = self._line, None
        return line


def print_menu(tasks):
    print("\n================ 任務選單 ================")
    for i, (key, pick, _) in enumerate(tasks, 1):
        print(f"  {i}) {key:<12} {pick}")
    print("  q) 離開")
    print("選擇任務編號 > ", end="", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", required=True, help="ZMQ policy server host:port")
    ap.add_argument("--execute", action="store_true",
                    help="真的發 /arm_command + /gripper_command（預設 dry-run）")
    ap.add_argument("--actions-per-chunk", type=int, default=50)
    ap.add_argument("--max-step-rad", type=float, default=0.15,
                    help="安全：單步每關節相對上一筆指令的最大變化（rad）")
    ap.add_argument("--aggregate-fn", default="weighted_average",
                    choices=["weighted_average", "latest_only", "average", "conservative"],
                    help="RTC 重疊 timestep 的融合函式（= 官方 AGGREGATE_FUNCTIONS）")
    ap.add_argument("--chunk-threshold", type=float, default=0.5,
                    help="佇列剩餘比例 <= 此值才送新觀測（= 官方 chunk_size_threshold）")
    ap.add_argument("--monitor", action="store_true", help="開 tkinter 視窗即時預覽相機")
    # --- 階段完成偵測閾值（預設值由 250 個 pick episode 實測而來，詳見檔頭）---
    # 夾爪號誌：0 rad = 全合，-1.047 rad = 全開（越負越開）
    ap.add_argument("--grip-open-rad", type=float, default=-0.30,
                    help="夾爪視為「張開」的門檻（實測夾取前張最開 -0.39 ~ -0.84）")
    ap.add_argument("--grip-close-delta", type=float, default=0.10,
                    help="相對「張最開」回收多少才算夾住（實測回收量 >= 0.14，250/250 集）")
    ap.add_argument("--grip-grasp-max", type=float, default=-0.10,
                    help="夾住物件的閉合上限：比這更合 = 夾空了"
                         "（實測夾著物件 -0.16 ~ -0.43，空夾/靜止 0.00 ~ -0.06）")
    ap.add_argument("--grip-closed-rad", type=float, default=-0.08,
                    help="夾爪視為「收回全合」的門檻（place 段結尾回到 0.00 左右）")
    ap.add_argument("--home-dist-rad", type=float, default=0.50,
                    help="放置完成要求手臂回到接近打直的 home（七關節距 0 的 L2 <= 此值）。"
                         "實測 place 段結尾 L2 中位 0.18~0.29、p90 <= 0.43")
    ap.add_argument("--lift-rad", type=float, default=0.40,
                    help="j4 相對夾住當下的抬升量門檻（實測 Δj4 = +0.74 ~ +0.92、同號率 100%%）")
    ap.add_argument("--confirm-sec", type=float, default=0.3,
                    help="完成條件需連續成立的秒數（濾掉瞬時抖動）")
    ap.add_argument("--no-auto-pick", action="store_true",
                    help="關掉夾取自動偵測，只能按 h 手動進 HOLD")
    args = ap.parse_args()

    tasks = load_tasks()

    rclpy.init()
    io = OpenArmIO("openarm_smolvla_pickplace_client")
    cams = USBCameras(Cfg.RIGHT_CAM_KEYS)
    threading.Thread(target=rclpy.spin, args=(io,), daemon=True).start()

    missing = [k for k in Cfg.RIGHT_CAM_KEYS if k not in cams.keys]
    if missing:
        print(f"[ERR] 缺相機 {missing}（ckpt 需要 {Cfg.RIGHT_CAM_KEYS}），結束。")
        return
    print("[wait] 等 /follower_*_state + /follower_gripper_state 與相機 …")
    while rclpy.ok() and not (io.ready()
                              and all(cams.get(k) is not None for k in cams.keys)):
        time.sleep(0.1)

    def obs_state():
        """餵模型的 state = 右臂 canonical [8:16]（j1..j7 + 夾爪），與 8 維資料集同序。"""
        return io.state16()[Cfg.RIGHT_SLICE]

    monitor = CameraMonitor(cams) if args.monitor else None
    link = ZMQLink(args.server)

    # =====================================================================
    # RTC 排程（與 openarm_zmq_ros2_client.py 同邏輯）
    #  - 全域 timestep：obs 錨定在 max(latest_executed, 0)，chunk[i] 的 timestep = obs_ts + i
    #  - 新 chunk「整段重建」佇列：重疊 timestep 用 aggregate_fn 融合、<= latest 的丟棄
    #  - 佇列剩餘比例 <= chunk_threshold 才送觀測（不每拍送圖，省 Jetson 上行頻寬）
    # 與該檔的差別：多了 phase/task——只有 PICK/PLACE 階段才推論，且換段時整個排程歸零。
    # =====================================================================
    AGG = {
        "weighted_average": lambda o, n: 0.3 * o + 0.7 * n,
        "latest_only":      lambda o, n: n,
        "average":          lambda o, n: 0.5 * o + 0.5 * n,
        "conservative":     lambda o, n: 0.7 * o + 0.3 * n,
    }
    aggregate_fn = AGG[args.aggregate_fn]

    # phase: "menu" | "pick" | "hold" | "place"；task = 現在要送給 server 的語言指令
    # epoch：階段序號。infer 執行緒拿著舊 epoch 回來的 chunk 一律丟棄，避免上一段的
    # 動作在換段後才落地（ZMQ 往返期間使用者可能已經按了 p/r/q）。
    sched = {"queue": {}, "latest": -1, "chunk_len": 1, "run": True,
             "phase": "menu", "task": None, "epoch": 0}
    lock = threading.Lock()
    period = 1.0 / Cfg.CONTROL_HZ

    # ZMQ REQ socket 非執行緒安全，reset 只能由 infer 執行緒發 → 主執行緒下旗標
    link_reset_pending = threading.Event()

    def set_phase(phase, task=None):
        """切換階段：清佇列、重置 timestep、reset server policy。"""
        with lock:
            sched["phase"], sched["task"] = phase, task
            sched["queue"], sched["latest"], sched["chunk_len"] = {}, -1, 1
            sched["epoch"] += 1
        if phase in ("pick", "place"):
            link_reset_pending.set()

    def infer_loop():
        while sched["run"] and rclpy.ok():
            with lock:
                phase, task, epoch = sched["phase"], sched["task"], sched["epoch"]
                ready = len(sched["queue"]) / max(sched["chunk_len"], 1) <= args.chunk_threshold
                obs_ts = max(sched["latest"], 0)
            if phase not in ("pick", "place"):   # 選單 / HOLD：完全不推論
                time.sleep(0.05)
                continue
            if link_reset_pending.is_set():
                link_reset_pending.clear()
                try:
                    link.reset()                # 新 episode：清 server policy 內部狀態
                except Exception as e:          # noqa: BLE001
                    print("[zmq] reset error:", repr(e))
            if not ready:
                time.sleep(0.002)
                continue
            state = obs_state()
            images = {k: cams.get(k) for k in cams.keys if cams.get(k) is not None}
            try:
                chunk = link.get_chunk(state, images, task, args.actions_per_chunk)
            except Exception as e:  # noqa: BLE001  網路打嗝 → 稍候重試，佇列照常排空
                print("[zmq] error:", repr(e))
                time.sleep(0.2)
                continue
            if not chunk:
                continue
            with lock:
                if sched["epoch"] != epoch:     # 這段 chunk 屬於上一個階段 → 丟棄
                    continue
                sched["chunk_len"] = max(sched["chunk_len"], len(chunk))
                current, latest = dict(sched["queue"]), sched["latest"]
                new_q = {}
                for i, theta in enumerate(chunk):
                    ts = obs_ts + i
                    if ts <= latest:
                        continue
                    new_q[ts] = theta if ts not in current else \
                        aggregate_fn(current[ts], theta).astype(np.float32)
                sched["queue"] = new_q

    threading.Thread(target=infer_loop, daemon=True).start()

    console = Console()
    pick_det, place_det = PickDetector(args), PlaceDetector(args)
    last_cmd = obs_state().copy()
    # 左臂 7 關節 + 左夾爪鎖在啟動當下的實測姿勢（模型沒學左臂，不能讓它動）
    left_hold = io.state16()[:8].copy()
    print("[run] 左臂鎖定 θ=", np.round(left_hold, 3))
    print(f"[run] agg={args.aggregate_fn} thr={args.chunk_threshold} "
          f"dry-run={not args.execute}  Ctrl-C 結束。")

    cur_task_name = None
    print_menu(tasks)
    dry_tick = 0
    try:
        while rclpy.ok():
            t0 = time.time()
            with lock:
                phase = sched["phase"]
            s = obs_state()
            cmd = console.take()

            # ---------------- 使用者輸入 ----------------
            if cmd is not None:
                if phase == "menu":
                    if cmd in ("q", "quit", "exit"):
                        break
                    if cmd.isdigit() and 1 <= int(cmd) <= len(tasks):
                        cur_task_name, pick_str, place_str = tasks[int(cmd) - 1]
                        pick_det.reset()
                        set_phase("pick", pick_str)
                        print(f"\n[PICK] {cur_task_name}：「{pick_str}」")
                        print("       夾取完成會自動 HOLD；h = 立刻 HOLD，q = 放棄回選單")
                    else:
                        print(f"無效輸入 {cmd!r}")
                        print_menu(tasks)
                elif phase == "pick":
                    if cmd == "h":
                        print("[PICK] 手動強制進 HOLD")
                        set_phase("hold")
                    elif cmd == "q":
                        set_phase("menu")
                        print_menu(tasks)
                elif phase == "hold":
                    if cmd == "p":
                        _, _, place_str = next(t for t in tasks if t[0] == cur_task_name)
                        place_det.reset()
                        set_phase("place", place_str)
                        print(f"\n[PLACE] {cur_task_name}：「{place_str}」")
                        print("        放完會自動回選單；d = 立刻完成，q = 回選單")
                    elif cmd == "r":
                        _, pick_str, _ = next(t for t in tasks if t[0] == cur_task_name)
                        pick_det.reset()
                        set_phase("pick", pick_str)
                        print(f"\n[PICK] 重來：「{pick_str}」")
                    elif cmd == "q":
                        set_phase("menu")
                        print_menu(tasks)
                elif phase == "place":
                    if cmd == "d":
                        print("[PLACE] 手動標記完成")
                        set_phase("menu")
                        print_menu(tasks)
                    elif cmd == "q":
                        set_phase("menu")
                        print_menu(tasks)
                with lock:
                    phase = sched["phase"]

            # ---------------- 階段完成偵測 ----------------
            if phase == "pick" and not args.no_auto_pick and pick_det.update(s):
                set_phase("hold")
                phase = "hold"
                print("\n[HOLD] 夾爪保持閉合、停止推論，等待指示：")
                print("       p = 放置    r = 重新夾取    q = 回選單")
            elif phase == "place" and place_det.update(s):
                set_phase("menu")
                phase = "menu"
                print_menu(tasks)

            # ---------------- 取一步動作 ----------------
            theta = None
            if phase in ("pick", "place"):
                with lock:
                    if sched["queue"]:
                        ts = min(sched["queue"])      # 下一個未執行（最小全域 timestep）
                        theta = sched["queue"].pop(ts)
                        sched["latest"] = ts
            # 選單 / HOLD / 佇列空 → hold 最後一筆（HOLD 時夾爪就停在抓著物件的角度）
            if theta is None:
                theta = last_cmd
            theta = np.clip(theta, last_cmd - args.max_step_rad, last_cmd + args.max_step_rad)
            last_cmd = theta

            out16 = np.concatenate([left_hold, theta])   # publish 前才組回 canonical 16 維
            if args.execute:
                io.publish_command(out16)
            else:
                dry_tick += 1
                if dry_tick % 10 == 0:   # 20Hz 全印會蓋掉選單，降到 2Hz
                    print(f"[dry:{phase}] θ_right=", np.round(theta, 3))

            dt = period - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        pass
    finally:
        sched["run"] = False
        console.run = False
        if monitor:
            monitor.stop()
        cams.stop()
        link.close()
        io.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
