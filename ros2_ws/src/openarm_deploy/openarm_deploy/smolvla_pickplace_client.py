#!/usr/bin/env python3
"""
OpenArm SmolVLA — pick/place 分段互動 client（右臂-only 8 維 ckpt）。

把「一次完整搬運」拆成使用者主導的四個階段：

    選單 ──選任務──▶ PICK ──偵測到夾取完成──▶ HOLD ──使用者按 p──▶ PLACE ──放完──▶ 選單
                       ▲                       │                          │
                       └────────── r 重來 ─────┘◀──────── q 回選單 ───────┘

- 語言指令不再是啟動參數，而是選單選項：任務表直接讀收資料端的 TASKS 登記表
  （openarm_data/common.py），確保部署字串與資料集一字不差。
- HOLD 期間完全停止推論、凍結在最後一筆指令，夾爪維持閉合抓著物件，直到使用者選擇放置。

偵測器（PickDetector / PlaceDetector）、RTC 推論排程與夾爪號誌的說明，見
openarm_deploy/pickplace_core.py 的檔頭——本檔只負責「使用者主導的階段決策」。
同一套核心也給 ROS2 action 版用（pickplace_action_server，一個 goal = 一段），
上層要自動排程走 action 版，這支留給手動除錯。

觸發率補充：pick 以預設值重播 250 個 episode，--confirm-sec=0 時 95~100%；漏判的少數
（Δj4 沒到 0.40，greenpepper 約 5%）按 h 手動強制 HOLD 即可。
place 重播觸發率 92~100%，上限就是「示範結尾真的收在 home 附近」的比例；漏判時按 d 手動完成。

跑在 Jetson 的 ROS2 環境（需 pyzmq）。server 端沿用既有的 smolvla_policy_server.py，不用改：

  # server 端（單機就在本機，跨機則在 GPU 機）
  ros2 run openarm_server smolvla_policy_server --ckpt <8維ckpt> --host 0.0.0.0 --port 5555
  # Jetson（先 dry-run 只印不發）
  source /opt/ros/humble/setup.bash
  ros2 run openarm_deploy smolvla_pickplace_client --server <GPU機IP>:5555
  # 接馬達：加 --execute
"""
import argparse
import sys
import threading
import time

import numpy as np

import rclpy

from openarm_deploy.arm_io import Cfg, USBCameras, OpenArmIO, CameraMonitor
from openarm_deploy.pickplace_core import (
    AGGREGATE_FUNCTIONS, PickDetector, PickPlaceRuntime, PlaceDetector, ZMQLink, load_tasks,
)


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
                    choices=list(AGGREGATE_FUNCTIONS),
                    help="RTC 重疊 timestep 的融合函式（= 官方 AGGREGATE_FUNCTIONS）")
    ap.add_argument("--chunk-threshold", type=float, default=0.5,
                    help="佇列剩餘比例 <= 此值才送新觀測（= 官方 chunk_size_threshold）")
    ap.add_argument("--monitor", action="store_true", help="開 tkinter 視窗即時預覽相機")
    # --- 階段完成偵測閾值（預設值由 250 個 pick episode 實測而來，詳見 pickplace_core 檔頭）---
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

    monitor = CameraMonitor(cams) if args.monitor else None
    link = ZMQLink(args.server)

    # args 的欄位名與 DetectorParams 一致，Detector 直接吃 argparse.Namespace
    rt = PickPlaceRuntime(
        io, cams, link,
        actions_per_chunk=args.actions_per_chunk,
        max_step_rad=args.max_step_rad,
        aggregate_fn=args.aggregate_fn,
        chunk_threshold=args.chunk_threshold,
        execute=args.execute,
    )
    rt.start()

    console = Console()
    pick_det, place_det = PickDetector(args), PlaceDetector(args)
    print(f"[run] agg={args.aggregate_fn} thr={args.chunk_threshold} "
          f"dry-run={not args.execute}  Ctrl-C 結束。")

    # phase: "menu" | "pick" | "hold" | "place"
    #   menu / hold 對 runtime 都是 idle（不推論、凍結最後一筆指令），差別只在使用者介面
    phase = "menu"
    cur_task_name = None
    print_menu(tasks)
    dry_tick = 0
    try:
        while rclpy.ok():
            t0 = time.time()
            s = rt.obs_state()
            cmd = console.take()

            # ---------------- 使用者輸入 ----------------
            if cmd is not None:
                if phase == "menu":
                    if cmd in ("q", "quit", "exit"):
                        break
                    if cmd.isdigit() and 1 <= int(cmd) <= len(tasks):
                        cur_task_name, pick_str, place_str = tasks[int(cmd) - 1]
                        pick_det.reset()
                        rt.set_phase("pick", pick_str)
                        phase = "pick"
                        print(f"\n[PICK] {cur_task_name}：「{pick_str}」")
                        print("       夾取完成會自動 HOLD；h = 立刻 HOLD，q = 放棄回選單")
                    else:
                        print(f"無效輸入 {cmd!r}")
                        print_menu(tasks)
                elif phase == "pick":
                    if cmd == "h":
                        print("[PICK] 手動強制進 HOLD")
                        rt.set_phase("idle")
                        phase = "hold"
                    elif cmd == "q":
                        rt.set_phase("idle")
                        phase = "menu"
                        print_menu(tasks)
                elif phase == "hold":
                    if cmd == "p":
                        _, _, place_str = next(t for t in tasks if t[0] == cur_task_name)
                        place_det.reset()
                        rt.set_phase("place", place_str)
                        phase = "place"
                        print(f"\n[PLACE] {cur_task_name}：「{place_str}」")
                        print("        放完會自動回選單；d = 立刻完成，q = 回選單")
                    elif cmd == "r":
                        _, pick_str, _ = next(t for t in tasks if t[0] == cur_task_name)
                        pick_det.reset()
                        rt.set_phase("pick", pick_str)
                        phase = "pick"
                        print(f"\n[PICK] 重來：「{pick_str}」")
                    elif cmd == "q":
                        rt.set_phase("idle")
                        phase = "menu"
                        print_menu(tasks)
                elif phase == "place":
                    if cmd == "d":
                        print("[PLACE] 手動標記完成")
                        rt.set_phase("idle")
                        phase = "menu"
                        print_menu(tasks)
                    elif cmd == "q":
                        rt.set_phase("idle")
                        phase = "menu"
                        print_menu(tasks)

            # ---------------- 階段完成偵測 ----------------
            if phase == "pick" and not args.no_auto_pick and pick_det.update(s):
                rt.set_phase("idle")
                phase = "hold"
                print("\n[HOLD] 夾爪保持閉合、停止推論，等待指示：")
                print("       p = 放置    r = 重新夾取    q = 回選單")
            elif phase == "place" and place_det.update(s):
                rt.set_phase("idle")
                phase = "menu"
                print_menu(tasks)

            # ---------------- 取一步動作並送出 ----------------
            theta, _ = rt.step()
            if not args.execute:
                dry_tick += 1
                if dry_tick % 10 == 0:   # 20Hz 全印會蓋掉選單，降到 2Hz
                    print(f"[dry:{phase}] θ_right=", np.round(theta, 3))

            dt = rt.period - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        pass
    finally:
        rt.stop()
        console.run = False
        if monitor:
            monitor.stop()
        cams.stop()
        link.close()
        io.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
