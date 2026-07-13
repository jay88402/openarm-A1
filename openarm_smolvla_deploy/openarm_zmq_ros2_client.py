#!/usr/bin/env python3
"""
方案 B — OpenArm ZMQ client × ROS2 bridge（Jetson 友善；控制邏輯與方案 C 的 RTC 一致）。

- 傳輸：ZMQ REQ/REP（pyzmq，Jetson/ARM wheel 好裝、持久 socket）。影像 JPEG 壓縮省上行頻寬。
- 控制策略：**與方案 C 完全一致的 RTC chunk-blending**（client 端佇列、全域 timestep、
  只在佇列剩餘 ≤ 門檻才送觀測→不每拍送圖、重疊 timestep 用 aggregate_fn 融合）。
- 控制介面：rclpy 直接接 ROS2 bridge（讀 /follower_*_state + /follower_gripper_state、
  發 /arm_command + /gripper_command）。共用 openarm_io.py。
- 與 C 的差別：傳輸 ZMQ（非 gRPC）；timestep 由 client 端錨定（server 只回裸 chunk）；
  無 must_go（自寫 server 不做相似度過濾，每次請求必回 chunk）。

跑在 Jetson 的 ROS2 Humble + lerobot 環境，需 pyzmq + torch(CPU 即可，用來反序列化 numpy)：
  pip install pyzmq
  source /opt/ros/humble/setup.bash
  # 先 dry-run：
  python openarm_zmq_ros2_client.py --server <GPU機IP>:5555 \
      --task "stack the red cube on the blue cube"
  # 接馬達：加 --execute
"""
import argparse
import threading
import time

import numpy as np
import cv2

import rclpy

# 共用控制介面（ROS2 bridge：/arm_command + /gripper_command）+ USB 相機 + canonical 16 維
from openarm_io import Cfg, USBCameras, OpenArmIO, CameraMonitor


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
        self._rpc({"cmd": "reset"})  # 清 server policy 內部狀態
        print(f"[zmq] 已連線 tcp://{server}，policy 已 reset")

    def _rpc(self, obj):
        import pickle  # nosec
        self.sock.send(pickle.dumps(obj))
        resp = pickle.loads(self.sock.recv())  # nosec
        if not resp.get("ok"):
            raise RuntimeError("server: " + str(resp.get("error")))
        return resp

    def get_chunk(self, state16, images, task, n):
        """送觀測 → 取 action chunk（list[np.float32(16,)]）。影像 JPEG 壓縮。"""
        jpg = {}
        for k, img in images.items():
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                jpg[k] = buf.tobytes()
        resp = self._rpc({"cmd": "chunk", "state": state16, "images": jpg, "task": task, "n": int(n)})
        return [np.asarray(a, np.float32).reshape(-1)[:16] for a in resp["chunk"]]

    def close(self):
        self.sock.close(0)
        self.ctx.term()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", required=True, help="ZMQ policy server host:port")
    ap.add_argument("--task", required=True, help="語言指令（與訓練資料一致）")
    ap.add_argument("--execute", action="store_true",
                    help="真的發 /arm_command + /gripper_command（預設 dry-run）")
    ap.add_argument("--actions-per-chunk", type=int, default=50)
    ap.add_argument("--max-step-rad", type=float, default=0.15)
    ap.add_argument("--aggregate-fn", default="weighted_average",
                    choices=["weighted_average", "latest_only", "average", "conservative"],
                    help="RTC 重疊 timestep 的融合函式（= 官方 AGGREGATE_FUNCTIONS）")
    ap.add_argument("--chunk-threshold", type=float, default=0.5,
                    help="佇列剩餘比例 ≤ 此值才送新觀測（= 官方 chunk_size_threshold）")
    ap.add_argument("--monitor", action="store_true",
                    help="開 tkinter 視窗即時預覽三路相機（確認視野/左右對應）")
    args = ap.parse_args()

    rclpy.init()
    io = OpenArmIO("openarm_zmq_client")
    cams = USBCameras()
    threading.Thread(target=rclpy.spin, args=(io,), daemon=True).start()

    print("[wait] 等 /follower_*_state + /follower_gripper_state 與相機 …")
    while rclpy.ok() and not (io.ready()
                              and all(cams.get(k) is not None for k in cams.keys)):
        time.sleep(0.1)
    if not cams.keys:
        print("[ERR] 無相機，結束。")
        return
    monitor = CameraMonitor(cams) if args.monitor else None

    link = ZMQLink(args.server)

    # =====================================================================
    # RTC 排程（與 openarm_grpc_ros2_client.py 同邏輯；移植官方 _aggregate_action_queues）
    #  - 全域 timestep：obs 錨定在 max(latest_executed, 0)，chunk[i] 的 timestep = obs_ts + i
    #  - 新 chunk「整段重建」佇列：重疊 timestep 用 aggregate_fn 融合、<= latest 的丟棄
    #  - 佇列剩餘比例 ≤ chunk_threshold 才送觀測（不每拍送圖，省 Jetson 上行頻寬）
    # =====================================================================
    AGG = {
        "weighted_average": lambda o, n: 0.3 * o + 0.7 * n,
        "latest_only":      lambda o, n: n,
        "average":          lambda o, n: 0.5 * o + 0.5 * n,
        "conservative":     lambda o, n: 0.7 * o + 0.3 * n,
    }
    aggregate_fn = AGG[args.aggregate_fn]

    sched = {"queue": {}, "latest": -1, "chunk_len": 1, "run": True}  # queue: ts -> theta(np16)
    lock = threading.Lock()
    period = 1.0 / Cfg.CONTROL_HZ

    def aggregate(incoming):
        """新佇列只由 incoming 重建；重疊 timestep 融合，<= latest 的丟棄。"""
        with lock:
            current, latest = dict(sched["queue"]), sched["latest"]
        new_q = {}
        for ts, theta in incoming:
            if ts <= latest:
                continue
            new_q[ts] = theta if ts not in current else \
                aggregate_fn(current[ts], theta).astype(np.float32)
        with lock:
            sched["queue"] = new_q

    def infer_loop():
        while sched["run"] and rclpy.ok():
            with lock:
                ready = len(sched["queue"]) / max(sched["chunk_len"], 1) <= args.chunk_threshold
                obs_ts = max(sched["latest"], 0)
            if not ready:
                time.sleep(0.002)
                continue
            state = io.state16()
            images = {k: cams.get(k) for k in cams.keys if cams.get(k) is not None}
            try:
                chunk = link.get_chunk(state, images, args.task, args.actions_per_chunk)
            except Exception as e:  # noqa: BLE001  Jetson 網路打嗝 → 稍候重試，佇列照常排空
                print("[zmq] error:", repr(e))
                time.sleep(0.2)
                continue
            if chunk:
                with lock:
                    sched["chunk_len"] = max(sched["chunk_len"], len(chunk))
                aggregate([(obs_ts + i, chunk[i]) for i in range(len(chunk))])

    threading.Thread(target=infer_loop, daemon=True).start()
    print(f"[run] RTC 控制迴圈開始。agg={args.aggregate_fn} thr={args.chunk_threshold} "
          f"dry-run={not args.execute}  Ctrl-C 結束。")

    last_cmd = io.state16().copy()
    try:
        while rclpy.ok():
            t0 = time.time()
            theta = None
            with lock:
                if sched["queue"]:
                    ts = min(sched["queue"])          # 下一個未執行（最小全域 timestep）
                    theta = sched["queue"].pop(ts)
                    sched["latest"] = ts
            if theta is None:
                theta = last_cmd                       # 佇列空 → hold
            theta = np.clip(theta, last_cmd - args.max_step_rad, last_cmd + args.max_step_rad)
            last_cmd = theta
            if args.execute:
                io.publish_command(theta)
            else:
                print("[dry] θ=", np.round(theta, 3))
            dt = period - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        pass
    finally:
        sched["run"] = False
        if monitor:
            monitor.stop()
        cams.stop()
        link.close()
        io.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
