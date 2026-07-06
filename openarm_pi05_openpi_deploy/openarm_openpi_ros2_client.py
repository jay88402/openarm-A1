#!/usr/bin/env python3
"""OpenArm openpi client × ROS2 bridge —— 改造自 openarm_smolvla_deploy/openarm_zmq_ros2_client.py。

差別只有「傳輸層」：把自寫的 ZMQ+pickle 換成 openpi 官方 websocket（openpi_client）。
控制策略（RTC chunk-blending）、ROS2 介面（openarm_io）、相機、安全 clip 全部沿用，未改。

- 傳輸：openpi_client.WebsocketClientPolicy（msgpack-numpy over websocket）。
  影像在 client 端先 resize_with_pad 到 224×224 uint8 再送，省 Jetson 上行頻寬。
- server：openpi_openarm_server.py（openpi WebsocketPolicyServer + pi05_openarm_lora）。
- 觀測格式（openpi 推論端，未經 repack）：
    {"state": np16, "images": {"cam_high","cam_left_wrist","cam_right_wrist"}, "prompt": task}
  server 回 {"actions": (horizon,16)}，已是反正規化 + delta 加回的絕對角 θ。

環境（client 端 / Jetson）：
  pip install openpi-client   # openpi/packages/openpi-client，輕量（websockets+msgpack+numpy+pillow）
  source /opt/ros/humble/setup.bash
  # dry-run：
  python openarm_openpi_ros2_client.py --server <GPU機IP>:8000 \
      --task "pick up the green pepper and place it in the black basket"
  # 接馬達：加 --execute
"""
import argparse
import sys
import threading
import time
from pathlib import Path

import numpy as np

import rclpy

from openpi_client import image_tools
from openpi_client import websocket_client_policy

# 共用控制介面（ROS2 bridge：/arm_command + /gripper_command）+ USB 相機 + canonical 16 維
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "openarm_smolvla_deploy"))
from openarm_io import Cfg, USBCameras, OpenArmIO  # noqa: E402

# openarm 相機鍵 → openpi 相機鍵（與 openarm_policy.py / repack 完全一致）
CAM_TO_OPENPI = {
    "side": "cam_high",
    "left_gripper": "cam_left_wrist",
    "right_gripper": "cam_right_wrist",
}


class OpenpiLink:
    """openpi websocket 連線，介面對齊舊 ZMQLink.get_chunk（回 list[np.float32(16,)]）。"""

    def __init__(self, server, resize=224):
        host, _, port = server.partition(":")
        self.client = websocket_client_policy.WebsocketClientPolicy(host=host, port=int(port))
        self.resize = resize
        print(f"[openpi] 已連線 {server}；server metadata:", self.client.get_server_metadata())

    def get_chunk(self, state16, images, task, n):
        obs_imgs = {}
        for cam_key, img in images.items():
            openpi_key = CAM_TO_OPENPI.get(cam_key)
            if openpi_key is None:
                continue
            # resize_with_pad → (224,224,3) uint8，保持長寬比補邊（與訓練前處理一致）
            obs_imgs[openpi_key] = image_tools.resize_with_pad(img, self.resize, self.resize)
        obs = {
            "state": np.asarray(state16, np.float32),
            "images": obs_imgs,
            "prompt": task,
        }
        result = self.client.infer(obs)
        actions = np.asarray(result["actions"], np.float32)  # (horizon,16)
        if actions.ndim == 1:
            actions = actions[None, :]
        actions = actions[:n, :16]
        return [actions[i].reshape(-1)[:16] for i in range(actions.shape[0])]

    def close(self):
        pass  # websocket client 無需顯式關閉


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", required=True, help="openpi websocket server host:port（如 192.168.0.10:8000）")
    ap.add_argument("--task", required=True, help="語言指令（要與訓練資料 task 一致）")
    ap.add_argument("--execute", action="store_true",
                    help="真的發 /arm_command + /gripper_command（預設 dry-run）")
    ap.add_argument("--actions-per-chunk", type=int, default=50)
    ap.add_argument("--max-step-rad", type=float, default=0.15)
    ap.add_argument("--aggregate-fn", default="weighted_average",
                    choices=["weighted_average", "latest_only", "average", "conservative"])
    ap.add_argument("--chunk-threshold", type=float, default=0.5)
    args = ap.parse_args()

    rclpy.init()
    io = OpenArmIO("openarm_openpi_client")
    cams = USBCameras()
    threading.Thread(target=rclpy.spin, args=(io,), daemon=True).start()

    print("[wait] 等 /follower_*_state + /follower_gripper_state 與相機 …")
    while rclpy.ok() and not (io.ready()
                              and all(cams.get(k) is not None for k in cams.keys)):
        time.sleep(0.1)
    if not cams.keys:
        print("[ERR] 無相機，結束。")
        return

    link = OpenpiLink(args.server)

    # ===== RTC 排程（與 openarm_zmq_ros2_client.py 同邏輯，未改）=====
    AGG = {
        "weighted_average": lambda o, n: 0.3 * o + 0.7 * n,
        "latest_only":      lambda o, n: n,
        "average":          lambda o, n: 0.5 * o + 0.5 * n,
        "conservative":     lambda o, n: 0.7 * o + 0.3 * n,
    }
    aggregate_fn = AGG[args.aggregate_fn]

    sched = {"queue": {}, "latest": -1, "chunk_len": 1, "run": True}
    lock = threading.Lock()
    period = 1.0 / Cfg.CONTROL_HZ

    def aggregate(incoming):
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
            except Exception as e:  # noqa: BLE001
                print("[openpi] error:", repr(e))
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
                    ts = min(sched["queue"])
                    theta = sched["queue"].pop(ts)
                    sched["latest"] = ts
            if theta is None:
                theta = last_cmd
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
        cams.stop()
        link.close()
        io.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
