#!/usr/bin/env python3
"""
方案 C — OpenArm raw gRPC client × ROS2 bridge（不走 LeRobot Robot 抽象）。

- 傳輸：官方協定。直接用 LeRobot 的 gRPC stub 跟 `lerobot.async_inference.policy_server` 對話
  （Ready → SendPolicyInstructions → 串流 SendObservations → 輪詢 GetActions）。
- 控制介面：用 rclpy 直接接 ROS2 bridge —— 讀 /follower_*_state + /follower_gripper_state、
  發 /arm_command(14臂) + /gripper_command(2夾爪)。共用 openarm_io.py。
- 直接解讀伺服器回傳的 action chunk（list[TimedAction]），自己排程後丟控制介面。

跑在 lerobot310（py3.10），需 grpcio + torch（解析 chunk 的 tensor）：
  conda activate lerobot310 && pip install grpcio
  source /opt/ros/humble/setup.bash
  # 先 dry-run：
  ros2 run openarm_deploy smolvla_grpc_client --server 127.0.0.1:8080 \
      --ckpt ~/ckpt/openarm_smolvla/checkpoints/last/pretrained_model \
      --task "stack the red cube on the blue cube"
  # 接馬達：加 --execute

注意：--ckpt 是「伺服器要載入的 pretrained 路徑」，由 client 透過 RemotePolicyConfig 傳給 server，
       故該路徑需是「伺服器那台」看得到的位置（同機或共享/相同路徑）。
"""
import argparse
import threading
import time

import numpy as np

import rclpy

# 共用控制介面（ROS2 bridge：/arm_command + /gripper_command）+ USB 相機 + canonical 16 維
from openarm_deploy.arm_io import Cfg, USBCameras, OpenArmIO


# =========================================================================
# Raw gRPC client（官方協定）
# =========================================================================
class PolicyServerLink:
    def __init__(self, server, ckpt, device, actions_per_chunk, fps):
        import grpc
        from lerobot.transport import services_pb2, services_pb2_grpc
        from lerobot.transport.utils import grpc_channel_options
        from lerobot.datasets.utils import hw_to_dataset_features
        from lerobot.utils.constants import OBS_STR
        from lerobot.async_inference.helpers import RemotePolicyConfig

        self.pb = services_pb2
        self.send_bytes_in_chunks = __import__(
            "lerobot.transport.utils", fromlist=["send_bytes_in_chunks"]).send_bytes_in_chunks

        # observation_features：16 個 state float（canonical 序）+ 3 台相機 (H,W,3)
        obs_feats = {name: float for name in Cfg.STATE_NAMES}
        for k in Cfg.CAM_KEYS:
            obs_feats[k] = (Cfg.IMG_H, Cfg.IMG_W, 3)
        lerobot_features = hw_to_dataset_features(obs_feats, OBS_STR, use_video=False)

        env_dt = 1.0 / fps
        self.channel = grpc.insecure_channel(
            server, grpc_channel_options(initial_backoff=f"{env_dt:.4f}s"))
        self.stub = services_pb2_grpc.AsyncInferenceStub(self.channel)

        # 握手：Ready → SendPolicyInstructions（指定 server 載入哪顆 policy）
        self.stub.Ready(self.pb.Empty())
        spec = RemotePolicyConfig(
            policy_type="smolvla",
            pretrained_name_or_path=ckpt,
            lerobot_features=lerobot_features,
            actions_per_chunk=actions_per_chunk,
            device=device,
        )
        import pickle  # nosec
        self.stub.SendPolicyInstructions(self.pb.PolicySetup(data=pickle.dumps(spec)))
        print(f"[grpc] 已連線 {server}，policy=smolvla，ckpt={ckpt}")

    def send_obs(self, raw_obs, timestep, must_go):
        """串流送一筆觀測（帶全域 timestep + must_go，RTC 用）。"""
        import pickle  # nosec
        from lerobot.async_inference.helpers import TimedObservation
        obs = TimedObservation(timestamp=time.time(), timestep=int(timestep),
                               observation=raw_obs, must_go=bool(must_go))
        it = self.send_bytes_in_chunks(pickle.dumps(obs), self.pb.Observation, silent=True)
        self.stub.SendObservations(it)

    def get_actions(self):
        """輪詢一個 chunk → list[(timestep:int, theta:np.float32(16,))]，無則 None。"""
        import pickle  # nosec
        resp = self.stub.GetActions(self.pb.Empty())
        if len(resp.data) == 0:
            return None
        timed = pickle.loads(resp.data)  # nosec  list[TimedAction]
        return [(int(ta.get_timestep()),
                 ta.get_action().detach().cpu().numpy().astype(np.float32).reshape(-1)[:16])
                for ta in timed]

    def close(self):
        self.channel.close()


# =========================================================================
# 主流程
# =========================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", required=True, help="policy server host:port")
    ap.add_argument("--ckpt", required=True, help="伺服器要載入的 SmolVLA pretrained 路徑")
    ap.add_argument("--task", required=True, help="語言指令（與訓練資料一致）")
    ap.add_argument("--execute", action="store_true",
                    help="真的發 /arm_command + /gripper_command（預設 dry-run）")
    ap.add_argument("--device", default="cuda", help="伺服器端推論裝置")
    ap.add_argument("--actions-per-chunk", type=int, default=50)
    ap.add_argument("--max-step-rad", type=float, default=0.15)
    ap.add_argument("--aggregate-fn", default="weighted_average",
                    choices=["weighted_average", "latest_only", "average", "conservative"],
                    help="RTC 重疊 timestep 的融合函式（= 官方 AGGREGATE_FUNCTIONS）")
    ap.add_argument("--chunk-threshold", type=float, default=0.5,
                    help="佇列剩餘比例 ≤ 此值才送新觀測（= 官方 chunk_size_threshold）")
    args = ap.parse_args()

    rclpy.init()
    io = OpenArmIO()
    cams = USBCameras()
    threading.Thread(target=rclpy.spin, args=(io,), daemon=True).start()

    print("[wait] 等 /follower_*_state 與相機 …")
    while rclpy.ok() and not (io.ready()
                              and all(cams.get(k) is not None for k in cams.keys)):
        time.sleep(0.1)
    if not cams.keys:
        print("[ERR] 無相機，結束。")
        return

    link = PolicyServerLink(args.server, args.ckpt, args.device,
                            args.actions_per_chunk, Cfg.CONTROL_HZ)

    # =====================================================================
    # RTC 排程（忠實移植官方 robot_client._aggregate_action_queues）
    #  - 全域 timestep：obs.timestep = max(latest_executed, 0)，server 據此錨定 chunk
    #  - 新 chunk「整段重建」佇列：重疊 timestep 用 aggregate_fn 融合、舊的丟棄
    #  - 佇列剩餘比例 ≤ chunk_threshold 才送觀測；must_go 在佇列空時強制推論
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
    must_go = threading.Event()
    must_go.set()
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
            if not ready:
                time.sleep(0.002)
                continue
            raw = {name: float(io.state16()[i]) for i, name in enumerate(Cfg.STATE_NAMES)}
            for k in cams.keys:
                img = cams.get(k)
                if img is not None:
                    raw[k] = img  # bare cam key → server 轉 observation.images.<key>
            raw["task"] = args.task
            with lock:
                obs_ts = max(sched["latest"], 0)
                mg = must_go.is_set() and len(sched["queue"]) == 0
            try:
                link.send_obs(raw, obs_ts, mg)
                if mg:
                    must_go.clear()
                chunk = link.get_actions()
            except Exception as e:  # noqa: BLE001
                print("[grpc] error:", repr(e))
                time.sleep(0.2)
                continue
            if chunk:
                with lock:
                    sched["chunk_len"] = max(sched["chunk_len"], len(chunk))
                aggregate(chunk)
                must_go.set()
            else:
                time.sleep(period)  # server 過濾掉（obs 太相似）→ 以 fps 節流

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
                theta = last_cmd                       # 佇列空 → hold（must_go 觸發下次推論）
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
