#!/usr/bin/env python3
"""
OpenArm 純 LeRobot SmolVLA — ZMQ 推論伺服器（方案 B，回 action chunk）。

跨機部署 server 端（GPU 機）。client（Jetson）走 ZMQ REQ/REP：
  - 影像 JPEG 壓縮（省 Jetson 上行頻寬）
  - 回「完整 action chunk」；RTC chunk-blending 在 client 端做（控制邏輯與方案 C 一致）。
  - 推論流程 = prepare_observation_for_inference → preprocessor → predict_action_chunk
    → 逐步 postprocessor（與官方 policy_server._predict_action_chunk 同邏輯）。

啟動（GPU 機）：
  conda activate lerobot310
  pip install pyzmq "transformers>=4.50" accelerate num2words
  python smolvla_policy_server.py --ckpt <ckpt路徑> --host 0.0.0.0 --port 5555 --device cuda

協定（pickle over ZMQ REQ/REP；嚴格 recv↔send 一對一）：
  req {"cmd":"reset"}                                            → {"ok":True}
  req {"cmd":"chunk","state":np16,"images":{k:jpeg_bytes},
       "task":str,"n":50}                                        → {"ok":True,"chunk":[np16,...]}
"""
import argparse
import pickle  # nosec  — 內網自用；勿暴露公網

import numpy as np
import cv2
import zmq


class Engine:
    def __init__(self, ckpt, device):
        import torch
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.utils import prepare_observation_for_inference

        self.torch = torch
        self.prep = prepare_observation_for_inference
        self.device = torch.device(device)
        print(f"[server] 載入 {ckpt} → {self.device} …")
        self.policy = SmolVLAPolicy.from_pretrained(ckpt)
        self.policy.to(self.device)
        self.policy.eval()
        self.policy.reset()
        self.pre, self.post = make_pre_post_processors(self.policy.config, ckpt)
        print("[server] policy 就緒。")

    def reset(self):
        self.policy.reset()

    def chunk(self, state, images, task, n):
        """回 action chunk：list[np.float32(16,)]，已反正規化的真實角 θ。"""
        obs = {"observation.state": np.asarray(state, np.float32)}
        for k, img in images.items():
            obs[f"observation.images.{k}"] = img  # HxWx3 uint8 RGB
        with self.torch.inference_mode():
            obs = self.prep(obs, self.device, task, "openarm_dual")
            obs = self.pre(obs)
            ch = self.policy.predict_action_chunk(obs)      # (B,50,16)，smolvla 已 unpad 到 16
            if ch.ndim != 3:
                ch = ch.unsqueeze(0)
            ch = ch[:, :n, :]
            return [self.post(ch[:, i, :]).detach().to("cpu").numpy()
                    .astype(np.float32).reshape(-1)[:16]
                    for i in range(ch.shape[1])]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--device", default="cuda")
    args = ap.parse_args()

    eng = Engine(args.ckpt, args.device)
    ctx = zmq.Context()
    sock = ctx.socket(zmq.REP)
    sock.bind(f"tcp://{args.host}:{args.port}")
    print(f"[server] ZMQ REP listening on tcp://{args.host}:{args.port}")
    try:
        while True:
            raw = sock.recv()
            # 嚴格：每個 recv 一定回一個 send（REP 狀態機）
            try:
                req = pickle.loads(raw)  # nosec
                cmd = req.get("cmd")
                if cmd == "reset":
                    eng.reset()
                    reply = {"ok": True}
                elif cmd == "chunk":
                    imgs = {k: cv2.imdecode(np.frombuffer(v, np.uint8), cv2.IMREAD_COLOR)
                            for k, v in req["images"].items()}
                    ch = eng.chunk(np.asarray(req["state"]), imgs, req["task"], int(req.get("n", 50)))
                    reply = {"ok": True, "chunk": ch}
                else:
                    reply = {"ok": False, "error": f"unknown cmd {cmd!r}"}
            except Exception as e:  # noqa: BLE001
                reply = {"ok": False, "error": repr(e)}
            sock.send(pickle.dumps(reply))
    except KeyboardInterrupt:
        pass
    finally:
        sock.close(0)
        ctx.term()


if __name__ == "__main__":
    main()
