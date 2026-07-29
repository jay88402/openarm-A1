#!/usr/bin/env python3
"""
OpenArm 純 LeRobot — ZMQ 推論伺服器（方案 B，回 action chunk）。SmolVLA / pi0.5 共用。

跨機部署 server 端（GPU 機）。client（Jetson）走 ZMQ REQ/REP：
  - 影像 JPEG 壓縮（省 Jetson 上行頻寬）
  - 回「完整 action chunk」；RTC chunk-blending 在 client 端做（控制邏輯與方案 C 一致）。
  - 推論流程 = prepare_observation_for_inference → preprocessor → predict_action_chunk
    → 逐步 postprocessor（與官方 policy_server._predict_action_chunk 同邏輯）。

**policy 類型由 ckpt 的 config 決定**（smolvla / pi05 / …），不用旗標指定——指錯 ckpt
不會誤載成另一種模型。維度同理跟著 ckpt 走（雙臂 16 / 右臂-only 8）。

這支「不是」ROS 節點（無 rclpy、不開 node、不收發 topic），只是被收進 colcon 好用
ros2 run 啟動。兩種跑法：

  # thor 容器內（單機部署；lerobot 裝在系統 python3，與 ROS 同一個 python，不衝突）
  ros2 run openarm_server smolvla_policy_server --ckpt <ckpt路徑> --port 5555 --device cuda
  ros2 run openarm_server pi05_policy_server    --ckpt <ckpt路徑> --port 5556 --device cuda
  # 兩個 entry point 是同一支 server，差別只在預設 port（5555 / 5556），
  # 方便兩種模型同時掛著不打架。

  # 裸機 GPU 機（conda env，不該 source ROS）——腳本會先清掉 ROS 環境變數
  ./start_inference_server.sh <ckpt路徑>            # pi0.5 記得帶 port：… <host> 5556

  ※ pi05 需要 patched transformers 4.53.3（git 分支 fix/lerobot_openpi）；一般 PyPI
    版會在載入時報「An incorrect transformer version is used」。

協定（pickle over ZMQ REQ/REP；嚴格 recv↔send 一對一）：
  req {"cmd":"reset"}                                            → {"ok":True}
  req {"cmd":"chunk","state":npD,"images":{k:jpeg_bytes},
       "task":str,"n":50}                                        → {"ok":True,"chunk":[npD,...]}
  D = ckpt 的維度（雙臂 16 / 右臂-only 8）；client 用 --right-only 送 8 維。
"""
import argparse
import os
import pickle  # nosec  — 內網自用；勿暴露公網
import sys

import numpy as np
import cv2
import zmq


def _prepend_pip_cublas_to_ld_path():
    """thor 容器內用 `ros2 run` 啟動時不會經過 start_inference_server.sh：base 映像的
    LD_LIBRARY_PATH 把系統 CUDA 的 libcublas（13.0）排在 torch cu130 wheel 依賴的
    pip 版 cuBLAS（nvidia/cu13/lib，13.1）前面 → 推論第一個 matmul 就炸
    CUBLAS_STATUS_NOT_INITIALIZED / INVALID_VALUE。

    把 pip 版排到最前面並「re-exec 自己一次」：LD_LIBRARY_PATH 由動態連結器在
    進程啟動時讀取，進程起來之後再改 os.environ 對已排定的搜尋路徑無效，所以必須在
    import torch（Engine 內才 import）之前重啟。start_inference_server.sh 用同一套
    邏輯（鎖定真的含 libcublasLt 的目錄，cu* 會誤中 cusparselt），這裡搬進 python
    讓 `ros2 run` 那條啟動路徑也涵蓋，兩邊互不打架（腳本已排好時本函式偵測到就跳過）。
    """
    if os.environ.get("_OPENARM_LD_FIXED"):
        return
    os.environ["_OPENARM_LD_FIXED"] = "1"  # 防 re-exec 無限迴圈
    import glob
    nv_lib = None
    try:
        import nvidia
        hits = sorted(sum((glob.glob(os.path.join(p, "cu*", "lib", "libcublasLt.so*"))
                           for p in nvidia.__path__), []))
        if hits:
            nv_lib = os.path.dirname(hits[0])
    except ImportError:
        pass
    if not nv_lib:
        return  # 沒裝 pip 版 cuBLAS（裸機 conda 由腳本處理）→ 什麼都不動
    cur = os.environ.get("LD_LIBRARY_PATH", "")
    if cur.split(os.pathsep)[0] == nv_lib:
        return  # 已在最前（多半是腳本排好的）→ 免重啟
    os.environ["LD_LIBRARY_PATH"] = nv_lib + (os.pathsep + cur if cur else "")
    os.execv(sys.executable, [sys.executable] + sys.argv)


class Engine:
    def __init__(self, ckpt, device, static_guard=True):
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors
        from lerobot.policies.utils import prepare_observation_for_inference
        from openarm_server.norm_guard import NormGuard

        self.torch = torch
        self.prep = prepare_observation_for_inference
        self.device = torch.device(device)
        # policy 類型讀 ckpt config（smolvla / pi05 / …），本地目錄與 HF repo id 都吃
        policy_type = PreTrainedConfig.from_pretrained(ckpt).type
        print(f"[server] 載入 {ckpt}（{policy_type}）→ {self.device} …")
        self.policy = get_policy_class(policy_type).from_pretrained(ckpt)
        self.policy.to(self.device)
        self.policy.eval()
        self.policy.reset()
        self.pre, self.post = make_pre_post_processors(self.policy.config, ckpt)
        # ckpt 的維度（雙臂 16 / 右臂-only 8）；輸出切到這個維度防 padding 殘留
        self.act_dim = self.policy.config.output_features["action"].shape[0]
        self.state_dim = self.policy.config.input_features["observation.state"].shape[0]
        print(f"[server] state 維度 = {self.state_dim}，action 維度 = {self.act_dim}")
        # 靜止維守門員：舊 checkpoint（左臂未常數化的資料集訓的）必須開——左臂 state
        # 只要偏 0.001 rad，右臂 chunk MAE 就 4x（詳見 norm_guard.py）。
        # 修復後資料集訓的 ckpt 會自動偵測為 no-op，不需改任何參數。
        self.guard = NormGuard(ckpt) if static_guard else None
        if self.guard is not None:
            print(self.guard.report())
            if not self.guard.active:
                self.guard = None
        print("[server] policy 就緒。")

    def reset(self):
        self.policy.reset()

    def chunk(self, state, images, task, n):
        """回 action chunk：list[np.float32(D,)]，已反正規化的真實角 θ。

        D 跟 ckpt 走（雙臂 16 / 右臂-only 8）；state 維度也必須與 ckpt 一致
        （右臂-only 時 client 加 --right-only 只送 8 維）。"""
        state = np.asarray(state, np.float32).reshape(-1)
        if state.size != self.state_dim:
            raise ValueError(
                f"收到 state {state.size} 維，ckpt 是 {self.state_dim} 維——"
                f"檢查 client 的 --right-only 旗標與本 server 載入的 ckpt 是否匹配")
        if self.guard is not None:
            state = self.guard.sanitize_state(state)
        obs = {"observation.state": state}
        for k, img in images.items():
            obs[f"observation.images.{k}"] = img  # HxWx3 uint8 RGB
        with self.torch.inference_mode():
            obs = self.prep(obs, self.device, task, "openarm_dual")
            obs = self.pre(obs)
            ch = self.policy.predict_action_chunk(obs)      # (B,50,D)，policy 已 unpad 到 ckpt 維度
            if ch.ndim != 3:
                ch = ch.unsqueeze(0)
            ch = ch[:, :n, :]
            out = [self.post(ch[:, i, :]).detach().to("cpu").numpy()
                   .astype(np.float32).reshape(-1)[:self.act_dim]
                   for i in range(ch.shape[1])]
            if self.guard is not None:
                out = [self.guard.sanitize_action(a) for a in out]
            return out


def main(default_port=5555):
    _prepend_pip_cublas_to_ld_path()  # 必須在 Engine 裡 import torch 之前
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=default_port)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--no-static-guard", action="store_true",
                    help="關閉靜止維守門員（僅供對照實驗；舊 checkpoint 關了右臂會壞）")
    args = ap.parse_args()

    eng = Engine(args.ckpt, args.device, static_guard=not args.no_static_guard)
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


def main_pi05():
    """`ros2 run openarm_server pi05_policy_server` 的進入點。

    與 smolvla 那個 entry point 是同一支 server（policy 類型讀 ckpt config），
    差別只有預設 port 換成 5556——與 README 既有慣例一致，兩種模型可同時掛著。
    """
    main(default_port=5556)


if __name__ == "__main__":
    main()
