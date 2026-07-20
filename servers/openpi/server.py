#!/usr/bin/env python3
"""OpenArm pi0.5 —— openpi 官方 WebsocketPolicyServer（改造自 scripts/serve_policy.py）。

不走 lerobot：直接用 openpi 的 create_trained_policy + WebsocketPolicyServer 提供推論。
LoRA checkpoint 不需 merge —— server 用同一份 `pi05_openarm_lora` 設定重建 lora 模型後直接載。

前提（見 openarm_config_entry.py）：
  已把 openarm_policy.py + LeRobotOpenarmDataConfig + pi05_openarm_lora 設定裝進 openpi，
  且已 `uv sync` / pip install -e openpi。

啟動：
  # 在 openpi 專案根目錄（有 pyproject / .venv 的地方）
  uv run python /path/to/openpi_openarm_server.py \
      --checkpoint /path/to/checkpoints/pi05_openarm_lora/<exp>/30000 \
      --port 8000 --device cuda

  # checkpoint 也可指 HuggingFace repo 或 gs:// 路徑（openpi download 會處理）。

協定：openpi 官方 websocket（msgpack-numpy）。client 用 openpi_client.WebsocketClientPolicy，
或本專案 openarm_openpi_ros2_client.py。client 送的觀測格式：
  {"state": np.float32(16,),
   "images": {"cam_high": HWC uint8, "cam_left_wrist": HWC uint8, "cam_right_wrist": HWC uint8},
   "prompt": str}
server 回：{"actions": np.float32(action_horizon, 16), ...}  —— 已反正規化 + delta 加回絕對角。
"""
import argparse
import logging
import socket

from openpi.policies import policy as _policy
from openpi.policies import policy_config as _policy_config
from openpi.serving import websocket_policy_server
from openpi.training import config as _config

CONFIG_NAME = "pi05_openarm_lora"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True,
                    help="訓練輸出的 checkpoint 目錄（含 params + assets/norm_stats）")
    ap.add_argument("--config", default=CONFIG_NAME,
                    help="openpi 設定名（預設 pi05_openarm_lora，須與訓練一致）")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--default-prompt",
                    default="pick up the green pepper and place it in the black basket",
                    help="觀測未帶 prompt 時的後備語言指令")
    ap.add_argument("--device", default=None,
                    help="PyTorch 推論裝置（如 cuda）；不給則走 openpi 預設（JAX）")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO)
    train_config = _config.get_config(args.config)
    policy = _policy_config.create_trained_policy(
        train_config,
        args.checkpoint,
        default_prompt=args.default_prompt,
        pytorch_device=args.device,   # None → JAX；"cuda" → PyTorch 權重路徑
    )

    hostname = socket.gethostname()
    try:
        local_ip = socket.gethostbyname(hostname)
    except Exception:  # noqa: BLE001
        local_ip = "?"
    logging.info("[server] policy 就緒（config=%s ckpt=%s）", args.config, args.checkpoint)
    logging.info("[server] host=%s ip=%s port=%d", hostname, local_ip, args.port)

    server = websocket_policy_server.WebsocketPolicyServer(
        policy=policy,
        host="0.0.0.0",
        port=args.port,
        metadata=policy.metadata,
    )
    server.serve_forever()


if __name__ == "__main__":
    main()
