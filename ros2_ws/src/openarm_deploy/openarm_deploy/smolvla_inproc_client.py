#!/usr/bin/env python3
"""
OpenArm 雙臂 — 純 LeRobot SmolVLA 即時部署 client（方案 A：in-process 單機測試）。

⚠️ 此檔為「模型與手臂同一台」的單機測試版。跨機正式部署（手臂在 Jetson、模型在 GPU 機）請用
   方案 B：smolvla_policy_server.py（ZMQ）+ openarm_zmq_ros2_client.py。

設計：policy = leader 的 drop-in（對齊 2026-06-29 更新後的控制介面）。
  訂閱 /follower_left_state /follower_right_state (7臂) + /follower_gripper_state (2夾爪)
  + USB 相機 ×3 (left_gripper / right_gripper / side)
  → SmolVLAPolicy.select_action（內建 50 步 action queue，佇列空才重推論）
  → /arm_command(14臂) + /gripper_command(2夾爪)（rad），交給既有 bridge ×scale → 馬達到 θ。
  控制介面/相機共用 openarm_io.py。

跑在 ROS2 Humble + lerobot310 env（py3.10）。需先裝 smolvla 依賴：
  conda activate lerobot310
  pip install "transformers>=4.50" accelerate num2words

啟動（先 dry-run，只印不發）：
  source /opt/ros/humble/setup.bash
  ros2 run openarm_deploy smolvla_inproc_client --ckpt ~/ckpt/openarm_smolvla --task "stack the red cube on the blue cube"
真的接馬達：加 --execute
"""
import argparse
import threading
import time

import numpy as np

import rclpy

# 共用控制介面（ROS2 bridge：/arm_command + /gripper_command）+ USB 相機 + canonical 16 維
from openarm_deploy.arm_io import Cfg, USBCameras, OpenArmIO


# =========================================================================
# SmolVLA policy 載入（純 LeRobot；API 取自 lerobot 0.4.4 實裝）
# =========================================================================
def load_policy(ckpt, device):
    import torch
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    from lerobot.policies.factory import make_pre_post_processors

    policy = SmolVLAPolicy.from_pretrained(ckpt)
    policy.to(device)
    policy.eval()
    policy.reset()
    preprocessor, postprocessor = make_pre_post_processors(policy.config, ckpt)
    return policy, preprocessor, postprocessor


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True, help="SmolVLA checkpoint 目錄（in-process 載入）")
    ap.add_argument("--task", required=True, help="語言指令（要與訓練資料一致）")
    ap.add_argument("--execute", action="store_true",
                    help="真的發 /arm_command + /gripper_command（預設 dry-run 只印）")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--max-step-rad", type=float, default=0.15,
                    help="安全：單步每關節相對上一筆指令的最大變化（rad），超過則 clip")
    args = ap.parse_args()

    import torch
    from lerobot.utils.control_utils import predict_action
    device = torch.device(args.device)
    print(f"[SmolVLA] 本地載入 {args.ckpt} → {device} …")
    policy, pre, post = load_policy(args.ckpt, device)

    def get_action(state16, images):
        obs = {"observation.state": state16}
        for k, img in images.items():
            obs[f"observation.images.{k}"] = img
        action = predict_action(obs, policy, device, pre, post,
                                use_amp=False, task=args.task, robot_type="openarm_dual")
        return action.detach().cpu().numpy().astype(np.float32).reshape(-1)[:16]
    print("[SmolVLA] 就緒。dry-run =", not args.execute)

    rclpy.init()
    io = OpenArmIO()
    cams = USBCameras()
    spin = threading.Thread(target=rclpy.spin, args=(io,), daemon=True)
    spin.start()

    # 等狀態 + 相機就緒
    print("[wait] 等 /follower_*_state 與相機 …")
    while rclpy.ok() and not (io.ready() and all(cams.get(k) is not None for k in cams.keys)):
        time.sleep(0.1)
    if not cams.keys:
        print("[ERR] 無相機，SmolVLA 無法推論，結束。")
        return
    print("[wait] OK，開始控制迴圈。Ctrl-C 結束。")

    period = 1.0 / Cfg.CONTROL_HZ
    last_cmd = io.state16().copy()  # 安全 ramp 起點 = 當下實測
    try:
        while rclpy.ok():
            t0 = time.time()
            images = {}
            for k in cams.keys:
                img = cams.get(k)
                if img is not None:
                    images[k] = img  # HxWx3 uint8 RGB
            try:
                theta = get_action(io.state16(), images)[:16]
            except Exception as e:  # noqa: BLE001 跨機網路打嗝 → hold 上一筆，不讓控制迴圈崩
                print("[infer] error, hold last cmd:", repr(e))
                theta = last_cmd

            # 安全：限制相對上一筆指令的步長（避免抽搐 / 第一筆跳變）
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
        cams.stop()
        io.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
