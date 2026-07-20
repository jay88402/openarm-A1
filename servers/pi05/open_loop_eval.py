#!/usr/bin/env python3
"""
OpenArm pi0.5 開環評估（open-loop evaluation）。

參考 NVIDIA Isaac-GR00T 的 gr00t/eval/open_loop_eval.py 做法：
沿資料集的一條 episode，每 --execution-horizon 步用「當步的資料集觀測」推論一個
action chunk、取前 execution-horizon 步串成整條預測軌跡，與 ground-truth action 比
MSE / MAE，並輸出每一維「state / GT action / 預測 action」的對照圖（紅點 = 推論點）。

開環：預測的動作不會真的執行、對之後的觀測沒有影響——純看模型在訓練分布上的
擬合程度。MSE 低不保證閉環會成功，但 MSE 高幾乎保證閉環會失敗，適合先篩 checkpoint。

兩種推論模式（擇一）：
  --ckpt <path|HF-id> ：本地載入 checkpoint（in-process，重用 pi05_policy_server.Engine）
  --server <host:port>：連現成的 ZMQ policy server（走與實機部署相同的 JPEG 壓縮路徑）

例（docker/thor 容器內）：
  python3 open_loop_eval.py --ckpt freshpapaa/pi05_lora_openarm_greenpepper --traj-ids 0 1 2
  python3 open_loop_eval.py --server 127.0.0.1:5556 --traj-ids 0 --steps 300
"""
import argparse
import time
from pathlib import Path

import numpy as np


# =========================================================================
# 推論介面：兩種模式統一成 get_chunk(state16, images{k: HxWx3 uint8 RGB}, task, n)
# =========================================================================
class LocalLink:
    """in-process 推論（= pi05_policy_server.Engine，含 pre/post 處理與反正規化）。"""

    def __init__(self, ckpt, device, denoising_steps=None):
        from pi05_policy_server import Engine  # 同目錄
        self.eng = Engine(ckpt, device)
        if denoising_steps:  # flow-matching 去噪步數（checkpoint 預設 10）
            self.eng.policy.config.num_inference_steps = int(denoising_steps)
            print(f"[local] num_inference_steps → {denoising_steps}")

    def get_chunk(self, state16, images, task, n):
        return self.eng.chunk(state16, images, task, n)


class ZMQLink:
    """連 pi05_policy_server 的 ZMQ REQ/REP（協定同 openarm_zmq_ros2_client，含 JPEG 壓縮）。"""

    def __init__(self, server, timeout_ms=120000):
        import zmq
        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.REQ)
        self.sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.connect(f"tcp://{server}")
        self._rpc({"cmd": "reset"})
        print(f"[zmq] 已連線 tcp://{server}，policy 已 reset")

    def _rpc(self, obj):
        import pickle  # nosec — 內網自用
        self.sock.send(pickle.dumps(obj))
        resp = pickle.loads(self.sock.recv())  # nosec
        if not resp.get("ok"):
            raise RuntimeError("server: " + str(resp.get("error")))
        return resp

    def get_chunk(self, state16, images, task, n):
        import cv2
        jpg = {}
        for k, img in images.items():
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                jpg[k] = buf.tobytes()
        resp = self._rpc({"cmd": "chunk", "state": state16, "images": jpg,
                          "task": task, "n": int(n)})
        return [np.asarray(a, np.float32).reshape(-1)[:16] for a in resp["chunk"]]


# =========================================================================
# 評估與繪圖
# =========================================================================
def to_uint8_rgb(t):
    """dataset 影像 tensor（CHW float[0,1] 或 uint8）→ HxWx3 uint8 RGB（= 部署時相機格式）。"""
    img = t.permute(1, 2, 0).numpy()
    if img.dtype != np.uint8:
        img = (img * 255.0).clip(0, 255).astype(np.uint8)
    return np.ascontiguousarray(img)


def plot_trajectory(state, gt_action, pred_action, dim_names, traj_id,
                    execution_horizon, save_path):
    """每一維一張子圖：state / GT action / 預測 action，紅點 = 推論點（同 GR00T 版式）。"""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    steps, dim = gt_action.shape
    ncols = 2
    nrows = (dim + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows=nrows, ncols=ncols, figsize=(16, 3 * nrows))
    axes = np.atleast_1d(axes).ravel()
    fig.suptitle(f"open-loop eval — trajectory {traj_id} "
                 f"(inference every {execution_horizon} steps)", fontsize=14)

    infer_ts = list(range(0, steps, execution_horizon))
    for i in range(dim):
        ax = axes[i]
        ax.plot(state[:, i], label="state", alpha=0.6)
        ax.plot(gt_action[:, i], label="gt action")
        ax.plot(pred_action[:, i], label="pred action")
        ax.plot(infer_ts, gt_action[infer_ts, i], "ro", ms=4,
                label="inference point" if i == 0 else None)
        ax.set_title(dim_names[i] if i < len(dim_names) else f"dim {i}", fontsize=10)
        if i == 0:
            ax.legend(fontsize=8)
    for ax in axes[dim:]:
        ax.axis("off")

    plt.tight_layout()
    Path(save_path).parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(save_path, dpi=100)
    plt.close(fig)
    print(f"[plot] {save_path}")


def evaluate_episode(link, args, traj_id):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    # 一次只載一條 episode；本資料集 hub 上沒打 v3.0 revision 標籤 → 需指定 revision
    ds = LeRobotDataset(args.repo_id, root=args.root, episodes=[traj_id],
                        revision=args.revision)
    steps = min(args.steps, len(ds)) if args.steps else len(ds)
    horizon = args.execution_horizon
    cam_keys = [k.removeprefix("observation.images.") for k in ds.meta.camera_keys]
    print(f"[traj {traj_id}] {steps}/{len(ds)} 步，相機 {cam_keys}")

    # GT / state 走 parquet 欄位直讀（不解影片）；影像只在推論點解
    cols = ds.hf_dataset.select_columns(["action", "observation.state"])
    gt_action = np.stack([np.asarray(a, np.float32) for a in cols["action"]])[:steps]
    state = np.stack([np.asarray(s, np.float32) for s in cols["observation.state"]])[:steps]

    preds, t_infer = [], []
    for t0 in range(0, steps, horizon):
        item = ds[t0]
        images = {k: to_uint8_rgb(item[f"observation.images.{k}"]) for k in cam_keys}
        task = args.task or item.get("task", "")
        tic = time.time()
        chunk = link.get_chunk(item["observation.state"].numpy(), images, task, horizon)
        t_infer.append(time.time() - tic)
        if len(chunk) < min(horizon, steps - t0):
            raise RuntimeError(
                f"模型 chunk 只有 {len(chunk)} 步 < execution-horizon {horizon}；"
                "把 --execution-horizon 調到 ≤ 模型 chunk_size")
        print(f"  step {t0:4d}  infer {t_infer[-1]:.2f}s")
        preds.extend(chunk[:horizon])
    pred_action = np.asarray(preds, np.float32)[:steps]

    err = gt_action - pred_action
    mse, mae = float(np.mean(err ** 2)), float(np.mean(np.abs(err)))
    per_dim_mae = np.mean(np.abs(err), axis=0)

    names = (ds.meta.features.get("action", {}).get("names")
             or [f"dim {i}" for i in range(gt_action.shape[1])])
    print(f"[traj {traj_id}] MSE={mse:.6f}  MAE={mae:.6f}  "
          f"平均推論 {np.mean(t_infer):.2f}s/chunk")
    print("  各維 MAE（rad）：")
    for n, m in zip(names, per_dim_mae):
        print(f"    {n:28s} {m:.4f}")

    plot_trajectory(state, gt_action, pred_action, names, traj_id, horizon,
                    save_path=str(Path(args.out_dir) / f"traj_{traj_id}.png"))
    return mse, mae


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--ckpt", help="本地載入 checkpoint（路徑或 HF repo id）")
    mode.add_argument("--server", help="連現成 ZMQ policy server（host:port）")
    ap.add_argument("--repo-id", default="freshpapaa/iclab_openarm_pick_up_greenpipper",
                    help="LeRobot 資料集 repo id（= 訓練資料集）")
    ap.add_argument("--root", default=None, help="本地資料集根目錄（不給則從 HF hub 下載/用快取）")
    ap.add_argument("--revision", default="main",
                    help="資料集 revision（本資料集沒打 v3.0 標籤，預設 main）")
    ap.add_argument("--traj-ids", type=int, nargs="+", default=[0], help="要評估的 episode 編號")
    ap.add_argument("--steps", type=int, default=None, help="每條最多評幾步（預設整條）")
    ap.add_argument("--execution-horizon", type=int, default=25,
                    help="每次推論後取用的步數（≤ 模型 chunk_size=50；"
                         "25 = 部署時 chunk-threshold 0.5 的重推論節奏）")
    ap.add_argument("--task", default=None, help="語言指令（預設用資料集內的 task）")
    ap.add_argument("--device", default="cuda", help="--ckpt 模式的推論裝置")
    ap.add_argument("--denoising-steps", type=int, default=None,
                    help="flow-matching 去噪步數（僅 --ckpt 模式；預設用 checkpoint 設定=10）")
    ap.add_argument("--out-dir", default="open_loop_eval_plots", help="對照圖輸出目錄")
    args = ap.parse_args()

    if args.server and args.denoising_steps:
        print("[warn] --denoising-steps 只在 --ckpt 模式生效，--server 模式請改 server 端設定")
    link = (LocalLink(args.ckpt, args.device, args.denoising_steps)
            if args.ckpt else ZMQLink(args.server))

    all_mse, all_mae = [], []
    for traj_id in args.traj_ids:
        mse, mae = evaluate_episode(link, args, traj_id)
        all_mse.append(mse)
        all_mae.append(mae)

    if len(all_mse) > 1:
        print(f"[總結] {len(all_mse)} 條 episodes：平均 MSE={np.mean(all_mse):.6f}  "
              f"平均 MAE={np.mean(all_mae):.6f}")


if __name__ == "__main__":
    main()
