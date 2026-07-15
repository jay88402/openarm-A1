#!/usr/bin/env python3
"""
SmolVLA 開環評估（open-loop chunk MAE）— 走與部署 server 完全相同的推論路徑。

方法（與 docs/資料集靜止關節正規化問題.md §2.3 的因果測試同一套）：
  1. 從資料集均勻抽 N 個 frame（保證該 episode 還有 chunk_size 步 GT）。
  2. 每個 frame 用 prepare_observation_for_inference → preprocessor →
     predict_action_chunk → 逐步 postprocessor 得到反正規化 action chunk。
  3. 與 GT 未來 chunk_size 步 action 比 MAE（右臂 dims 8:16 / 左臂 dims 0:8）。
  4. 左臂 state 擾動測試：L3(dim2) +0.001 / +0.01、其餘左臂 7 維 +0.01——
     驗證 leftfix 重訓後右臂是否對左臂停放偏移免疫。
  5. 基線：hold（把當下 state 當 action 撐滿 chunk）、mean(資料集 action 平均)。

在訓練容器內跑（lerobot 0.5.2）：
  docker exec serene_haibt python3 /workspace/scripts/eval_openloop_smolvla.py \
    --ckpt /workspace/content/smolvla_output_leftfix/checkpoints/020000/pretrained_model \
    --root /workspace/content/datasets/iclab_openarm_pick_up_greenpipper_leftfix \
    --n 100 --out /workspace/content/smolvla_output_leftfix/eval_openloop_020000.json
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

LEFT = slice(0, 8)
RIGHT = slice(8, 16)
L3 = 2  # follower_left_joint3 — 舊 ckpt 的兇手維


def load_gt(root):
    """直接讀 data parquet 拿 state/action/episode_index（比逐 frame 解 video 快得多）。"""
    import pandas as pd
    files = sorted(glob.glob(os.path.join(root, "data", "*", "*.parquet")))
    df = pd.concat([pd.read_parquet(f) for f in files], ignore_index=True)
    df = df.sort_values("index").reset_index(drop=True)
    assert (df["index"].values == np.arange(len(df))).all(), "index 不連續"
    state = np.stack(df["observation.state"].values).astype(np.float32)
    action = np.stack(df["action"].values).astype(np.float32)
    ep = df["episode_index"].values.astype(np.int64)
    # 多任務資料集：每 frame 的 task_index（單任務舊資料集沒有就全 0）
    ti = (df["task_index"].values.astype(np.int64)
          if "task_index" in df.columns else np.zeros(len(df), np.int64))
    return state, action, ep, ti


def sample_frames(ep, chunk, n, seed):
    """均勻抽 n 個 global idx，保證同 episode 內還有 chunk 步。"""
    ok = np.zeros(len(ep), bool)
    for e in np.unique(ep):
        idx = np.where(ep == e)[0]
        if len(idx) > chunk:
            ok[idx[: len(idx) - chunk]] = True
    rng = np.random.default_rng(seed)
    return np.sort(rng.choice(np.where(ok)[0], size=n, replace=False))


def mae(pred, gt, sl):
    return float(np.mean(np.abs(pred[..., sl] - gt[..., sl])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--root", required=True)
    ap.add_argument("--repo-id", default="freshpapaa/iclab_openarm_pick_up_greenpipper")
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.utils import prepare_observation_for_inference

    device = torch.device(args.device)
    print(f"[eval] 載入 policy {args.ckpt}")
    policy = SmolVLAPolicy.from_pretrained(args.ckpt)
    policy.to(device).eval()
    pre, post = make_pre_post_processors(policy.config, args.ckpt)
    chunk = policy.config.chunk_size
    print(f"[eval] chunk_size={chunk}")

    # 部署守門員自檢：leftfix / 右臂 8 維 ckpt 都應該是 no-op
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", "openarm_smolvla_deploy"))
    try:
        from norm_guard import NormGuard
        g = NormGuard(args.ckpt)
        print(f"[eval] NormGuard active={g.active}（leftfix ckpt 預期 False=no-op）")
        guard_active = bool(g.active)
    except Exception as e:  # noqa: BLE001
        print(f"[eval] NormGuard 檢查失敗（不影響評估）: {e!r}")
        guard_active = None

    import pandas as pd
    tp = pd.read_parquet(os.path.join(args.root, "meta", "tasks.parquet"))
    task_by_idx = {int(v): k for k, v in tp["task_index"].items()}
    print(f"[eval] tasks = {task_by_idx}")

    state_all, action_all, ep_all, ti_all = load_gt(args.root)
    idxs = sample_frames(ep_all, chunk, args.n, args.seed)
    print(f"[eval] 抽樣 {len(idxs)} frames，跨 {len(np.unique(ep_all[idxs]))} 個 episode")

    ds = LeRobotDataset(args.repo_id, root=args.root)
    cam_keys = [k for k in ds.meta.features if k.startswith("observation.images.")]

    # 維度自適應：16 維＝雙臂（左 0:8 / 右 8:16），8 維＝右臂-only 資料集
    D = state_all.shape[1]
    right_sl = RIGHT if D == 16 else slice(0, D)
    print(f"[eval] state/action 維度 D={D}（右臂切片 {right_sl}）")

    # 擾動變體：對「輸入 state」加偏移（模擬部署時左臂停放漂移），影像/GT 不變。
    # 8 維資料集沒有左臂維，只跑 base。
    if D == 16:
        variants = {
            "base": np.zeros(16, np.float32),
            "L3+0.001": np.eye(16, dtype=np.float32)[L3] * 0.001,
            "L3+0.01": np.eye(16, dtype=np.float32)[L3] * 0.01,
            "left7+0.01": np.array([0.01] * 8 + [0] * 8, np.float32)
            - np.eye(16, dtype=np.float32)[L3] * 0.01,
        }
    else:
        variants = {"base": np.zeros(D, np.float32)}
    preds = {k: [] for k in variants}
    gts, holds = [], []

    def predict(state_np, images, task):
        policy.reset()
        obs = {"observation.state": state_np}
        for k, img in images.items():
            obs[k] = img
        with torch.inference_mode():
            o = prepare_observation_for_inference(obs, device, str(task), "openarm_dual")
            o = pre(o)
            ch = policy.predict_action_chunk(o)
            if ch.ndim != 3:
                ch = ch.unsqueeze(0)
            steps = [
                post(ch[:, i, :]).detach().to("cpu").numpy().astype(np.float32).reshape(-1)[:D]
                for i in range(ch.shape[1])
            ]
        return np.stack(steps)  # (chunk,D)

    for j, gi in enumerate(idxs):
        item = ds[int(gi)]
        images = {}
        for k in cam_keys:
            t = item[k]  # (C,H,W) float32 [0,1]
            images[k] = (t * 255).clamp(0, 255).byte().permute(1, 2, 0).numpy()
        st = state_all[gi]
        gt = action_all[gi : gi + chunk]
        task = task_by_idx[int(ti_all[gi])]
        gts.append(gt)
        holds.append(np.tile(st, (chunk, 1)))
        for name, dlt in variants.items():
            preds[name].append(predict(st + dlt, images, task))
        if (j + 1) % 20 == 0:
            print(f"[eval] {j + 1}/{len(idxs)}")

    gts = np.stack(gts)
    holds = np.stack(holds)
    mean_bl = np.tile(action_all.mean(0), (len(idxs), chunk, 1))

    res = {"ckpt": args.ckpt, "n": len(idxs), "chunk": chunk, "seed": args.seed,
           "dim": D, "guard_active": guard_active, "variants": {}}
    has_left = D == 16
    print(f"\n{'variant':<12} {'右臂MAE':>9}" + (f" {'左臂MAE':>9} {'左臂輸出std':>11}" if has_left else ""))
    for name in variants:
        p = np.stack(preds[name])
        r = {"right_mae": mae(p, gts, right_sl)}
        if has_left:
            r["left_mae"] = mae(p, gts, LEFT)
            # 左臂輸出在 chunk 內的擺動（抖動指標；常數化成功應 ≈0）
            r["left_out_std"] = float(p[..., LEFT].std(axis=1).mean())
        res["variants"][name] = r
        line = f"{name:<12} {r['right_mae']:>9.4f}"
        if has_left:
            line += f" {r['left_mae']:>9.4f} {r['left_out_std']:>11.5f}"
        print(line)
    for name, bl in [("hold", holds), ("mean", mean_bl)]:
        r = {"right_mae": mae(bl, gts, right_sl)}
        if has_left:
            r["left_mae"] = mae(bl, gts, LEFT)
        res["baselines_" + name] = r
        print(f"{name+'(bl)':<12} {r['right_mae']:>9.4f}" + (f" {r['left_mae']:>9.4f}" if has_left else ""))

    # 多任務資料集：base 變體按 task 分組的右臂 MAE（看有沒有哪個任務特別差）
    if len(task_by_idx) > 1:
        p = np.stack(preds["base"])
        ts = np.array([int(ti_all[g]) for g in idxs])
        res["per_task_right_mae"] = {}
        print()
        for t_idx, t_name in sorted(task_by_idx.items()):
            m = ts == t_idx
            if m.any():
                v = mae(p[m], gts[m], right_sl)
                res["per_task_right_mae"][t_name] = v
                print(f"per-task {t_name!r}: 右臂MAE {v:.4f} (n={int(m.sum())})")

    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f, indent=2, ensure_ascii=False)
        print(f"\n[eval] 結果已存 {args.out}")


if __name__ == "__main__":
    main()
