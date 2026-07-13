#!/usr/bin/env python3
"""修補 LeRobot 資料集 meta/stats.json 的病態分位距（quantile range collapse）。

問題（2026-07-09 定案）：雙臂任務裡左臂幾乎靜止，action / observation.state 的
q99-q01 塌縮到 1e-3 rad 以下；QUANTILES 正規化除以分位距，把離群值放大成
±78 ~ ±2269 的訓練目標 → loss 5–80 劇烈震盪、梯度飆千、20000 步練出比
pi05_base 還差 5 倍的有害 adapter。

修法：對每一維，若 q99-q01 < floor，以 q50 為中心把 q01/q99 對稱撐開到 floor。
靜止維度的正規化目標回到 ±2 以內，訓練訊號恢復乾淨。

用法（在有 HF 權限的環境跑，Thor 容器或 Colab 皆可）：
  python3 patch_dataset_stats.py                      # 乾跑：只印修補前後對照
  python3 patch_dataset_stats.py --push               # 上傳到資料集新分支 fixedstats
  # 之後訓練： lerobot-train ... --dataset.revision=fixedstats
"""
import argparse
import json

import numpy as np

FEATS = ["action", "observation.state"]
DIM_NAMES = ([f"L_j{i}" for i in range(1, 8)] + ["L_grip"]
             + [f"R_j{i}" for i in range(1, 8)] + ["R_grip"])


def patch_stats(stats, floor):
    """回傳 (修補後 stats, 修補報告)。只動 q01/q99，其餘統計原樣保留。"""
    report = []
    for feat in FEATS:
        q01 = np.asarray(stats[feat]["q01"], np.float64)
        q99 = np.asarray(stats[feat]["q99"], np.float64)
        q50 = np.asarray(stats[feat]["q50"], np.float64)
        rng = q99 - q01
        for i in range(len(rng)):
            if rng[i] < floor:
                report.append((feat, DIM_NAMES[i] if i < len(DIM_NAMES) else f"dim{i}",
                               rng[i], floor))
                q01[i] = q50[i] - floor / 2
                q99[i] = q50[i] + floor / 2
        stats[feat]["q01"] = q01.tolist()
        stats[feat]["q99"] = q99.tolist()
    return stats, report


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo-id", default="freshpapaa/iclab_openarm_pick_up_greenpipper")
    ap.add_argument("--floor", type=float, default=0.05,
                    help="每維 q99-q01 的最小值（rad），低於此值就撐開")
    ap.add_argument("--branch", default="fixedstats", help="上傳目標分支（不動 main）")
    ap.add_argument("--push", action="store_true", help="真的上傳；預設乾跑只印對照")
    args = ap.parse_args()

    from huggingface_hub import hf_hub_download
    p = hf_hub_download(args.repo_id, "meta/stats.json", repo_type="dataset")
    stats = json.load(open(p))

    patched, report = patch_stats(stats, args.floor)
    if not report:
        print("✅ 所有維度分位距都 ≥ floor，不需修補。")
        return
    print(f"需修補 {len(report)} 個維度（floor={args.floor}）：")
    for feat, name, old, new in report:
        print(f"  {feat:20s} {name:8s} q99-q01: {old:.6f} → {new}")

    if not args.push:
        print("\n（乾跑結束。加 --push 上傳到分支", args.branch, "）")
        return

    from huggingface_hub import HfApi
    api = HfApi()
    api.create_branch(args.repo_id, branch=args.branch, repo_type="dataset", exist_ok=True)
    import io
    api.upload_file(
        path_or_fileobj=io.BytesIO(json.dumps(patched, indent=2).encode()),
        path_in_repo="meta/stats.json",
        repo_id=args.repo_id, repo_type="dataset", revision=args.branch,
        commit_message=f"fix: floor quantile ranges to {args.floor} rad "
                       "(static-arm dims exploded normalization; see openarm repo)")
    print(f"✅ 已上傳到 {args.repo_id}@{args.branch}。"
          f"訓練請帶 --dataset.revision={args.branch}")


if __name__ == "__main__":
    main()
