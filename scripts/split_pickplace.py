#!/usr/bin/env python3
"""
把「一段式抓放」的 LeRobot v3.0 資料集實體拆成「pick / place 兩段式」——對齊 0715 系列
資料集的分段語義，拆完可直接與其 aggregate 合併。

原理
====
v3.0 的影片是分片 mp4＋「每集 timestamp 區間」索引，因此把一集拆成兩集**只需要改
metadata 與 data parquet**（影片一個 byte 都不動，用 hardlink 共享）：

  1. 切點偵測：夾爪 action[7]（≈0=閉、≈-0.4=開，閾值 --open-thr）。每集動作結構為
     閉(家)→開(接近)→閉(抓+搬運)→開(放)→閉(收回)；「搬運段」= 兩個開段之間最長的
     閉合段。切點 = 搬運段起點 + --cut-frac × 段長（0.43 是從 0715 資料集校準出來的：
     其 pick 集抓完後平均留 47 幀、place 集開夾前平均 63 幀 → 47/(47+63)≈0.43）。
  2. data parquet：列順序不變，只重寫 episode_index / frame_index / timestamp /
     task_index / index 五欄（剔除異常集後 index 重新連號）。
  3. episodes metadata：每母集產兩列；影片區間 pick=[from, from+cut·dt)、
     place=[from+cut·dt, to)。數值特徵的 per-episode stats 從資料精算，
     影像 stats 沿用母集該列（count 按比例分攤）。
  4. 全域 stats.json 用 lerobot 的 aggregate_stats 從新的 per-episode stats 聚合，
     與官方 pipeline 一致。
  5. 異常集（開段 <2 或搬運段 < --min-carry，通常是失敗/截斷的示範）整集剔除並列報告。

用法
====
    PY=/home/hungyu/miniconda3/envs/lerobot/bin/python
    $PY scripts/split_pickplace.py \
        --src ~/follower_lerobot_dataset/openarm_3task_right_av1 \
        --dst ~/follower_lerobot_dataset/openarm_3task_right_split \
        [--report-only]
"""
import argparse
import json
import os
import shutil
import sys
from pathlib import Path

import numpy as np
import pandas as pd

# 舊一段式 task → (pick task, place task)，字串與 0715 資料集完全一致
TASK_MAP = {
    "pick up the green pepper and place it in the box":
        ("pick up the green pepper", "place the green pepper in the box"),
    "pick up the red can and place it in the box":
        ("pick up the red can", "place the red can in the box"),
    "pick up the yarn ball and place it in the box":
        ("pick up the yarn ball", "place the yarn ball in the box"),
}
NEW_TASKS = [t for pair in TASK_MAP.values() for t in pair]  # 與 0715 同序

GRIP = 7  # action 的夾爪維
STAT_KEYS = ["min", "max", "mean", "std", "count", "q01", "q10", "q50", "q90", "q99"]
QUANTS = {"q01": 0.01, "q10": 0.10, "q50": 0.50, "q90": 0.90, "q99": 0.99}


def find_cut(grip: np.ndarray, open_thr: float, cut_frac: float, min_carry: int):
    """回傳切點 frame index，偵測失敗回傳 (None, 原因)。"""
    is_open = grip < open_thr
    d = np.diff(is_open.astype(int))
    starts = np.where(d == 1)[0] + 1
    ends = np.where(d == -1)[0] + 1
    if is_open[0]:
        starts = np.r_[0, starts]
    if is_open[-1]:
        ends = np.r_[ends, len(grip)]
    runs = list(zip(starts, ends))
    if len(runs) < 2:
        return None, f"開段數 {len(runs)} < 2"
    closed = [(runs[i][1], runs[i + 1][0]) for i in range(len(runs) - 1)]
    cs, ce = max(closed, key=lambda r: r[1] - r[0])
    if ce - cs < min_carry:
        return None, f"搬運段 {ce - cs} 幀 < {min_carry}"
    return int(cs + round(cut_frac * (ce - cs))), None


def numeric_stats(arr: np.ndarray) -> dict:
    """對 (n,) 或 (n,D) 陣列算 lerobot 風格 per-episode stats。"""
    a = arr.astype(np.float64)
    if a.ndim == 1:
        a = a[:, None]
    s = {
        "min": a.min(0), "max": a.max(0), "mean": a.mean(0), "std": a.std(0),
        "count": np.array([len(a)]),
    }
    for k, q in QUANTS.items():
        s[k] = np.quantile(a, q, axis=0)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", type=Path, required=True)
    ap.add_argument("--dst", type=Path, required=True)
    ap.add_argument("--open-thr", type=float, default=-0.15)
    ap.add_argument("--cut-frac", type=float, default=0.43)
    ap.add_argument("--min-carry", type=int, default=20)
    ap.add_argument("--report-only", action="store_true")
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()
    src, dst = args.src.expanduser(), args.dst.expanduser()

    info = json.loads((src / "meta" / "info.json").read_text())
    fps, dt = info["fps"], 1.0 / info["fps"]
    tasks_df = pd.read_parquet(src / "meta" / "tasks.parquet")
    old_task_by_idx = {int(v): k for k, v in tasks_df["task_index"].items()}
    for t in old_task_by_idx.values():
        if t not in TASK_MAP:
            sys.exit(f"錯誤：task {t!r} 不在 TASK_MAP，請先補對映")

    import glob
    df = pd.concat(
        [pd.read_parquet(f) for f in sorted(glob.glob(str(src / "data" / "*" / "*.parquet")))]
    ).sort_values("index").reset_index(drop=True)
    ep_meta = pd.concat(
        [pd.read_parquet(f) for f in sorted(glob.glob(str(src / "meta" / "episodes" / "*" / "*.parquet")))]
    ).set_index("episode_index", drop=False)
    cam_keys = [k for k, v in info["features"].items() if v["dtype"] == "video"]

    # ---- 逐集偵測切點 ----
    plan, dropped = [], []  # plan: (old_ep, cut, n)
    for e, g in df.groupby("episode_index"):
        grip = np.stack(g["action"].values)[:, GRIP]
        cut, why = find_cut(grip, args.open_thr, args.cut_frac, args.min_carry)
        if cut is None:
            dropped.append((int(e), why, len(g)))
        else:
            plan.append((int(e), cut, len(g)))
    picks = np.array([c for _, c, _ in plan])
    lens = np.array([n for _, _, n in plan])
    print(f"可拆 {len(plan)}/{len(plan) + len(dropped)} 集，剔除 {len(dropped)}：{dropped}")
    print(f"pick 段長度 mean={picks.mean():.0f} p5={np.percentile(picks, 5):.0f} "
          f"p95={np.percentile(picks, 95):.0f}；place 段 mean={(lens - picks).mean():.0f}")
    if args.report_only:
        return

    if dst.exists():
        if not args.force:
            sys.exit(f"錯誤：{dst} 已存在，覆蓋請加 --force")
        shutil.rmtree(dst)
    (dst / "meta" / "episodes" / "chunk-000").mkdir(parents=True)
    (dst / "data" / "chunk-000").mkdir(parents=True)

    # ---- 重寫 data parquet（列順序不變，剔除集的列丟掉）----
    keep_eps = {e for e, _, _ in plan}
    cut_by_ep = {e: c for e, c, _ in plan}
    df = df[df["episode_index"].isin(keep_eps)].reset_index(drop=True)

    new_task_idx = {t: i for i, t in enumerate(NEW_TASKS)}
    new_ep_col = np.empty(len(df), np.int64)
    new_fi_col = np.empty(len(df), np.int64)
    new_ts_col = np.empty(len(df), np.float64)
    new_ti_col = np.empty(len(df), np.int64)
    ep_rows = []
    next_ep = 0
    row0 = 0
    for e, g in df.groupby("episode_index", sort=True):
        n, cut = len(g), cut_by_ep[int(e)]
        pick_t, place_t = TASK_MAP[old_task_by_idx[int(np.asarray(g["task_index"])[0])]]
        sl = slice(row0, row0 + n)
        old = ep_meta.loc[int(e)]
        fi = np.arange(n)
        for half, (a, b, tname) in enumerate([(0, cut, pick_t), (cut, n, place_t)]):
            m = b - a
            new_ep_col[sl][a:b] = next_ep
            new_fi_col[sl][a:b] = fi[a:b] - a
            new_ts_col[sl][a:b] = (fi[a:b] - a) * dt
            new_ti_col[sl][a:b] = new_task_idx[tname]
            row = {
                "episode_index": next_ep, "tasks": np.array([tname], dtype=object),
                "length": m, "data/chunk_index": 0, "data/file_index": 0,
                "dataset_from_index": row0 + a, "dataset_to_index": row0 + b,
            }
            for cam in cam_keys:
                pre = f"videos/{cam}/"
                f0 = float(old[pre + "from_timestamp"])
                row[pre + "chunk_index"] = int(old[pre + "chunk_index"])
                row[pre + "file_index"] = int(old[pre + "file_index"])
                row[pre + "from_timestamp"] = f0 + a * dt
                row[pre + "to_timestamp"] = f0 + b * dt
            # 數值特徵 stats 精算；影像 stats 沿用母集、count 按比例
            seg = g.iloc[a:b]
            for feat in ["observation.state", "action"]:
                st = numeric_stats(np.stack(seg[feat].values))
                for k in STAT_KEYS:
                    row[f"stats/{feat}/{k}"] = st[k]
            for feat in ["timestamp", "frame_index", "episode_index", "index", "task_index"]:
                vals = {"timestamp": new_ts_col[sl][a:b], "frame_index": new_fi_col[sl][a:b],
                        "episode_index": np.full(m, next_ep), "index": np.arange(row0 + a, row0 + b),
                        "task_index": np.full(m, new_task_idx[tname])}[feat]
                st = numeric_stats(vals)
                for k in STAT_KEYS:
                    row[f"stats/{feat}/{k}"] = st[k]
            for cam in cam_keys:
                for k in STAT_KEYS:
                    v = old[f"stats/{cam}/{k}"]
                    if k == "count":
                        v = np.array([max(1, int(round(int(np.asarray(v).ravel()[0]) * m / n)))])
                    row[f"stats/{cam}/{k}"] = v
            row["meta/episodes/chunk_index"] = 0
            row["meta/episodes/file_index"] = 0
            ep_rows.append(row)
            next_ep += 1
        row0 += n

    df["episode_index"] = new_ep_col
    df["frame_index"] = new_fi_col
    df["timestamp"] = new_ts_col
    df["task_index"] = new_ti_col
    df["index"] = np.arange(len(df))
    df.to_parquet(dst / "data" / "chunk-000" / "file-000.parquet", index=False)

    ep_df = pd.DataFrame(ep_rows)
    ep_df.to_parquet(dst / "meta" / "episodes" / "chunk-000" / "file-000.parquet", index=False)

    tasks_out = pd.DataFrame({"task_index": range(len(NEW_TASKS))},
                             index=pd.Index(NEW_TASKS, name="task"))
    tasks_out.to_parquet(dst / "meta" / "tasks.parquet")

    # 全域 stats：官方 aggregate_stats 聚合新 per-episode stats
    from lerobot.datasets.compute_stats import aggregate_stats
    feats = ["observation.state", "action", "timestamp", "frame_index",
             "episode_index", "index", "task_index"] + cam_keys
    ls = []
    for r in ep_rows:
        one = {}
        for f in feats:
            # parquet 讀回的巢狀陣列是 object dtype，先過 tolist 再轉 float
            one[f] = {
                k: np.asarray(np.asarray(r[f"stats/{f}/{k}"]).tolist(), dtype=np.float64)
                for k in STAT_KEYS
            }
            if f in cam_keys:  # 影像 stats 是 (3,1,1)
                for k in STAT_KEYS:
                    if k != "count":
                        one[f][k] = one[f][k].reshape(3, 1, 1)
        ls.append(one)
    g_stats = aggregate_stats(ls)
    ser = {f: {k: np.asarray(v).tolist() for k, v in st.items()} for f, st in g_stats.items()}
    (dst / "meta" / "stats.json").write_text(json.dumps(ser, indent=4))

    info["total_episodes"] = next_ep
    info["total_frames"] = len(df)
    info["total_tasks"] = len(NEW_TASKS)
    info["splits"] = {"train": f"0:{next_ep}"}
    (dst / "meta" / "info.json").write_text(json.dumps(info, indent=4))

    # 影片 hardlink（同檔案系統零成本；失敗退回複製）
    for mp4 in sorted((src / "videos").rglob("*.mp4")):
        rel = mp4.relative_to(src)
        out = dst / rel
        out.parent.mkdir(parents=True, exist_ok=True)
        try:
            os.link(mp4, out)
        except OSError:
            shutil.copy2(mp4, out)

    print(f"\n完成：{dst}\n  {next_ep} 集 / {len(df)} 幀 / {len(NEW_TASKS)} 個 task")


if __name__ == "__main__":
    main()
