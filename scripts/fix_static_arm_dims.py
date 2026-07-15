#!/usr/bin/env python3
"""
把 LeRobot 資料集中「靜止關節」的欄位常數化，修掉 MEAN_STD 正規化放大雜訊的問題。

問題
====
iclab_openarm_pick_up_greenpipper 的任務全程由右臂完成，左臂（canonical 0..7）只是停在
旁邊。但左臂**每次錄製停的位置都不一樣**（L1 有 17 種停放值、左夾爪有時開有時關），於是：

    左臂 L1   episode 內 std = 0.000041 rad   episode 間 std = 0.017944 rad
    左臂 L6   episode 內 std = 0.000081 rad   episode 間 std = 0.058195 rad
    右臂 R1   episode 內 std = 0.520231 rad   episode 間 std = 0.097533 rad  ← 對照組

左臂 100% 的變異來自 episode 間的停放偏移，零任務訊號。正規化卻拿這個停放偏移當分母，
把「你在第幾集」放大成滿量程的訊號餵給模型；反正規化再把模型殘差放大回去 → 左臂抽動。
不同 policy 用不同分母，中招程度差很多（部署時左臂偏 0.01 rad → 正規化後的值）：

    SmolVLA          MEAN_STD    分母 std              L3 = 113.7σ（其餘維 ~0.1-1σ）
    pi0.5 (LeRobot)  QUANTILES   分母 q99-q01（聚合）   8 維全爆，41 ~ 690（滿量程是 1）
    pi0.5 (openpi)   quantile    分母 q99-q01（真實）   L3 = 52.3

pi0.5 走 LeRobot 最慘，因為 LeRobot 的聚合 quantile 是「各 episode 的 quantile 再平均」，
而左臂在集內是常數 → 每集 q01=q99 → 平均後 span 只剩 1e-4。

做法
====
左臂在每個 episode 內部是常數 → 那幾維不帶任何資訊，常數化不會損失任何東西：

  1. 偵測靜止維：episode 內 std 的平均值 < --static-within-std（預設 0.001 rad）。
     這是正確的判準——看的是「集內有沒有動」，而不是會被停放偏移騙到的全域 std。
  2. state / action 的靜止維全部覆寫成該維的**全域中位數**（robust，不被離群集拉走）。
  3. stats 的靜止維寫成合成高斯 N(常數, σ)，讓四種 norm_map 都拿到合理分母（見下方
     synthetic_stats）。σ 是純粹的尺度旋鈕——常數化後正規化目標恆為 0，與 σ 無關：
       --frozen-state-std （預設 0.1  rad）大 → 部署時左臂停偏一點也不會放大
       --frozen-action-std（預設 0.01 rad）小 → 模型殘差乘上它，越小左臂越不抖

非靜止維（右臂）的資料與統計**完全不動**，所以新舊訓練唯一的差異就是左臂。

⚠ openpi 路線：openpi 不讀 meta/stats.json，是用 scripts/compute_norm_stats.py 自己掃
   資料算 norm_stats。左臂常數化後它會算出 std=0、q99-q01=0，而 openpi 的 Normalize 是
   除以 (q99-q01 + 1e-6) → 偏 0.01 rad 會變成 20000。openpi 那條路要另外對算出來的
   assets/<id>/norm_stats.json 做同樣的 σ 下限處理。

輸出是一份新的資料集（原始 cache 不動），videos 以 symlink 共用不佔空間。

用法
====
    # 先只看報告，不寫任何東西
    python scripts/fix_static_arm_dims.py --src <原始資料集根> --report-only

    # 重建
    python scripts/fix_static_arm_dims.py --src <原始資料集根> --dst <新資料集根>
"""
import argparse
import json
import os
import shutil
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

FEATURES = ("observation.state", "action")

# 靜止維常數化後真實 std / q99-q01 / max-min 全都是 0，而 LeRobot 的正規化只在分母
# 「剛好等於 0」時才換成 eps=1e-8 —— 換句話說除以 0 會變成除以 1e-8，直接炸掉。
# 且不同 policy 用不同分母：
#     SmolVLA  norm_map STATE/ACTION = MEAN_STD   → 分母 std
#     pi0.5    norm_map STATE/ACTION = QUANTILES  → 分母 q99 - q01   ← 不是 std！
# 所以不能只餵 std，要把靜止維的統計寫成一個**自洽的合成高斯** N(常數, σ)，
# 讓 MEAN_STD / QUANTILES / QUANTILE10 / MIN_MAX 四種模式都拿到同一個物理尺度的分母。
# 標準常態的分位數：
Z01, Z10, Z90, Z99 = -2.3263, -1.2816, 1.2816, 2.3263
Z_MINMAX = 3.0  # min/max 取 ±3σ


def synthetic_stats(const: np.ndarray, sigma: float) -> dict[str, np.ndarray]:
    """靜止維要寫進 stats 的值：把該維當成 N(const, sigma) 的合成分布。

    這樣不管 policy 用哪種 norm_map，分母都是 sigma 這個物理尺度：
        MEAN_STD  分母 std           = sigma          → 偏 δ rad 得 δ/sigma
        QUANTILES 分母 q99-q01       = 4.65*sigma     → 偏 δ rad 得 0.43*δ/sigma
        MIN_MAX   分母 max-min       = 6*sigma        → 偏 δ rad 得 0.33*δ/sigma
    """
    return {
        "mean": const,
        "std": np.full_like(const, sigma),
        "q01": const + Z01 * sigma,
        "q10": const + Z10 * sigma,
        "q50": const,
        "q90": const + Z90 * sigma,
        "q99": const + Z99 * sigma,
        "min": const - Z_MINMAX * sigma,
        "max": const + Z_MINMAX * sigma,
    }


def data_files(root: Path) -> list[Path]:
    return sorted(root.glob("data/chunk-*/file-*.parquet"))


def episode_files(root: Path) -> list[Path]:
    return sorted(root.glob("meta/episodes/chunk-*/file-*.parquet"))


def read_columns(root: Path) -> tuple[dict[str, np.ndarray], np.ndarray]:
    """讀出全資料集的 observation.state / action 與 episode_index。"""
    cols: dict[str, list] = {f: [] for f in FEATURES}
    eps: list[np.ndarray] = []
    for f in data_files(root):
        t = pq.read_table(f)
        for feat in FEATURES:
            cols[feat].append(np.stack(t[feat].combine_chunks().to_numpy(zero_copy_only=False)))
        eps.append(t["episode_index"].to_numpy())
    return ({f: np.concatenate(v).astype(np.float64) for f, v in cols.items()},
            np.concatenate(eps))


def detect_static(arrs: dict[str, np.ndarray], ep: np.ndarray, thresh: float) -> np.ndarray:
    """靜止維 = state 與 action 兩邊「episode 內 std 的平均」都低於門檻。"""
    uniq = np.unique(ep)
    static = np.ones(arrs[FEATURES[0]].shape[1], bool)
    for feat in FEATURES:
        x = arrs[feat]
        within = np.stack([x[ep == e].std(axis=0) for e in uniq]).mean(axis=0)
        static &= within < thresh
    return static


def report(arrs: dict[str, np.ndarray], ep: np.ndarray, static: np.ndarray,
           names: list[str], sigmas: dict[str, float]) -> str:
    uniq = np.unique(ep)
    x = arrs["observation.state"]
    within = np.stack([x[ep == e].std(axis=0) for e in uniq]).mean(axis=0)
    between = np.stack([x[ep == e].mean(axis=0) for e in uniq]).std(axis=0)
    glob = x.std(axis=0)

    lines = [
        f"{'dim':>3} {'name':>7} {'ep內std':>10} {'ep間std':>10} {'全域std':>10} "
        f"{'偏0.01rad→σ':>12}  常數化",
        "-" * 70,
    ]
    for i in range(len(static)):
        amp_now = 0.01 / max(glob[i], 1e-12)
        amp_new = 0.01 / sigmas["observation.state"]
        amp = f"{amp_now:>7.1f}→{amp_new:<4.1f}" if static[i] else f"{amp_now:>7.1f}"
        lines.append(f"{i:>3} {names[i]:>7} {within[i]:>10.6f} {between[i]:>10.6f} "
                     f"{glob[i]:>10.6f} {amp:>12}  {'✔' if static[i] else ''}")
    lines.append("-" * 70)
    idx = np.where(static)[0]
    lines.append(f"靜止維 {len(idx)}/{len(static)}：" + ", ".join(names[i] for i in idx))
    for feat in FEATURES:
        const = np.median(arrs[feat], axis=0)
        lines.append(f"{feat} 常數 (rad)：" +
                     ", ".join(f"{names[i]}={const[i]:+.4f}" for i in idx))
    return "\n".join(lines)


def rewrite_data(src: Path, dst: Path, static: np.ndarray, consts: dict[str, np.ndarray]):
    """改寫 data parquet：靜止維覆寫成常數；schema / metadata 原封不動。"""
    for f in data_files(src):
        t = pq.read_table(f)
        for feat in FEATURES:
            i = t.schema.get_field_index(feat)
            typ = t.schema.field(i).type          # fixed_size_list<float>[16]
            width = typ.list_size
            vals = np.stack(t[feat].combine_chunks().to_numpy(zero_copy_only=False)) \
                     .astype(np.float32)
            vals[:, static] = consts[feat][static].astype(np.float32)
            flat = pa.array(vals.reshape(-1), type=typ.value_type)
            t = t.set_column(i, t.schema.field(i),
                             pa.FixedSizeListArray.from_arrays(flat, width))
        out = dst / f.relative_to(src)
        out.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(t, out)
        print(f"  [data] {out.relative_to(dst)}  ({t.num_rows} frames)")


def patch_stats_json(src: Path, dst: Path, static: np.ndarray,
                     consts: dict[str, np.ndarray], sigmas: dict[str, float]):
    """meta/stats.json：只覆寫靜止維，右臂與影像統計一個字都不動。"""
    stats = json.loads((src / "meta/stats.json").read_text())
    for feat in FEATURES:
        synth = synthetic_stats(consts[feat], sigmas[feat])
        for key, val in synth.items():
            arr = np.asarray(stats[feat][key], np.float64)
            arr[static] = val[static]
            stats[feat][key] = arr.tolist()
    (dst / "meta").mkdir(parents=True, exist_ok=True)
    (dst / "meta/stats.json").write_text(json.dumps(stats, indent=4))
    print("  [meta] stats.json")


def patch_episode_stats(src: Path, dst: Path, static: np.ndarray,
                        consts: dict[str, np.ndarray], sigmas: dict[str, float]):
    """meta/episodes/*.parquet 的 per-episode stats 同步改，維持資料集自洽。"""
    for f in episode_files(src):
        t = pq.read_table(f)
        for feat in FEATURES:
            synth = synthetic_stats(consts[feat], sigmas[feat])
            for key, val in synth.items():
                col = f"stats/{feat}/{key}"
                i = t.schema.get_field_index(col)
                typ = t.schema.field(i).type      # list<double>
                rows = np.stack(t[col].combine_chunks().to_numpy(zero_copy_only=False))
                rows[:, static] = val[static]
                flat = pa.array(rows.reshape(-1), type=typ.value_type)
                offs = pa.array(np.arange(0, rows.size + 1, rows.shape[1], dtype=np.int32))
                t = t.set_column(i, t.schema.field(i), pa.ListArray.from_arrays(offs, flat))
        out = dst / f.relative_to(src)
        out.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(t, out)
        print(f"  [meta] {out.relative_to(dst)}  ({t.num_rows} episodes)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True, type=Path, help="原始 LeRobot v3 資料集根目錄")
    ap.add_argument("--dst", type=Path, help="新資料集根目錄（--report-only 時可省略）")
    ap.add_argument("--static-within-std", type=float, default=1e-3,
                    help="episode 內 std 平均值低於此值 → 判定為靜止維（rad）")
    # state 與 action 的 σ 方向相反：靜止維常數化後，正規化目標恆為 0（與 σ 無關），
    # σ 純粹是尺度旋鈕 —— state 的 σ 決定「部署時左臂停偏 δ rad → 正規化後多大」（要大才穩），
    # action 的 σ 決定「模型殘差 → 實際命令抖動多少 rad」（要小才不抖）。
    ap.add_argument("--frozen-state-std", type=float, default=0.1,
                    help="靜止維 state 的合成 σ（rad）；大 → 部署偏移不放大")
    ap.add_argument("--frozen-action-std", type=float, default=0.01,
                    help="靜止維 action 的合成 σ（rad）；小 → 模型殘差不會抖到手臂")
    ap.add_argument("--report-only", action="store_true", help="只印報告，不寫檔")
    args = ap.parse_args()

    info = json.loads((args.src / "meta/info.json").read_text())
    names = info["features"]["observation.state"]["names"]
    names = [n.replace("follower_", "") for n in names]

    print(f"[讀取] {args.src}")
    arrs, ep = read_columns(args.src)
    print(f"       {len(ep)} frames / {len(np.unique(ep))} episodes\n")

    static = detect_static(arrs, ep, args.static_within_std)
    sigmas = {"observation.state": args.frozen_state_std,
              "action": args.frozen_action_std}
    print(report(arrs, ep, static, names, sigmas))

    if args.report_only:
        return
    if args.dst is None:
        ap.error("需要 --dst（或加 --report-only）")
    if not static.any():
        print("\n[跳過] 沒有偵測到靜止維，無需處理。")
        return

    consts = {f: np.median(arrs[f], axis=0) for f in FEATURES}

    print(f"\n[寫入] {args.dst}")
    args.dst.mkdir(parents=True, exist_ok=True)
    rewrite_data(args.src, args.dst, static, consts)
    patch_stats_json(args.src, args.dst, static, consts, sigmas)
    patch_episode_stats(args.src, args.dst, static, consts, sigmas)

    shutil.copy2(args.src / "meta/info.json", args.dst / "meta/info.json")
    shutil.copy2(args.src / "meta/tasks.parquet", args.dst / "meta/tasks.parquet")
    print("  [meta] info.json, tasks.parquet")

    videos = args.dst / "videos"          # 影片沒改 → symlink 共用，不複製 500MB
    if not videos.exists():
        # 相對路徑：Docker 掛載點不同時（/home/... → /workspace）絕對路徑會斷鏈
        target = os.path.relpath((args.src / "videos").resolve(), args.dst.resolve())
        os.symlink(target, videos, target_is_directory=True)
    print("  [videos] symlink → 原始資料集")
    print(f"\n完成。訓練時加 --dataset.root={args.dst}")


if __name__ == "__main__":
    main()
