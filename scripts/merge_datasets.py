#!/usr/bin/env python3
"""
合併多個 LeRobot v3.0 資料集成一份新資料集。來源可以是本地路徑或 HF Hub repo id 混用。

底層用 lerobot 0.5.2 的 `lerobot.datasets.aggregate.aggregate_datasets`：
它會串接 parquet / mp4、重編 episode_index / task_index、聚合 stats，輸出一份
乾淨的 v3.0 資料集（來源資料完全不動）。本腳本負責的是外圍：

  1. 來源解析——字串長得像存在的目錄（底下有 meta/info.json）就當本地路徑，
     否則當 Hub repo id 用 snapshot_download 抓完整資料（可用 repo_id@revision 指定版本）。
  2. preflight 報告——先把每個來源的 fps / robot_type / features / 集數印成表，
     不相容（fps 不同、feature 鍵不同…）就直接講清楚哪兩個來源哪裡不合，
     不讓你等到搬了一半才炸。
  3. 輸出管理——目標目錄已存在就擋下（--force 才覆蓋），合併完印摘要，
     --push 可直接推上 Hub。

限制（繼承自 aggregate_datasets）
================================
- 所有來源的 fps、robot_type、features（鍵與 shape）必須完全一致。
  例：openarm_3task_right 是 fps=20 / 8 維 / 兩顆相機，跟 fps=30 / 16 維 /
  三顆相機的雙臂資料集不能直接合，要先各自重採樣或裁維。
- 只支援 codebase_version v3.0。v2.1 的請先用 lerobot 的轉檔工具升級。

用法
====
    PY=/home/hungyu/miniconda3/envs/lerobot/bin/python   # 要用裝了 lerobot 0.5.2 的環境

    # 先只看報告（會下載 Hub 來源的 meta，但不合併）
    $PY scripts/merge_datasets.py \
        ~/follower_lerobot_dataset/openarm_oncar_pick_greenpepper200 \
        freshpapaa/iclab_openarm_pick_up_greenpipper \
        --repo-id hungyu/openarm_merged --report-only

    # 真的合併，輸出到指定目錄
    $PY scripts/merge_datasets.py <src1> <src2> [...] \
        --repo-id hungyu/openarm_merged \
        --out ~/follower_lerobot_dataset/openarm_merged

    # 合併完直接推上 Hub（私有 repo）
    $PY scripts/merge_datasets.py ... --repo-id hungyu/openarm_merged --push --private
"""

import argparse
import logging
import shutil
import sys
from pathlib import Path


def parse_args():
    p = argparse.ArgumentParser(
        description="合併多個 LeRobot v3.0 資料集（來源可為本地路徑或 HF Hub repo id）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument(
        "sources",
        nargs="+",
        help="來源資料集，至少兩個。本地路徑（含 meta/info.json 的目錄）或 Hub repo id，"
        "Hub 來源可用 user/name@revision 指定版本",
    )
    p.add_argument("--repo-id", required=True, help="輸出資料集的 repo id（例：hungyu/openarm_merged）")
    p.add_argument(
        "--out",
        type=Path,
        default=None,
        help="輸出目錄（預設 $HF_LEROBOT_HOME/<repo-id>，通常是 ~/.cache/huggingface/lerobot/<repo-id>）",
    )
    p.add_argument("--report-only", action="store_true", help="只印 preflight 報告與相容性檢查，不合併")
    p.add_argument("--force", action="store_true", help="輸出目錄已存在時先刪掉重來")
    p.add_argument("--push", action="store_true", help="合併完成後 push 到 HF Hub（repo id 用 --repo-id）")
    p.add_argument("--private", action="store_true", help="搭配 --push：建立私有 repo")
    return p.parse_args()


def resolve_source(spec: str, meta_only: bool = False) -> tuple[str, Path]:
    """把一個來源字串解析成 (repo_id, 本地根目錄)。

    本地：目錄存在且有 meta/info.json → repo_id 用目錄名（只是識別用，不影響內容）。
    Hub：snapshot_download 抓資料集，cache 走 lerobot 自己的 hub cache
    （~/.cache/huggingface/lerobot/hub），跟 LeRobotDataset 下載的共用、不重複佔空間。
    aggregate 需要實體 parquet/mp4，所以合併前抓完整包；--report-only 只抓 meta/。
    """
    path = Path(spec).expanduser()
    if path.is_dir():
        if not (path / "meta" / "info.json").is_file():
            sys.exit(f"錯誤：{path} 是目錄但底下沒有 meta/info.json，不是 LeRobot 資料集根目錄")
        return path.name, path.resolve()

    repo_id, _, revision = spec.partition("@")
    if "/" not in repo_id:
        sys.exit(
            f"錯誤：{spec!r} 既不是存在的本地目錄，也不像 Hub repo id（應為 user/name 形式）"
        )
    from huggingface_hub import snapshot_download

    from lerobot.utils.constants import HF_LEROBOT_HUB_CACHE

    scope = "meta" if meta_only else "完整資料"
    print(f"從 Hub 下載 {repo_id}（{scope}）" + (f" (revision={revision})" if revision else "") + " ...")
    # 有些資料集被推成 model 類型的 repo（lerobot push 預設是 dataset，但手動 upload 常變 model）
    # → dataset 找不到就退回 model 再試一次。
    from huggingface_hub.errors import RepositoryNotFoundError

    last_err = None
    for repo_type in ("dataset", "model"):
        try:
            root = snapshot_download(
                repo_id,
                repo_type=repo_type,
                revision=revision or None,
                cache_dir=HF_LEROBOT_HUB_CACHE,
                allow_patterns=["meta/*", "meta/**"] if meta_only else None,
            )
            return repo_id, Path(root)
        except RepositoryNotFoundError as e:
            last_err = e
    sys.exit(
        f"錯誤：Hub 上找不到 {repo_id}（dataset 與 model 兩種類型都試過）。"
        f"若是 private repo，請確認已登入且 token 有權限（hf auth login）。\n{last_err}"
    )


def preflight(repo_ids: list[str], roots: list[Path]) -> bool:
    """印出每個來源的關鍵屬性，並回報是否相容。回傳 True 表示可以合併。"""
    from lerobot.datasets.dataset_metadata import LeRobotDatasetMetadata
    from lerobot.datasets.feature_utils import features_equal_for_merge

    metas = [LeRobotDatasetMetadata(rid, root=root) for rid, root in zip(repo_ids, roots)]

    print(f"\n{'來源':<50} {'版本':<6} {'fps':>4} {'集數':>5} {'幀數':>8}  robot_type")
    for m in metas:
        ver = m.info.codebase_version if hasattr(m.info, "codebase_version") else m._version
        print(
            f"{m.repo_id:<50} {str(ver):<6} {m.fps:>4} {m.total_episodes:>5} "
            f"{m.total_frames:>8}  {m.robot_type}"
        )
    print()

    ok = True
    ref = metas[0]
    for m in metas[1:]:
        if m.fps != ref.fps:
            print(f"✗ fps 不一致：{ref.repo_id}={ref.fps} vs {m.repo_id}={m.fps}")
            ok = False
        if m.robot_type != ref.robot_type:
            print(f"✗ robot_type 不一致：{ref.repo_id}={ref.robot_type} vs {m.repo_id}={m.robot_type}")
            ok = False
        if not features_equal_for_merge(ref.features, m.features):
            only_ref = set(ref.features) - set(m.features)
            only_m = set(m.features) - set(ref.features)
            print(f"✗ features 不一致：{ref.repo_id} vs {m.repo_id}")
            if only_ref:
                print(f"    只有 {ref.repo_id} 有：{sorted(only_ref)}")
            if only_m:
                print(f"    只有 {m.repo_id} 有：{sorted(only_m)}")
            common_diff = [
                k
                for k in set(ref.features) & set(m.features)
                if ref.features[k].get("shape") != m.features[k].get("shape")
                or ref.features[k].get("dtype") != m.features[k].get("dtype")
            ]
            for k in sorted(common_diff):
                print(
                    f"    {k}: {ref.features[k].get('dtype')}{ref.features[k].get('shape')}"
                    f" vs {m.features[k].get('dtype')}{m.features[k].get('shape')}"
                )
            ok = False

    if ok:
        total_eps = sum(m.total_episodes for m in metas)
        total_frames = sum(m.total_frames for m in metas)
        n_tasks = len({t for m in metas for t in m.tasks.index})
        print(f"✓ 相容。合併後預計 {total_eps} 集 / {total_frames} 幀 / {n_tasks} 個 task")
    return ok


def main():
    args = parse_args()
    if len(args.sources) < 2:
        sys.exit("錯誤：至少要給兩個來源才有東西可合併")

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    repo_ids, roots = [], []
    for spec in args.sources:
        rid, root = resolve_source(spec, meta_only=args.report_only)
        repo_ids.append(rid)
        roots.append(root)

    if not preflight(repo_ids, roots):
        sys.exit("\n來源不相容，中止。請先把各來源整理成相同的 fps / features 再合併。")

    if args.report_only:
        return

    from lerobot.datasets.aggregate import aggregate_datasets
    from lerobot.utils.constants import HF_LEROBOT_HOME

    out_root = (args.out or HF_LEROBOT_HOME / args.repo_id).expanduser().resolve()
    if out_root.exists():
        if not args.force:
            sys.exit(f"錯誤：輸出目錄 {out_root} 已存在。確定要覆蓋請加 --force")
        shutil.rmtree(out_root)

    aggregate_datasets(
        repo_ids=repo_ids,
        aggr_repo_id=args.repo_id,
        roots=roots,
        aggr_root=out_root,
    )

    from lerobot.datasets.dataset_metadata import LeRobotDatasetMetadata

    meta = LeRobotDatasetMetadata(args.repo_id, root=out_root)
    print(
        f"\n完成：{out_root}\n"
        f"  {meta.total_episodes} 集 / {meta.total_frames} 幀 / {len(meta.tasks)} 個 task / fps={meta.fps}"
    )

    if args.push:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset

        print(f"push 到 Hub：{args.repo_id}（{'私有' if args.private else '公開'}）...")
        ds = LeRobotDataset(args.repo_id, root=out_root)
        ds.push_to_hub(private=args.private)
        print("push 完成")


if __name__ == "__main__":
    main()
