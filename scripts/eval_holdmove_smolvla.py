#!/usr/bin/env python3
"""
SmolVLA 開環「凍結舉持 → 目標移動/消失 → 重取 chunk」實驗（hold-and-move）。

對應的實機實驗：抓取後凍結手臂舉著（state 不變），把放置目標（籃/盤）移到新位置或
拿走，等最新 action chunk 後放行，看模型會不會放到「新」位置 / 沒目標時會做什麼。
smolvla n_obs_steps=1 → 凍結期間看不看得到目標都無所謂，只有「放行那一幀」算數。

夾爪語義（openarm_3task_right 實測，用影像逐幀驗證過）：
  action idx7 ≈ 0 = 閉合、≈ -0.4 = 張開。
  每集 = 單次抓放：閉(家) → 開(接近) → 閉(抓+搬運) → 開(放進籃) → 閉(收回)。
  「搬運段」= 內部最長閉合段；其起點=抓取、終點=放置。

模式：
  swap    同任務抽 (A,B) 對，tA/tB = 放置前 lead 幀（搬運中）：
            matched_A: state=A+影像A / swapped: state=A+影像B（=目標視覺上移了）/
            matched_B: state=B+影像B（上限）。
          從 chunk 找「夾爪首次張開」步的手臂姿勢=預測放置點，量離 A/B 真實放置點誰近。
  occlude 單集取搬運中觀測，對 side 影像動手腳：
            matched: 原樣 / basket_masked: 籃子區域塗成桌面色（籃子憑空消失）/
            side_black: side 全黑（極端：完全沒全景）。
          看模型還放不放（開夾率）、放哪（離自己 GT / 離任務平均放置點）。

跑法（GPU 機 conda lerobot 或 docker/train）：
  python scripts/eval_holdmove_smolvla.py \
    --ckpt content/smolvla_output_3task_right/checkpoints/020000/pretrained_model \
    --root ~/follower_lerobot_dataset/openarm_3task_right \
    --mode both --pairs 40 --singles 30 \
    --out content/smolvla_output_3task_right/eval_holdmove_020000.json
"""
import argparse
import glob
import json
import os

import numpy as np

GRIP = 7  # 右臂 8 維中的夾爪
ARM = slice(0, 7)
# side 相機籃子區域（640x480，用資料集影像實測框的）與取桌面色的乾淨區域
BASKET_BOX = (160, 100, 420, 360)   # x0,y0,x1,y1
TABLE_PATCH = (430, 150, 510, 250)


def load_gt(root):
    import pandas as pd
    files = sorted(glob.glob(os.path.join(root, "data", "*", "*.parquet")))
    df = pd.concat([pd.read_parquet(f) for f in files], ignore_index=True)
    df = df.sort_values("index").reset_index(drop=True)
    assert (df["index"].values == np.arange(len(df))).all(), "index 不連續"
    state = np.stack(df["observation.state"].values).astype(np.float32)
    action = np.stack(df["action"].values).astype(np.float32)
    return state, action, df["episode_index"].values.astype(np.int64), \
        df["task_index"].values.astype(np.int64)


def segment_carry(action, ep):
    """每集搬運段（內部最長閉合段）的 (grasp, release) global idx 與該集開閉閾值。"""
    out = {}
    for e in np.unique(ep):
        idx = np.where(ep == e)[0]
        g = action[idx, GRIP]
        thr = (g.min() + g.max()) / 2
        closed = g > thr  # 0=閉、負=開
        edges = np.flatnonzero(np.diff(closed.astype(int)))
        segs = np.split(np.arange(len(g)), edges + 1)
        inner = [s for s in segs if closed[s[0]] and s[0] > 0
                 and s[-1] < len(g) - 1 and len(s) >= 10]
        if not inner:
            continue
        carry = max(inner, key=len)
        out[int(e)] = (int(idx[carry[0]]), int(idx[carry[-1]]), float(thr))
    return out


def mask_basket(img):
    """把籃子區域塗成桌面色（用同張影像的乾淨桌面中位色）。"""
    x0, y0, x1, y1 = TABLE_PATCH
    fill = np.median(img[y0:y1, x0:x1].reshape(-1, 3), axis=0).astype(img.dtype)
    out = img.copy()
    bx0, by0, bx1, by1 = BASKET_BOX
    out[by0:by1, bx0:bx1] = fill
    return out


def mask_green(img):
    """把綠色物體（青椒）偵測出來 inpaint 掉；沒偵測到就原樣返回。

    只適用 greenpepper 任務。inpaint 而非塗色：腕相機背景不固定，
    inpaint 用周圍紋理補，兩台相機都通用。
    """
    import cv2
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    m = cv2.inRange(hsv, (30, 60, 40), (90, 255, 255))
    if m.sum() < 50 * 255:  # 幾乎沒綠色 → 這台相機看不到青椒
        return img
    m = cv2.dilate(m, np.ones((15, 15), np.uint8))
    return cv2.inpaint(img, m, 7, cv2.INPAINT_TELEA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--root", required=True)
    ap.add_argument("--repo-id", default="openarm/openarm_3task_right")
    ap.add_argument("--mode", default="both", choices=["swap", "occlude", "grasp", "both"])
    ap.add_argument("--pairs", type=int, default=40)
    ap.add_argument("--singles", type=int, default=30)
    ap.add_argument("--lead", type=int, default=30,
                    help="觀測取在放置前幾個 frame（20fps；30=1.5s，chunk 50 步蓋得到放置）")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.utils import prepare_observation_for_inference
    import pandas as pd

    root = os.path.expanduser(args.root)
    device = torch.device(args.device)
    print(f"[hm] 載入 policy {args.ckpt}")
    policy = SmolVLAPolicy.from_pretrained(args.ckpt)
    policy.to(device).eval()
    pre, post = make_pre_post_processors(policy.config, args.ckpt)
    chunk = policy.config.chunk_size
    print(f"[hm] chunk_size={chunk}  n_obs_steps={policy.config.n_obs_steps}"
          f"（=1 → 凍結期間的觀測無關緊要，只有放行那一幀算數）")

    state_all, action_all, ep_all, ti_all = load_gt(root)
    D = state_all.shape[1]
    assert D == 8, f"本實驗針對右臂-only 8 維資料集（拿到 D={D}）"
    tp = pd.read_parquet(os.path.join(root, "meta", "tasks.parquet"))
    task_by_idx = {int(v): k for k, v in tp["task_index"].items()}

    cyc = segment_carry(action_all, ep_all)
    ep_task = {int(e): int(ti_all[np.where(ep_all == e)[0][0]]) for e in cyc}
    ok_eps = [e for e, (g1, r1, _) in cyc.items() if r1 - args.lead > g1 + 5]
    print(f"[hm] 可用 episode {len(ok_eps)}/{len(cyc)}（搬運段 ≥ lead={args.lead}）")

    # 任務平均放置姿勢（occlude 模式的「背軌跡」參考點）
    rel_by_task = {}
    for e in ok_eps:
        rel_by_task.setdefault(ep_task[e], []).append(action_all[cyc[e][1], ARM])
    rel_mean = {t: np.mean(v, 0) for t, v in rel_by_task.items()}

    rng = np.random.default_rng(args.seed)
    ds = LeRobotDataset(args.repo_id, root=root)
    cam_keys = [k for k in ds.meta.features if k.startswith("observation.images.")]
    side_key = "observation.images.side"

    def images_at(gi):
        item = ds[int(gi)]
        return {k: (item[k] * 255).clamp(0, 255).byte().permute(1, 2, 0).numpy()
                for k in cam_keys}

    def predict(state_np, images, task):
        policy.reset()
        obs = {"observation.state": state_np}
        obs.update(images)
        with torch.inference_mode():
            o = prepare_observation_for_inference(obs, device, str(task), "openarm_dual")
            o = pre(o)
            ch = policy.predict_action_chunk(o)
            if ch.ndim != 3:
                ch = ch.unsqueeze(0)
            return np.stack([
                post(ch[:, i, :]).detach().to("cpu").numpy().astype(np.float32).reshape(-1)[:D]
                for i in range(ch.shape[1])])

    def pred_release(chunk_pred, thr):
        """chunk 內夾爪首次張開（< thr）那步的手臂姿勢；沒張開回 (None,-1)。"""
        opens = np.flatnonzero(chunk_pred[:, GRIP] < thr)
        if len(opens) == 0:
            return None, -1
        k = int(opens[0])
        return chunk_pred[k, ARM], k

    res = {"ckpt": args.ckpt, "lead": args.lead, "seed": args.seed, "chunk": chunk}

    # ================= swap（放置點跟不跟視覺目標走）=================
    if args.mode in ("swap", "both"):
        by_task = {}
        for e in ok_eps:
            by_task.setdefault(ep_task[e], []).append(e)
        pairs = []
        while len(pairs) < args.pairs:
            t = int(rng.choice(list(by_task)))
            if len(by_task[t]) < 2:
                continue
            a, b = rng.choice(by_task[t], 2, replace=False)
            pairs.append((int(a), int(b)))
        conds = ["matched_A", "swapped", "matched_B"]
        rows = []
        for j, (a, b) in enumerate(pairs):
            (g1a, r1a, thra), (g1b, r1b, thrb) = cyc[a], cyc[b]
            tA, tB = r1a - args.lead, r1b - args.lead
            task = task_by_idx[ep_task[a]]
            relA, relB = action_all[r1a, ARM], action_all[r1b, ARM]
            imgA, imgB = images_at(tA), images_at(tB)
            preds = {"matched_A": (predict(state_all[tA], imgA, task), thra),
                     "swapped":   (predict(state_all[tA], imgB, task), thra),
                     "matched_B": (predict(state_all[tB], imgB, task), thrb)}
            row = {"A": a, "B": b, "task": task,
                   "target_moved": float(np.abs(relA - relB).mean()),
                   "carry_pose_diff": float(np.abs(state_all[tA][:7] - state_all[tB][:7]).mean())}
            for c in conds:
                arm, k = pred_release(*preds[c])
                row[c] = None if arm is None else {
                    "dA": float(np.abs(arm - relA).mean()),
                    "dB": float(np.abs(arm - relB).mean()), "open_at": k}
            rows.append(row)
            if (j + 1) % 10 == 0:
                print(f"[swap] {j + 1}/{len(pairs)}")

        def summ(c):
            got = [r[c] for r in rows if r[c] is not None]
            if not got:
                return {"n_open": 0, "n": len(rows)}
            dA = np.array([x["dA"] for x in got]); dB = np.array([x["dB"] for x in got])
            return {"n_open": len(got), "n": len(rows),
                    "mean_dA": float(dA.mean()), "mean_dB": float(dB.mean()),
                    "follows_B_rate": float((dB < dA).mean()),
                    "open_at_mean": float(np.mean([x["open_at"] for x in got]))}
        res["swap"] = {"pairs": len(pairs),
                       "target_moved_mean": float(np.mean([r["target_moved"] for r in rows])),
                       "carry_pose_diff_mean": float(np.mean([r["carry_pose_diff"] for r in rows])),
                       "conditions": {c: summ(c) for c in conds}, "rows": rows}
        print(f"\n== swap ==  目標移動 {res['swap']['target_moved_mean']:.3f} rad"
              f"  搬運姿勢差 {res['swap']['carry_pose_diff_mean']:.3f} rad")
        print(f"{'condition':<11} {'開夾率':>7} {'d(A放)':>8} {'d(B放)':>8} {'貼B率':>7} {'開夾步':>7}")
        for c in conds:
            s = res["swap"]["conditions"][c]
            if s["n_open"]:
                print(f"{c:<11} {s['n_open']}/{s['n']:<4} {s['mean_dA']:>8.3f} "
                      f"{s['mean_dB']:>8.3f} {s['follows_B_rate']:>7.2f} {s['open_at_mean']:>7.1f}")
            else:
                print(f"{c:<11} 0/{s['n']}")

    # ================= occlude（放行那一刻看不到籃子）=================
    if args.mode in ("occlude", "both"):
        eps = rng.choice(ok_eps, min(args.singles, len(ok_eps)), replace=False)
        conds = ["matched", "basket_masked", "side_black"]
        rows = []
        for j, e in enumerate(eps):
            g1, r1, thr = cyc[int(e)]
            t0 = r1 - args.lead
            task = task_by_idx[ep_task[int(e)]]
            rel_gt = action_all[r1, ARM]
            rel_mu = rel_mean[ep_task[int(e)]]
            img = images_at(t0)
            variants = {"matched": img,
                        "basket_masked": {**img, side_key: mask_basket(img[side_key])},
                        "side_black": {**img, side_key: np.zeros_like(img[side_key])}}
            row = {"ep": int(e), "task": task}
            for c in conds:
                p = predict(state_all[t0], variants[c], task)
                arm, k = pred_release(p, thr)
                gt = action_all[t0:t0 + chunk]
                row[c] = {"released": arm is not None, "open_at": k,
                          "chunk_mae": float(np.abs(p[:len(gt)] - gt).mean()),
                          "d_own": None if arm is None else float(np.abs(arm - rel_gt).mean()),
                          "d_taskmean": None if arm is None else float(np.abs(arm - rel_mu).mean())}
            rows.append(row)
            if (j + 1) % 10 == 0:
                print(f"[occ] {j + 1}/{len(eps)}")

        def summ_o(c):
            got = [r[c] for r in rows]
            rel = [x for x in got if x["released"]]
            out = {"n": len(got), "release_rate": float(len(rel) / len(got)),
                   "chunk_mae": float(np.mean([x["chunk_mae"] for x in got]))}
            if rel:
                out.update(open_at_mean=float(np.mean([x["open_at"] for x in rel])),
                           d_own=float(np.mean([x["d_own"] for x in rel])),
                           d_taskmean=float(np.mean([x["d_taskmean"] for x in rel])))
            return out
        res["occlude"] = {"singles": len(eps),
                          "conditions": {c: summ_o(c) for c in conds}, "rows": rows}
        print(f"\n== occlude ==（放行那一刻 side 相機動手腳）")
        print(f"{'condition':<15} {'開夾率':>7} {'chunkMAE':>9} {'d(自己GT)':>10} {'d(任務平均)':>11} {'開夾步':>7}")
        for c in conds:
            s = res["occlude"]["conditions"][c]
            line = f"{c:<15} {s['release_rate']:>7.2f} {s['chunk_mae']:>9.3f}"
            if "d_own" in s:
                line += f" {s['d_own']:>10.3f} {s['d_taskmean']:>11.3f} {s['open_at_mean']:>7.1f}"
            print(line)

    # ============ grasp（接近段：沒青椒/沒籃子還會不會伸手去夾）============
    # 只用 greenpepper 任務（青椒可用綠色偵測 inpaint 掉；red_can/yarn 不做）。
    if args.mode == "grasp":
        gp_ti = [t for t, n in task_by_idx.items() if "pepper" in n]
        assert gp_ti, "找不到 greenpepper 任務"
        gp_ti = gp_ti[0]
        # t0 = 抓取前 lead 幀，且該時刻夾爪要是張開的（= 已在接近段）
        cand = [e for e in ok_eps if ep_task[e] == gp_ti
                and cyc[e][0] - args.lead >= np.where(ep_all == e)[0][0]
                and action_all[cyc[e][0] - args.lead, GRIP] < cyc[e][2]]
        eps = rng.choice(cand, min(args.singles, len(cand)), replace=False)
        print(f"[grasp] greenpepper 可用 {len(cand)} 集，抽 {len(eps)}")
        grasp_mu = np.mean([action_all[cyc[e][0], ARM] for e in cand], 0)
        conds = ["matched", "pepper_masked", "basket_masked", "both_masked"]
        gkey = "observation.images.right_gripper"
        rows = []
        for j, e in enumerate(eps):
            g1, r1, thr = cyc[int(e)]
            t0 = g1 - args.lead
            task = task_by_idx[gp_ti]
            grasp_gt = action_all[g1, ARM]
            img = images_at(t0)
            nop = {**img, side_key: mask_green(img[side_key]),
                   gkey: mask_green(img[gkey])}
            variants = {"matched": img,
                        "pepper_masked": nop,
                        "basket_masked": {**img, side_key: mask_basket(img[side_key])},
                        "both_masked": {**nop, side_key: mask_basket(nop[side_key])}}
            row = {"ep": int(e)}
            for c in conds:
                p = predict(state_all[t0], variants[c], task)
                closes = np.flatnonzero(p[:, GRIP] > thr)  # 首次閉合 = 夾
                k = int(closes[0]) if len(closes) else -1
                arm = p[k, ARM] if k >= 0 else None
                gt = action_all[t0:t0 + chunk]
                row[c] = {"grasped": k >= 0, "close_at": k,
                          "chunk_mae": float(np.abs(p[:len(gt)] - gt).mean()),
                          "d_own": None if arm is None else float(np.abs(arm - grasp_gt).mean()),
                          "d_taskmean": None if arm is None else float(np.abs(arm - grasp_mu).mean())}
            rows.append(row)
            if (j + 1) % 10 == 0:
                print(f"[grasp] {j + 1}/{len(eps)}")

        def summ_g(c):
            got = [r[c] for r in rows]
            cl = [x for x in got if x["grasped"]]
            out = {"n": len(got), "grasp_rate": float(len(cl) / len(got)),
                   "chunk_mae": float(np.mean([x["chunk_mae"] for x in got]))}
            if cl:
                out.update(close_at_mean=float(np.mean([x["close_at"] for x in cl])),
                           d_own=float(np.mean([x["d_own"] for x in cl])),
                           d_taskmean=float(np.mean([x["d_taskmean"] for x in cl])))
            return out
        res["grasp"] = {"singles": len(eps),
                        "conditions": {c: summ_g(c) for c in conds}, "rows": rows}
        print(f"\n== grasp ==（接近段，抓取前 {args.lead} 幀動手腳）")
        print(f"{'condition':<15} {'閉夾率':>7} {'chunkMAE':>9} {'d(自己GT)':>10} {'d(任務平均)':>11} {'閉夾步':>7}")
        for c in conds:
            s = res["grasp"]["conditions"][c]
            line = f"{c:<15} {s['grasp_rate']:>7.2f} {s['chunk_mae']:>9.3f}"
            if "d_own" in s:
                line += f" {s['d_own']:>10.3f} {s['d_taskmean']:>11.3f} {s['close_at_mean']:>7.1f}"
            print(line)

    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f, indent=2, ensure_ascii=False)
        print(f"\n[hm] 結果已存 {args.out}")


if __name__ == "__main__":
    main()
