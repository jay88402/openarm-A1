#!/usr/bin/env python3
"""
靜止維守門員 — 讓「拿含靜止關節的資料集訓出來的 checkpoint」在部署時不被正規化炸掉。

背景（詳見 scripts/fix_static_arm_dims.py 的 docstring）：
  訓練資料裡左臂（canonical 0..7）從沒動過，MEAN_STD 的 std 分母小到把部署時的
  停放偏差放大成硬 OOD——實測左臂 state 只要偏 0.001 rad（0.06°），右臂 chunk MAE
  就從 0.024 劣化到 0.100（4.1x）；偏 0.01 rad 直接 0.164，右臂等同報廢。
  兇手是 left_joint3：std=8.8e-5，容許誤差 ±0.02°。

做法：
  - 進模型前：靜止維的 state 覆寫成訓練集 mean → 正規化後恰為 0，永遠 in-distribution。
    實測把「左臂偏 0.01 rad」的右臂 MAE 從 0.162 救回 0.059。
  - 出模型後：靜止維的 action 覆寫成訓練集 q50 → 常數，杜絕反正規化放大的抖動
    （左夾爪 action std=0.27 rad，模型殘差會被放大成看得見的抽動）。

靜止維偵測用 checkpoint normalizer 統計裡的 q99-q01 活動範圍（state、action 兩邊都
小於門檻才算）。若 checkpoint 是用 scripts/fix_static_arm_dims.py 修過的資料集重訓的，
其合成統計的活動範圍會超過門檻 → 本守門員自動變成 no-op，不用改任何設定。
"""
import json
import os

import numpy as np

# canonical 16 維（= openarm_io.Cfg.STATE_NAMES 的短名）
DIM_NAMES = (
    [f"L{i}" for i in range(1, 8)] + ["L_grip"]
    + [f"R{i}" for i in range(1, 8)] + ["R_grip"]
)

# 原始資料集左臂的 q99-q01 最大 0.0013 rad、右臂最小 0.047 rad；
# 修復後資料集的合成統計 state 0.465 / action 0.047 → 都超過門檻，自動 no-op。
SPAN_THRESH_RAD = 0.01


def _load_stats(ckpt: str) -> dict[str, np.ndarray]:
    """讀 checkpoint 的 normalizer 統計（policy_preprocessor 指到的 safetensors）。"""
    from safetensors.numpy import load_file

    with open(os.path.join(ckpt, "policy_preprocessor.json")) as f:
        steps = json.load(f)["steps"]
    state_file = next(s["state_file"] for s in steps
                      if s["registry_name"] == "normalizer_processor")
    return load_file(os.path.join(ckpt, state_file))


class NormGuard:
    def __init__(self, ckpt: str, span_thresh: float = SPAN_THRESH_RAD):
        st = _load_stats(ckpt)
        get = lambda k: st[k].astype(np.float32).reshape(-1)  # noqa: E731
        state_span = get("observation.state.q99") - get("observation.state.q01")
        action_span = get("action.q99") - get("action.q01")
        self.static = (state_span < span_thresh) & (action_span < span_thresh)
        self.state_const = get("observation.state.mean")  # 正規化後恰為 0
        self.action_const = get("action.q50")             # 與資料集修復腳本同一組常數
        self._spans = state_span

    @property
    def active(self) -> bool:
        return bool(self.static.any())

    def sanitize_state(self, state16: np.ndarray) -> np.ndarray:
        s = np.asarray(state16, np.float32).copy()
        s[self.static] = self.state_const[self.static]
        return s

    def sanitize_action(self, action16: np.ndarray) -> np.ndarray:
        a = np.asarray(action16, np.float32).copy()
        a[self.static] = self.action_const[self.static]
        return a

    def report(self) -> str:
        if not self.active:
            return "[norm_guard] 無靜止維（修復後資料集訓的 checkpoint）→ no-op"
        idx = np.where(self.static)[0]
        lines = [f"[norm_guard] 凍結 {len(idx)}/{len(self.static)} 維："
                 + ", ".join(DIM_NAMES[i] for i in idx)]
        lines.append("[norm_guard] 進模型 state 覆寫為訓練 mean；出模型 action 固定為：")
        lines.append("             " + ", ".join(
            f"{DIM_NAMES[i]}={self.action_const[i]:+.4f}" for i in idx))
        return "\n".join(lines)
