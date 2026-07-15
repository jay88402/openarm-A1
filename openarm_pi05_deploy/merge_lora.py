#!/usr/bin/env python3
"""把 pi0.5 LoRA adapter merge 回 base 權重，輸出可直接部署的一般 checkpoint。

為什麼要 merge：
  - 訓練存的是 adapter（`adapter_model.safetensors` + `adapter_config.json`），載入需要 peft。
  - 部署端 `pi05_policy_server.py` 是 `PI05Policy.from_pretrained(ckpt)` 直接載一般 checkpoint，
    而 Thor docker **沒裝 peft** → 必須先 merge 成含 `model.safetensors` 的普通權重。

在哪跑：
  有 GPU + lerobot(釘 192a0b92) + peft 的機器（例如 Colab，或桌機）。**不是**在 Thor 部署容器裡跑。
  （Colab 也可直接用 notebook `pi05_lora_finetune_colab_v2.ipynb` 的 Step 4，邏輯相同。）

用法：
  python merge_lora.py \
      --ckpt  /path/to/outputs/.../checkpoints/<step>/pretrained_model \
      --out   /path/to/pi05_greenpepper_merged
  # base 預設從 adapter 的 base_model_name_or_path 讀，讀不到就用 lerobot/pi05_base
"""
import argparse
import os
import shutil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True, help="LoRA checkpoint 的 pretrained_model 目錄")
    ap.add_argument("--out", required=True, help="merge 後輸出目錄")
    ap.add_argument("--base", default=None, help="base 模型（預設讀 adapter 的 base，或 lerobot/pi05_base）")
    args = ap.parse_args()

    import torch
    import lerobot.policies  # noqa: F401  註冊 policy config choices
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy
    from peft import PeftConfig, PeftModel

    peft_cfg = PeftConfig.from_pretrained(args.ckpt)
    policy_cfg = PreTrainedConfig.from_pretrained(args.ckpt)   # 16 維 features 的 policy config
    base_id = args.base or peft_cfg.base_model_name_or_path or "lerobot/pi05_base"
    print(f"[merge] ckpt={args.ckpt}\n[merge] base={base_id}")

    base = PI05Policy.from_pretrained(base_id, config=policy_cfg)
    # ⚠️ 驗證用快照：記下 LoRA 目標層 merge 前的權重。
    # 2026-07-09 教訓：PeftModel.from_pretrained 若 adapter key 對不上會「靜默」載入失敗
    # （LoRA B 矩陣保持零 → merge 出來 = 原味 base），部署後才發現全是雜訊。
    # 所以 merge 完必須驗證權重真的變了，沒變就直接報錯。
    import re
    target_re = re.compile(r"(gemma_expert\..*\.self_attn\.(q|v)_proj|"
                           r"(state_proj|action_in_proj|action_out_proj|"
                           r"action_time_mlp_in|action_time_mlp_out))")
    before = {k: v.detach().clone() for k, v in base.state_dict().items()
              if target_re.search(k) and k.endswith("weight")}
    assert before, "找不到 LoRA 目標層（lerobot 版本的模組命名變了？）"

    model = PeftModel.from_pretrained(base, args.ckpt, config=peft_cfg)
    # 先驗 adapter 真的載進來了：所有 lora_B 全零 = 沒載到（B 初始就是零）
    lora_b = [v for k, v in model.state_dict().items() if "lora_B" in k]
    assert lora_b, "PeftModel 裡沒有 lora_B 權重（adapter 沒附上？）"
    assert any(v.abs().max() > 0 for v in lora_b), (
        "❌ adapter 載入失敗：所有 lora_B 均為 0（key 對不上被靜默忽略）。\n"
        "   檢查 adapter_model.safetensors 的 key 前綴是否與模型相符。")

    merged = model.merge_and_unload()
    merged.config.use_peft = False  # merge 後就是普通權重，載入不再需要 peft

    # 再驗 merge 真的改到了目標層
    after = merged.state_dict()
    changed = sum(1 for k, v in before.items() if not v.equal(after[k].to(v.dtype)))
    print(f"[verify] LoRA 目標層 {len(before)} 個，merge 後有變化：{changed} 個")
    assert changed > 0, "❌ merge 後權重與 base 完全相同 —— adapter 沒有被合併！"

    os.makedirs(args.out, exist_ok=True)
    # processor / train_config 等原樣帶走（server 端 make_pre_post_processors 要用）；adapter 檔不帶
    for f in os.listdir(args.ckpt):
        if f.startswith("adapter") or f == "README.md":
            continue
        src, dst = os.path.join(args.ckpt, f), os.path.join(args.out, f)
        if os.path.isdir(src):
            shutil.copytree(src, dst, dirs_exist_ok=True)
        else:
            shutil.copy2(src, dst)
    merged.save_pretrained(args.out)  # 蓋上 model.safetensors + config.json(use_peft=false)
    print("✅ merged →", args.out)

    del model, base, merged
    if torch.cuda.is_available():
        torch.cuda.empty_cache()


if __name__ == "__main__":
    main()
