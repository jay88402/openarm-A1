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
    model = PeftModel.from_pretrained(base, args.ckpt, config=peft_cfg)
    merged = model.merge_and_unload()
    merged.config.use_peft = False  # merge 後就是普通權重，載入不再需要 peft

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
