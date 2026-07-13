#!/usr/bin/env python3
"""在「部署機」就地把 LoRA adapter 合併回 base 權重，直接存成 server 能載的本地 checkpoint。

跟 `merge_lora.py` 的差別是「使用情境」：
  - merge_lora.py：訓練端（Colab / 訓練機）merge 完 **上傳整包 merged 模型**（~7GB）到 HF。
  - merge_on_device.py：部署機**只拉小小的 adapter**（HF repo 或本地）+ base，**就地 merge**、
    存到本地 serve 路徑。訓練端因此只需上傳 adapter，省掉 7GB 上傳/下載。

需要：部署容器已含 peft（docker/thor 映像已加）。要能連網下載 base（pi05_base ~14GB）與
（若 adapter 在 HF）adapter；gated paligemma + 私有 adapter repo 需 HF_TOKEN。

用法（在 docker/thor 容器內）：
  # adapter 放 HF（訓練端只上傳 adapter 的情況）
  python3 openarm_pi05_deploy/merge_on_device.py \
      --adapter freshpapaa/pi05_openarm_adapter \
      --out /root/checkpoints/pi05_greenpepper
  # adapter 是本地目錄也可
  python3 openarm_pi05_deploy/merge_on_device.py \
      --adapter /root/checkpoints/adapter_raw --out /root/checkpoints/pi05_greenpepper

之後：
  python3 openarm_pi05_deploy/pi05_policy_server.py --ckpt /root/checkpoints/pi05_greenpepper ...
"""
import argparse
import os
import shutil
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--adapter", required=True,
                    help="LoRA adapter：HF repo id 或本地目錄（含 adapter_model.safetensors）")
    ap.add_argument("--out", default="/root/checkpoints/pi05_merged",
                    help="merge 後輸出目錄（= pi05_policy_server.py 的 --ckpt）")
    ap.add_argument("--base", default=None,
                    help="base 模型（預設讀 adapter 的 base_model_name_or_path，或 lerobot/pi05_base）")
    args = ap.parse_args()

    if not os.environ.get("HF_TOKEN") and not os.environ.get("HUGGING_FACE_HUB_TOKEN"):
        print("[warn] 未偵測到 HF_TOKEN —— 若 adapter 是私有 repo 或要抓 gated paligemma 會失敗。",
              file=sys.stderr)

    import torch
    import lerobot.policies  # noqa: F401  註冊 policy config choices
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy
    from peft import PeftConfig, PeftModel

    print(f"[merge] adapter = {args.adapter}")
    peft_cfg = PeftConfig.from_pretrained(args.adapter)          # HF repo id 或本地皆可
    policy_cfg = PreTrainedConfig.from_pretrained(args.adapter)  # 16 維 features 的 policy config
    base_id = args.base or peft_cfg.base_model_name_or_path or "lerobot/pi05_base"
    print(f"[merge] base    = {base_id}（首次會下載 ~14GB）")

    base = PI05Policy.from_pretrained(base_id, config=policy_cfg)
    model = PeftModel.from_pretrained(base, args.adapter, config=peft_cfg)
    merged = model.merge_and_unload()
    merged.config.use_peft = False   # merge 後即普通權重，server 載入不需 peft

    os.makedirs(args.out, exist_ok=True)
    # 把 adapter repo 內的 processor / train_config 等原樣帶到 out（server 端 make_pre_post_processors 要用）。
    # adapter 在 HF 時，用 snapshot_download 取這些非權重檔；本地時直接 copy。
    if os.path.isdir(args.adapter):
        src_dir = args.adapter
    else:
        from huggingface_hub import snapshot_download
        src_dir = snapshot_download(args.adapter)
    for f in os.listdir(src_dir):
        if f.startswith("adapter") or f == "README.md" or f.startswith("."):
            continue
        s, d = os.path.join(src_dir, f), os.path.join(args.out, f)
        if os.path.isdir(s):
            shutil.copytree(s, d, dirs_exist_ok=True)
        else:
            shutil.copy2(s, d)
    merged.save_pretrained(args.out)  # 蓋上 model.safetensors + config.json(use_peft=false)

    del model, base, merged
    if torch.cuda.is_available():
        torch.cuda.empty_cache()

    print(f"\n✅ merged → {args.out}")
    print("接著啟動 server：")
    print(f"  python3 openarm_pi05_deploy/pi05_policy_server.py --ckpt {args.out} --port 5556 --device cuda")


if __name__ == "__main__":
    main()
