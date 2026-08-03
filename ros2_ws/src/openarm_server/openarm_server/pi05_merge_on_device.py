#!/usr/bin/env python3
"""在「部署機」就地把 pi0.5 LoRA adapter 合併回 base 權重，存成 server 能載的本地 checkpoint。

`PI05Policy.from_pretrained` 不吃 adapter —— LoRA 訓出來的 ckpt 一定要先 merge 才能部署。
兩條路，差別只在「誰做 merge、誰付頻寬」：
  - 訓練端 merge（`merge_lora.py`，在 `old_main` 分支）：merge 完 **上傳整包 merged 模型**
    （~7GB）到 HF，部署機直接下載即可。
  - 本檔（部署機就地 merge）：訓練端**只上傳小小的 adapter**（幾 MB），部署機拉 adapter +
    base 自己合併、存到本地 serve 路徑，省掉 7GB 上傳/下載，代價是部署機要下 base（~14GB）。

這支「不是」ROS 節點（無 rclpy、不開 node、不收發 topic），跟同套件的 policy_server 一樣
只是被收進 colcon 好用 ros2 run 啟動。

需要：部署容器已含 peft（`docker/thor` 映像的 Dockerfile 已裝）。要能連網下載 base 與
（若 adapter 在 HF）adapter；gated paligemma + 私有 adapter repo 需 HF_TOKEN
（進容器前 `export HF_TOKEN=hf_...`，一律走環境變數、不要寫進檔案）。

用法（thor 容器內）：
  # adapter 放 HF（訓練端只上傳 adapter 的情況）
  ./run.sh ros2 run openarm_server pi05_merge_on_device \
      --adapter freshpapaa/pi05_openarm_adapter \
      --out ~/checkpoints/pi05_greenpepper
  # adapter 是本地目錄也可
  ./run.sh ros2 run openarm_server pi05_merge_on_device \
      --adapter ~/checkpoints/adapter_raw --out ~/checkpoints/pi05_greenpepper

之後起 server（policy 類型讀 ckpt config，pi0.5 慣例用 5556）：
  ./run.sh ros2 run openarm_server pi05_policy_server \
      --ckpt ~/checkpoints/pi05_greenpepper --port 5556 --device cuda
"""
import argparse
import os
import shutil
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--adapter", required=True,
                    help="LoRA adapter：HF repo id 或本地目錄（含 adapter_model.safetensors）")
    ap.add_argument("--out", default=os.path.expanduser("~/checkpoints/pi05_merged"),
                    help="merge 後輸出目錄（= pi05_policy_server 的 --ckpt）")
    ap.add_argument("--base", default=None,
                    help="base 模型（預設讀 adapter 的 base_model_name_or_path，或 lerobot/pi05_base）")
    args = ap.parse_args()

    out = os.path.expanduser(args.out)
    adapter = os.path.expanduser(args.adapter) if os.path.isdir(os.path.expanduser(args.adapter)) \
        else args.adapter  # HF repo id 不能被 expanduser 動到

    if not os.environ.get("HF_TOKEN") and not os.environ.get("HUGGING_FACE_HUB_TOKEN"):
        print("[warn] 未偵測到 HF_TOKEN —— 若 adapter 是私有 repo 或要抓 gated paligemma 會失敗。",
              file=sys.stderr)

    import torch
    import lerobot.policies  # noqa: F401  註冊 policy config choices
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.pi05.modeling_pi05 import PI05Policy
    from peft import PeftConfig, PeftModel

    print(f"[merge] adapter = {adapter}")
    peft_cfg = PeftConfig.from_pretrained(adapter)          # HF repo id 或本地皆可
    policy_cfg = PreTrainedConfig.from_pretrained(adapter)  # 帶 features 維度的 policy config
    base_id = args.base or peft_cfg.base_model_name_or_path or "lerobot/pi05_base"
    print(f"[merge] base    = {base_id}（首次會下載 ~14GB）")

    base = PI05Policy.from_pretrained(base_id, config=policy_cfg)
    model = PeftModel.from_pretrained(base, adapter, config=peft_cfg)
    merged = model.merge_and_unload()
    merged.config.use_peft = False   # merge 後即普通權重，server 載入不需 peft

    os.makedirs(out, exist_ok=True)
    # 把 adapter repo 內的 processor / train_config 等原樣帶到 out（server 端 make_pre_post_processors 要用）。
    # adapter 在 HF 時，用 snapshot_download 取這些非權重檔；本地時直接 copy。
    if os.path.isdir(adapter):
        src_dir = adapter
    else:
        from huggingface_hub import snapshot_download
        src_dir = snapshot_download(adapter)
    for f in os.listdir(src_dir):
        if f.startswith("adapter") or f == "README.md" or f.startswith("."):
            continue
        s, d = os.path.join(src_dir, f), os.path.join(out, f)
        if os.path.isdir(s):
            shutil.copytree(s, d, dirs_exist_ok=True)
        else:
            shutil.copy2(s, d)
    merged.save_pretrained(out)  # 蓋上 model.safetensors + config.json(use_peft=false)

    del model, base, merged
    if torch.cuda.is_available():
        torch.cuda.empty_cache()

    print(f"\n✅ merged → {out}")
    print("接著啟動 server：")
    print(f"  ros2 run openarm_server pi05_policy_server --ckpt {out} --port 5556 --device cuda")


if __name__ == "__main__":
    main()
