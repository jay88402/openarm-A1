# SmolVLA finetune — A100 提速指南

針對 `smolvla_finetune_colab_fixed.ipynb`（dataset `freshpapaa/follower-lerobot-dataset`，雙臂 16 維）。
所有旗標都對著本機 **lerobot 0.5.2** 原始碼確認過，非臆測。

> 背景：lerobot 0.5.2 用 HuggingFace Accelerate 的 `accelerator.autocast()` 控制混合精度，
> 但建 `Accelerator()` 時**沒設 mixed_precision** → 預設 **fp32**。所以 A100 預設是全精度在跑，
> 最大的提速空間（bf16）沒開。

## 提速建議（依效益排序）

| # | 措施 | 預設 | 改成 | 效益 |
|---|---|---|---|---|
| 1 | **bf16 混合精度** ★最大 | fp32 | env `ACCELERATE_MIXED_PRECISION=bf16` | ~1.5–2x、記憶體減半 |
| 2 | **加大 batch_size** | 16（你）/8（預設） | 32→48（40GB），更高（80GB） | GPU 吃滿，wall-clock 省 |
| 3 | **torch.compile** | `compile_model=False` | `--policy.compile_model=true` | ~1.2–1.5x（首次編譯慢幾分） |
| 4 | **dataloader workers** | `num_workers=4` | `--num_workers=8` | 餵飽 GPU（影片解碼是瓶頸） |
| 5 | **輸出寫本機別寫 Drive** ★Colab坑 | `/content/drive/...` | `--output_dir=/content/smolvla_output` | 消除每次存檔卡頓 + 解 FileExistsError |

### 1. bf16（最大提速）
A100 有 bf16 tensor core。因為是 Accelerate 控制，要設環境變數（在訓練 cell **之前**一個 cell）：
```python
import os
os.environ["ACCELERATE_MIXED_PRECISION"] = "bf16"
```
（bf16 不需 GradScaler、比 fp16 穩，是 A100 的正解。）

### 2. batch_size
你已是 `train_expert_only`（VLM 凍結、不回傳梯度）→ 記憶體很省。配 bf16 後 40GB 可衝 32–48、80GB 更高。
**先用 32 確認不 OOM，再往上試**；OOM 就調小。

### 3. torch.compile
`--policy.compile_model=true`。預設 `compile_mode=max-autotune`：第一次編譯會慢幾分鐘，但 20k steps 攤得回來。
⚠️ **若編譯報錯或暖機太久，直接拿掉這旗標**（5 項裡最容易出狀況的）。

### 4. num_workers
Colab A100 約 12 vCPU，`--num_workers=8` 把資料管線餵飽。`prefetch_factor=4`、`persistent_workers=True` 預設已開。

### 5. 輸出寫本機
寫 ~900MB checkpoint 到 Google Drive 每次都會卡住訓練。改 `--output_dir=/content/smolvla_output`（本機 SSD），
結束再 copy 到 Drive。**順便解掉 `FileExistsError`**（Drive 上的舊壞檔不再擋路）；cell-9 有
`/content/smolvla_output/checkpoints/*/pretrained_model` 的 fallback glob 能自動接上。
> 代價：Colab 斷線會丟本機檔。可每隔一陣手動 copy 一份到 Drive，或接受重跑。

## ⚠️ 不要動的（已是高效路徑）
- `train_expert_only = True`：只訓 action expert。
- `freeze_vision_encoder = True`：VLM 視覺塔凍結。

這兩個關掉會**變慢**（變成連 VLM 一起回傳梯度）。保持預設。

## 整合後的訓練 cell

先一個 cell 設 bf16：
```python
import os
os.environ["ACCELERATE_MIXED_PRECISION"] = "bf16"
```

訓練 cell：
```bash
!lerobot-train \
  --policy.type=smolvla \
  --policy.pretrained_path=lerobot/smolvla_base \
  --dataset.repo_id=freshpapaa/follower-lerobot-dataset \
  --dataset.revision=main \
  --batch_size=32 \
  --num_workers=8 \
  --steps=20000 \
  --policy.compile_model=true \
  --output_dir=/content/smolvla_output \
  --job_name=smolvla_openarm \
  --policy.device=cuda \
  --save_freq=2000 \
  --policy.push_to_hub=false \
  --wandb.enable=false
```

預期：bf16 + batch 32 + compile + 本機輸出，整體約**快 2–3x**（bf16 是主力，本機輸出消掉 Drive 卡頓）。
batch 先 32 確認不 OOM 再往 48 試。

> 註：這裡仍維持上一個修正——用 `--policy.type=smolvla --policy.pretrained_path=...`（非 `--policy.path`）、
> 不加 `--rename_map`，才會得到 state=16 / 原生相機鍵的正確模型。
