# OpenArm 雙臂 pi0.5（PI05）部署

> **⚠️ 完整、最新的部署流程請看 [`部署指南.md`](部署指南.md)**（LoRA merge → 版本對齊 →
> paligemma gated → 起 server/client）。本 README 只列檔案與差異；下方「patched transformers」
> 段落是 **lerobot 0.4.4 時代的舊資訊、已作廢**，現在走 git main `192a0b92` + 標準 transformers 5.x。

pi0.5 VLA 的部署腳本，結構完全對照 `openarm_smolvla_deploy/`（協定、控制邏輯、安全機制不變，
只換 policy）。

## 檔案

| 檔案 | 對照 smolvla | 說明 |
|---|---|---|
| `pi05_policy_server.py` | `smolvla_policy_server.py` | ZMQ REP 推論 server（方案 B），協定相同，**預設 port 5556** |
| `start_inference_server.sh` | 同名 | server 啟動器；docker 內免 conda（`CONDA_ENV` 留空），裸機 `CONDA_ENV=lerobot` |
| `openarm_pi05_client.py` | `openarm_smolvla_client.py` | in-process 單機測試 client（方案 A）；`openarm_io.py` 直接借用 smolvla 目錄的 |

**Client（方案 B）不用新寫**：`../openarm_smolvla_deploy/openarm_zmq_ros2_client.py`
是 policy-agnostic 的（server 回 numpy chunk），指到 pi0.5 server 的 port 即可：

```bash
python openarm_zmq_ros2_client.py --server <server IP>:5556 --task "..." [--execute]
```

## 環境重點：patched transformers（跟 smolvla 最大的差別）

lerobot 0.4.4 的 pi05 會檢查 `transformers.models.siglip.check` —— 這只存在於
lerobot 官方 `[pi]` extra 指定的 **git 分支 transformers**（`fix/lerobot_openpi`，基於
4.53.3，內含 openpi 需要的 siglip/gemma/paligemma 修改）。用一般 PyPI transformers 會直接報：

```
ValueError: An incorrect transformer version is used, please create an issue ...
```

- **docker/thor 映像已內建**（`docker/thor/Dockerfile` 的 pi0.5 步驟，含 build 時自檢）。
  重新 build 即可：`cd docker/thor && ./build.sh`
- 裸機（GPU 桌機）手動裝：
  ```bash
  pip install "scipy>=1.10.1,<1.15" sentencepiece \
    "transformers @ git+https://github.com/huggingface/transformers.git@fix/lerobot_openpi"
  ```
- 裝完 smolvla 那邊**仍可用**（smolvla 實際只需 transformers>=4.50）；pip 對
  `>=4.57.1` 約束的警告可忽略。兩個 server 可同機並存（5555 = smolvla，5556 = pi0.5）。

## 跑起來（docker/thor 單機為例）

```bash
# 主機：把 checkpoint 放到 repo 內 checkpoints/（run.sh 會掛到容器 /root/checkpoints）
# 終端 1：推論 server
cd docker/thor && ./run.sh bash
./openarm_pi05_deploy/start_inference_server.sh /root/checkpoints/pi05/pretrained_model

# 終端 2：client（dry-run 確認 θ 合理 → 再加 --execute）
cd docker/thor && ./run.sh bash
python3 openarm_smolvla_deploy/openarm_zmq_ros2_client.py --server 127.0.0.1:5556 --task "..."
```

跨機（GPU 機 server + Jetson client）流程與 smolvla `部署指南.md` §1–§3 相同，
只把 server 腳本與 port 換掉；防火牆改放 **5556**。

## 訓練（fine-tune）備忘

```bash
lerobot-train \
  --dataset.repo_id=<你的資料集> \
  --policy.type=pi05 \
  --policy.pretrained_path=lerobot/pi05_base \
  --policy.compile_model=true --policy.gradient_checkpointing=true \
  --policy.dtype=bfloat16 --batch_size=32 --steps=3000 \
  --output_dir=./outputs/pi05_openarm --policy.device=cuda
```

- ckpt 必須是 **lerobot 0.4.4 相容版本**訓出來的（版本落差問題同 smolvla，見部署指南 §5）。
- pi05 正規化用 **quantile stats**；舊資料集若缺，先跑
  `python src/lerobot/datasets/v30/augment_dataset_quantile_stats.py --repo-id=<資料集>`。
- 部署前確認 ckpt `config.json`：`observation.state` shape=[16]、相機鍵
  `left_gripper / right_gripper / side`（檢查指令同部署指南 §1.2）。
