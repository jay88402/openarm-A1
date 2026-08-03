# pi0.5（LoRA）部署指南

從「訓練端存出 LoRA adapter」到「Thor 上跑起來」。控制邏輯、RTC、相機、安全機制與 SmolVLA
**完全共用**（同一支 `openarm_deploy` client、同一支 `openarm_server` policy server），
所以本文只寫 **pi0.5 這條路才有的**前置與踩雷；一般部署流程看根目錄 `README.md` 的〈VLA 部署〉。

> **三個前提**（不照做部署一定失敗）：
> 1. **LoRA 一定要先 merge** —— `PI05Policy.from_pretrained` 不吃 adapter。
> 2. **lerobot 版本兩邊一致** —— 訓練與部署都釘 git main commit `192a0b92`（唯一含
>    `relative_actions_processor` 註冊名；release ≤0.5.1 叫 `delta_`，載 ckpt 會 KeyError）。
>    `ros2_ws/docker/thor/Dockerfile` 已釘 `LEROBOT_REF` 並在 build 尾端自檢。
> 3. **paligemma 是 gated** —— server 起動要 tokenize，會抓 `google/paligemma-3b-pt-224`，
>    容器需要 HF token + 已接受授權，否則 401。

---

## Step 1 — 把 LoRA merge 成一般 checkpoint（**必做**）

兩種做法，差別只在誰付頻寬，結果一樣（`--out` 目錄含 `model.safetensors` +
`config.json`（`use_peft=false`）+ processor 檔）：

### 選項 A — 訓練端 merge、上傳整包 merged 模型
在**有 peft 的機器**（Colab / 訓練機）merge，再上傳 merged（~7GB）到 HF。工具在
`old_main` 分支的 `openarm_pi05_deploy/merge_lora.py`（訓練端的東西不進本分支）。
部署時 `--ckpt` 直接指那個 HF repo 或本地目錄。

### 選項 B — 訓練端只上傳 adapter，部署機就地 merge（省 7GB 上傳）
訓練端只傳幾 MB 的 adapter，Thor 自己拉 adapter + base 合併：

```bash
# thor 容器內（映像已含 peft）。需 HF_TOKEN、要連網下載 base（~14GB）
./run.sh ros2 run openarm_server pi05_merge_on_device \
    --adapter freshpapaa/pi05_openarm_adapter \
    --out ~/checkpoints/pi05_greenpepper
```

`--adapter` 也可指本地目錄。選 A 部署快（下載 7GB merged）、選 B 上傳輕（但部署機要下
base 14GB）。

---

## Step 2 — checkpoint 上機 + 檢查

把 merge 好的目錄放進主機 `<repo>/checkpoints/`（`run.sh` 會掛到容器 `~/checkpoints`）。
部署前確認 `config.json` 的維度與相機鍵：

```bash
./run.sh python3 - <<'PY'
import json, os
c = json.load(open(os.path.expanduser('~/checkpoints/pi05_greenpepper/config.json')))
print('state :', c['input_features']['observation.state']['shape'], '雙臂 [16] / 右臂-only [8]')
print('action:', c['output_features']['action']['shape'], '要與 state 同維')
print('cams  :', [k for k in c['input_features'] if k.startswith('observation.images.')])
print('use_peft:', c.get('use_peft'), '必須是 False（沒 merge 就會是 True）')
PY
```

相機鍵：雙臂 16 維是 `left_gripper / right_gripper / side`；右臂-only 8 維是
`right_gripper / side`。`use_peft` 必須 `False`。

---

## Step 3 — 讓容器拿得到 gated 的 paligemma

`run.sh` 會把主機的 `HF_TOKEN` 帶進容器（`docker run -e HF_TOKEN`，也涵蓋 attach 既有容器
那條路徑），所以只要進容器前先設好即可：

```bash
export HF_TOKEN=hf_...      # 該帳號要先在 huggingface.co/google/paligemma-3b-pt-224 按過同意
cd ros2_ws/docker/thor && ./run.sh
```

**token 一律走環境變數，不要寫進任何檔案。** 沒設的話 `run.sh` 會先警告，server 起動時
會 `401 gated repo`。離線機台可改成 build 時把 tokenizer 預快取進映像的 `HF_HOME`。

---

## Step 4 — 跑起來

跟 SmolVLA 同一套，只換 entry point 的預設 port（5556）：

```bash
# 終端 1：推論 server（policy 類型讀 ckpt config，不用旗標指定）
./run.sh ros2 run openarm_server pi05_policy_server \
    --ckpt ~/checkpoints/pi05_greenpepper --port 5556 --device cuda
# 啟動 log 會印「state 維度 = ?，action 維度 = ?」，對不上就是 ckpt 拿錯

# 終端 2：bridge + 夾爪 + client 一次起（leader 發布器「不要」跑）
./run.sh ros2 launch openarm_bringup deploy_smolvla.launch.py \
    server:=127.0.0.1:5556 task:="pick up the green pepper and place it in the box"
# dry-run 確認 θ 合理後再加 execute:=true
```

只要 client：`./run.sh ros2 run openarm_deploy smolvla_client --server 127.0.0.1:5556 --task "..."`
（同一支 client，policy-agnostic —— server 回的是裸 numpy chunk）。

**跨機**（GPU 機跑 server、Jetson 只跑 client）：GPU 機是 conda env、不該 source ROS，
改用 `./ros2_ws/src/openarm_server/start_inference_server.sh <ckpt> 0.0.0.0 5556`；
client 的 `--server` 指 GPU 機 IP，防火牆放 **5556**。

**右臂-only（8 維 ckpt）**：server 端不用加旗標（維度讀 ckpt），**client 要加 `--right-only`**
（launch 的 `right_only:=` 預設就是 true）。旗標與 ckpt 沒對上時兩邊都會擋——server 收到
16 維 state 直接回錯誤、client 收到維度不符的 chunk 也報錯，不會靜靜地送錯指令給馬達。

`--task` 必須與訓練資料的 task 字串**一字不差**，兩段式與一段式的措辭不可混用（見 README
〈資料語義〉）。

---

## Step 5 — 接馬達前的安全檢查

1. **先 dry-run**（`execute:=false`，預設）：看印出的 `θ` 在合理關節範圍、不跳變。
2. `--max-step-rad 0.15`：限制單步每關節相對上一筆的最大變化，第一筆/抖動會被 clip。
3. 確認 `/follower_*_state`、`/follower_gripper_state` 與相機都就緒（client 會等）。
4. dry-run 動作合理 → 加 `execute:=true`。RTC 參數（`--aggregate-fn`、`--chunk-threshold`）
   預設即可，要更穩可用 `conservative`。

---

## 常見錯誤

| 錯誤 | 原因 | 解 |
|---|---|---|
| `KeyError: relative_actions_processor` | lerobot 版本不對（0.4.4 沒有 / release 叫 `delta_`） | 訓練與部署都釘 main `192a0b92`，重 build 映像 |
| `401 gated repo ... paligemma-3b-pt-224` | 容器沒 HF token / 沒接受授權 | Step 3 |
| 載入說少 `model.safetensors` / 要 peft | ckpt 是沒 merge 的 adapter | Step 1 先 merge |
| `use_peft: True` in config | 同上，沒 merge | 重跑 merge |
| state/action 維度不是預期值 | 訓練用了 `--policy.path`（應用 `--policy.pretrained_path`） | 重訓，features 從 dataset 推 |
| 第一個 matmul 炸 `CUBLAS_STATUS_NOT_INITIALIZED` | Thor 系統 CUDA 的 libcublas 蓋掉 torch 依賴的 pip 版 | server 已自動修正（`policy_server` 與 `start_inference_server.sh` 兩條路徑都有） |

---

## 版本備忘

- lerobot：git main `192a0b92`（訓練 = 部署，見 `ros2_ws/docker/thor/Dockerfile` 的 `LEROBOT_REF`）
- transformers：由 `[pi]` extra 自動帶（main 要求 5.4–5.6，標準 PyPI；0.4.4 時代那套 patched
  `fix/lerobot_openpi` 4.53.3 **已作廢**，openpi 需要的 siglip/gemma/paligemma 修改已上游）
- torch：cu130 SBSA（Thor sm_110，arm64）；pi0.5 在 Thor 走 **PyTorch**，不是 JAX
- **Orin 不支援本機 GPU 推論**（JetPack 6 的 torch wheel 對不上 24.04 的 python 3.12），
  只能跑 client、server 放 GPU 機
