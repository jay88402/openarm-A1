# OpenArm VLA 專案交接文件

> 給接手的 AI agent：這份文件記錄了專案目標、系統架構、已定案的設計決策，以及一組**會直接決定成敗的關鍵約束**。請先完整讀過「關鍵約束」一節再動手，那些是已經分析過的踩雷點，不要重新推導或推翻，除非有新事實。

---

## 1. 專案目標

在 **OpenArm**（Enactic 的開源機械臂，已官方整合進 NVIDIA Isaac Sim / Isaac Lab）上訓練一個 **VLA（Vision-Language-Action）抓取模型**，採用**兩階段 sim-to-real** 策略：

- **第一階段（sim pretrain）**：用 **SkillGen** 在 Isaac Lab 模擬環境中自動生成大量多樣化示範，訓練出 VLA 的初版（動作先驗 + 幾何泛化）。
- **第二階段（real finetune）**：在實體場景蒐集真機資料，**接續第一階段的 checkpoint** 繼續 finetune，收掉 sim-to-real gap。

---

## 2. 系統架構

- **本體**：OpenArm 機械臂 **架在車體型移動平台上**。
- **分工（重要）**：
  - **車體移動 + 任務規劃 → 傳統方法**（非學習）。
  - **VLA 只負責夾取**。
- **推論**：因為車體用傳統方法停好後手臂才動作，**從 VLA 的角度這是一個「定點抓取（stationary manipulation）」問題**，VLA 不處理移動。
- **結論**：**不需要 locomanipulation 的資料生成流程**（Isaac Lab Demo 2 的 disjoint navigation / base velocity 進 action space 那一整套，與本專案無關）。

---

## 3. 現況：已建置 vs 仍需建置

### 已建置
- OpenArm Isaac Lab 模擬環境。
- **手持遙控的遙操作系統 → 直接控制關節馬達（joint-space teleop）**。
- LeRobot 資料集蒐集腳本。

### 仍需建置（走 SkillGen 無法避免）
- **IK-Abs 的 Mimic 相容環境**：從 `ManagerBasedRLMimicEnv` 繼承，實作六個 helper（見 §6）。
- **OpenArm 的 cuRobo 機器人配置**（運動學 + collision spheres；雙臂需處理兩條鏈與自碰撞）。
- **側錄腳本**：在 SkillGen 執行生成時，攔截關節層的命令與狀態（見 §5 的核心設計）。
- **手動 subtask 標註**（SkillGen 不支援 auto-annotation）。
- GR00T 的 `modality.json`（待 §7 的待定項確認後才能寫）。

---

## 4. 已定案的資料管線（end-to-end）

```
joint teleop 錄種子示範 (joint-space)
        │  FK（正運動學）
        ▼
eef pose 軌跡  →  組成 IK-Abs 的 Mimic 相容 HDF5
        │  手動標 subtask start + termination
        ▼
SkillGen 在 sim 中生成並「執行」軌跡（eef 規劃 + cuRobo 避障）
        │  ★ 執行當下用腳本側錄「關節命令 + 關節狀態」
        │    （不使用 SkillGen 輸出的 eef action）
        ▼
joint-space 資料  →  轉 LeRobot 格式
        ▼
第一階段 finetune GR00T（sim pretrain）
        ▼
真機 joint teleop 蒐集實體資料（同座標系 / 同 action 語義 / 同相機）→ 轉 LeRobot
        ▼
第二階段 finetune（接續第一階段 checkpoint，不是重練）
```

### 這條路的核心巧思
把 **SkillGen 當成「自動產生多樣化軌跡的執行器」**，在**關節層側錄真值**，而不是事後把 SkillGen 的 eef 輸出 IK 轉回關節。好處：
- 避開「事後 IK 轉換的多解 / 不可解過濾」問題。
- **兩階段 action space 都是 joint-space，與真機天然一致**，checkpoint 可無縫接續。這把原本「SkillGen 是 eef 空間、真機是 joint 空間」的根本衝突徹底解掉。

---

## 5. 關鍵約束（最重要，請逐條守住）

### 5.1 Action 要記「關節命令」，不是只記「關節狀態」
VLA 訓練需要 (observation, **action**) 配對，action 必須是「能驅動機器人的命令」。
- **Action label = 每一步餵給關節控制器的 joint command（目標）**，攔截點在 IK 解算後、送進控制器之前。
- **State / proprioception = 關節實測 position**（已到達的結果，帶控制延遲與物理誤差）。
- ⚠️ 只用關節 position 狀態當 action label，會因為它是「結果」而非「命令」，導致真機推論時抖動 / 漂移。**兩個都要記，但角色不同。**
- 待確認控制器型態（position / velocity / effort）以決定 action 的單位；若是 position 控制（最常見），記每步 joint position target 即為 action。

### 5.2 sim 與真機的 joint action 語義必須完全一致
真機第二階段 VLA 輸出的 joint command，其**語義、單位、關節順序、座標慣例**必須與 sim 側錄的 joint action 一模一樣。這是兩階段 checkpoint 能接續的前提。

### 5.3 側錄必須跟隨 SkillGen 的成功過濾，且掛在它的 export hook 上
- SkillGen 邊生成邊用 success term 過濾，**只有成功的 trial 才寫入輸出**。
- 側錄的關節序列**必須只保留成功 trial**，且應掛在 SkillGen 的 recording / episode export 那一層，由它判定成功時一併標記保留。
- ⚠️ **不要另開一條獨立錄製事後對齊**——`env.reset` 在 Isaac Lab 是非確定性的，事後對齊極易錯位。

### 5.4 一律使用「手臂基座座標系」，不要用世界座標系
因為車會停在不同地方。所有 **state / 物件位姿 / action 都要表達在手臂基座（或相機）座標系**，VLA 才會對車體停放位置不變。世界座標會讓模型學到跟「車停哪」綁死的東西，換場景就崩。**兩階段共用同一份座標系定義。**

### 5.5 第一階段視覺 domain randomization 要做「重」
- VLA 泛化的最大槓桿是**視覺多樣性**，SkillGen 只解決幾何/避障，解決不了視覺 gap。
- 第一階段 sim 影像要重度 DR（背景、光照、物件外觀、干擾物），否則 sim 學到的視覺特徵到真機可能直接報廢，第一階段只剩動作先驗的價值。

### 5.6 相機配置兩階段鎖死
相機數量、位置、視角、內參、解析度，sim 裡要照真機擺，且兩階段一致。手腕相機 / 場景相機的配置現在就要定。

### 5.7 善用「停車精度」這個隱藏槓桿
停車是傳統方法、由我們設計，**停得越一致，手臂面對的物件位姿分布越窄，VLA 問題越簡單**。盡量讓傳統層把物件停進手臂工作空間裡相近的位置；停得越準，對 SkillGen 位姿適應的依賴越低。

---

## 6. Mimic 環境需要的六個 helper

從 `ManagerBasedRLMimicEnv` 繼承，實作：

| Helper | 在本專案 IK-Abs 設定下的內容 |
|---|---|
| `get_robot_eef_pose` | 當前關節做 FK |
| `action_to_target_eef_pose` | action 即 eef pose（IK-Abs 下 trivial）|
| `target_eef_pose_to_action` | eef pose 即 action（IK-Abs 下 trivial）|
| `actions_to_gripper_actions` | 從 action 向量切出 gripper 維度 |
| `get_object_poses` | 場景中用於資料生成的物件位姿 |
| `get_subtask_term_signals` | 各 subtask 完成與否的 binary flag |

並用 `SubTaskConfig` 定義 `object_ref` / `subtask_term_signal` / `subtask_start_signal`，最後 `gym.register` 成 `...-OpenArm-...-Skillgen-v0`。雙臂需用 `SubTaskConstraintConfig` 定義 sequential / coordination 約束（參考 Isaac Lab GR-1 雙臂範例）。

---

## 7. SkillGen 操作注意事項

- **不支援 auto-annotation**：start 與 termination 邊界都要手動標，標註與生成時必須加 `--annotate_subtask_start_signals`，少了會直接失敗。
- **cuRobo 安裝**：鎖定 Isaac Lab 文檔指定的 commit（含 quad face mesh triangulation，否則無法解析 USD 為碰撞物）；務必在**沒有 source 過 Isaac Sim 環境腳本的乾淨 shell** 安裝，否則 `PYTHONPATH` / `PYTHONHOME` 衝突會 crash。
- **資源**：單環境 `--headless` 生 1000 筆約 90–120 分鐘（RTX 6000 Ada 級）；VRAM 建議 `num_envs` 1–2 用 ≥24GB、到 5 用 ≥48GB；`num_envs` >1 加速有限，約 5 是甜蜜點。
- **資料生成成功率**通常 40–70%，視標註品質而定。

---

## 8. 下游 VLA（GR00T）

- GR00T 目前版本：**N1.6 為 GA 穩定版、N1.7 為 Early Access**（換了 Cosmos-Reason2-2B / Qwen3-VL backbone）。專案早期提到的 N1.5 已非最新。
- GR00T 吃 **LeRobot v2 格式的變體 + `meta/modality.json`**（描述 state/action/video 結構）。joint-space action 是合法且常見的，本專案 joint-space 路線與 GR00T 相容。
- **HDF5 → LeRobot 轉換器**已有現成可參考：
  - NVIDIA **IsaacLab-Arena**：`convert_hdf5_to_lerobot.py`（yaml 控制對應）。
  - **LeIsaac (Lightwheel)**：本身就是 IsaacLab 裡用 LeRobot 做 teleop + HDF5→LeRobot + finetune GR00T 部署真機，架構最貼近本專案，強烈建議參考。
  - GR00T repo 自帶 `lerobot_conversion` helper（含 LeRobot v3 轉換）。
- 註：本專案因採「執行時側錄關節」，主要產物直接是 joint-space LeRobot，轉換器主要用於對齊 modality 結構而非從 Mimic HDF5 整批轉。

---

## 9. 待定項（寫 `modality.json` 與側錄腳本前必須先確認）

1. **單臂 or 雙臂？**（決定 state/action 維度與是否需要 `SubTaskConstraintConfig`）
2. **關節控制器型態**：position / velocity / effort？（決定 action label 單位）
3. **相機數量與位置**：手腕幾顆、場景幾顆？（決定 modality.json 的 video 欄位與兩階段相機鎖定）
4. **夾爪自由度**：幾 DoF？（決定 `actions_to_gripper_actions` 的切分）
5. **目標任務細節**：抓什麼、場景如何變化、是否有真實障礙物（決定 SkillGen 的避障價值與 DR 維度）。

---

## 10. 決策脈絡（給接手者的背景，避免走回頭路）

- 曾評估「是否需要 SkillGen」。結論：因任務需在**不同場景、停車位姿不確定**下抓取，存在幾何變異，SkillGen 的 collision-aware / 位姿適應**有價值**；但**視覺泛化仍須靠 DR 與第二階段**。
- 曾評估「動作空間 eef vs joint 衝突」。結論：採 **§4 的執行時側錄關節**方案統一為 joint-space，解掉衝突。
- 曾確認**不需 locomanipulation**（車體非學習）。
- **建議的驗證順序**：先把第一階段（SkillGen sim pretrain，重 DR）跑出可評估的 baseline → 看失敗模式 → 若敗在幾何/避障，SkillGen 投資正確；若敗在感知（換物件/背景認不得），加強視覺 DR 與物件/指令多樣性，SkillGen 幫不上。

---

*文件結束。動手前請再次確認 §5 的七條約束與 §9 的待定項。*
