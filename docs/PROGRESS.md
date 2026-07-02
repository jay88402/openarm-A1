# OpenArm VLA 資料蒐集 — 進度記錄

> 更新：2026-06-15　｜　搭配閱讀：`openarm_vla_project_handoff.md`（專案目標與 §1–§10 約束）
>
> 本文記錄**資料蒐集管線**的實作進度。兩階段 sim-to-real，動作空間皆為 **joint-space 16 維**（左臂 8 + 右臂 8，每臂第 8 維為夾爪）。

---

## 1. 端到端工作流程

```
【第一階段 — sim（SkillGen pretrain）】
  joint teleop 錄種子示範
        │  組成 IK-Abs Mimic HDF5 + 手動標 subtask 邊界
        ▼
  SkillGen 在 sim 生成並「執行」軌跡（eef 規劃 + cuRobo 避障）
        │  ★ 執行當下用 RecorderTerm 側錄「joint command + joint state」
        │    只保留成功 trial（掛在 RecorderManager 的 export hook）
        ▼
  HDF5  →  轉 LeRobot  →  finetune GR00T（sim pretrain）

【第二階段 — real（finetune）】
  真機 joint teleop 蒐集（同關節順序 / 同 action 語義 / 同相機）
        │  直接寫 LeRobotDataset
        ▼
  接續第一階段 checkpoint 繼續 finetune（不是重練）
```

### 核心資料語義（已定案，兩階段一致）

| 欄位 | 內容 | 說明 |
|---|---|---|
| `observation.state` | **當下**實測 joint position（真機 `/follower_state` = motor.pos） | proprioception；= 真實角 θ |
| `action` | **原始 Leader 指令**（真機 raw `/joint_command`） | = 真實角 θ；sim 用同一隻 leader 的 raw `/joint_command` 驅動，兩階段同一訊號 |
| 關節順序 | `[左臂1..8] + [右臂1..8]` | 兩階段鎖死（§5.2），第 8/16 維為夾爪 |
| 座標系 | joint-space + 相機影像 | 天然不綁世界座標（§5.4） |

> ⚠️ 實測校正：`raw /joint_command == sim joint_pos == /follower_state == θ`（同空間）。bridge 的
> `JOINT_MAPPING_SCALE`(1.5/1.2) 是**真機馬達內部命令編碼**，`/follower_command`(=leader×scale) **不是關節角、不可當 action**。
> 部署：policy 輸出 θ → `/joint_command` → bridge ×scale → 馬達，policy 為 leader 的 drop-in。

---

## 2. 已完成

### `follower_data_collect_lerobot_gui.py` — 真機雙臂收集 GUI
- 直接用 lerobot **`LeRobotDataset` API 邊錄邊寫**，取代舊的「自訂 JSON/mp4 → `convert_to_lerobot_v2.py` 事後轉檔」兩步流程。
- `state` ← `/follower_left_state` + `/follower_right_state`（follower 實測，= θ）。
- `action` ← raw `/joint_command`（依關節名去交錯成 16 維 canonical，= θ）。
- 已驗證（lerobot 0.4.4 env），移除 cv_bridge 改 numpy 解碼；4 個相容性修正見 §2.x。
- 保留原 GUI：雙臂 16 關節顯示、3 相機預覽、S/E/D/Q 快捷鍵、save/discard、相機開機自動偵測。
- 對 lerobot 新舊版 API 做了防禦性處理（`add_frame`/`save_episode` 簽名、匯入路徑）。
- 狀態：**語法通過，尚未實機跑**（本機無 `lerobot`，有 `rclpy`；執行前需 `pip install lerobot`）。

### `dual_arm_leader_follower_bridge_fixed.py` — 新增發布控制器目標
- 新增兩個 publisher：`/follower_left_command`、`/follower_right_command`。
- 內容 = bridge 轉換後的 `left_targets` / `right_targets`，即**真正送進馬達 PD 控制器的目標**。
- **為什麼不能直接用 `/joint_command`**：bridge 對原始遙操作指令做了 `JOINT_MAPPING_SCALE`（J1/J2 ×1.5、J3–J8 ×1.2）＋軟體限位 clamp。實測 state 收斂在「轉換後座標系」，若 action 用未轉換的原始指令，state 與 action 會落在不同 joint space → 違反 §5.1/§5.2。

### `skillgen_recorders.py` — SkillGen 關節層側錄（核心）
- 用 Isaac Lab **自訂 `RecorderTerm`**，組成 `OpenArmSkillGenRecorderManagerCfg`。
- 掛在 `RecorderManager` 的 export hook，跟隨 SkillGen 的成功過濾（`EXPORT_SUCCEEDED_ONLY`，只匯出成功 trial）—— 符合 §5.3，**不另開獨立錄製事後對齊**。
- 錄的內容（修正預設 recorder 只錄 eef 動作的問題）：
  - `state` = `robot.data.joint_pos`（`record_pre_step`，planner 觀測到的 s_t）
  - `action` = `robot.data.joint_pos_target`（`record_post_step`，IK 後送進控制器的命令 a_t）
  - `images` = `camera.data.output["rgb"]`（`record_pre_step`，與 state 同步）
- 依 `robot.joint_names` 把 sim 關節順序**重排為 canonical**（左8+右8）；名稱對不上會直接報錯並列出可用名稱。
- 狀態：**語法通過**；接到 SkillGen 只需在 `generate_dataset.py` 把 `recorder_cfg=OpenArmSkillGenRecorderManagerCfg()` 傳進 `setup_env_config(...)`（一行）。

---

## 3. 待完成（依優先序）

| # | 項目 | 說明 / 依賴 |
|---|---|---|
| 1 | **填 sim config** | `skillgen_recorders.py` 的 `OpenArmRecorderConfig`：`ROBOT_ASSET_NAME`、sim 實際 16 個 joint 名稱、相機 sensor 名稱。需環境建好。 |
| 2 | **建 IK-Abs Mimic 環境** | 繼承 `ManagerBasedRLMimicEnv`，實作 6 個 helper + `SubTaskConfig`；雙臂需 `SubTaskConstraintConfig`（§3/§6）。尚未開始。 |
| 3 | **OpenArm cuRobo 配置** | 運動學 + collision spheres；雙臂兩鏈 + 自碰撞（§7）。 |
| 4 | **接 `generate_dataset.py`** | 傳 `recorder_cfg`（一行）。 |
| 5 | **`convert_skillgen_hdf5_to_lerobot.py`** | HDF5 → LeRobot（lerobot API），對齊真機資料集維度/關節順序/相機鍵。 |
| 6 | **GR00T `modality.json`** | 待 §9 待定項確認後寫。 |
| 7 | **真機 collector 實機驗證** | 裝 `lerobot` 後跑通。 |

---

## 4. 阻塞性待確認（§9，影響維度）

- **夾爪 DoF — ✅ 已解**：IsaacLab 既有的 `OPENARM_BI_CFG` + lift 任務用 `BinaryJointPositionActionCfg`（`open=0.044/close=0.0`），證明 OpenArm 夾爪是**平行夾爪、1 DoF 開合命令**（非多 DoF 靈巧手）。sim 與真機都是「每臂 7 關節 + 1 夾爪 = 8 維、共 16」，§5.2 對齊無虞。
- **控制器型態**：目前採 position target 當 action，待最終確認。
- **相機數量/位置**：兩階段鎖死（§5.6）；目前暫定 `left_gripper` / `right_gripper` / `side` 三顆。

## 4.1 已盤點的既有 OpenArm sim 資產（可直接接，不用重造）

- `isaaclab_assets/robots/openarm.py`：`OPENARM_BI_CFG` / **`OPENARM_BI_HIGH_PD_CFG`（IK 用）** / uni 版。
- 既有任務：reach（uni + **bimanual**）、lift、cabinet —— bimanual reach env 可當基礎 env 鷹架。
- 雙臂 EE link：`openarm_left_hand` / `openarm_right_hand`；臂關節 `openarm_left_joint[1-7]` / `openarm_right_joint[1-7]`；夾爪 `openarm_left_finger_joint.*` / `openarm_right_finger_joint.*`。
- USD：Nucleus `Robots/OpenArm/openarm_bimanual/openarm_bimanual.usd`。

## 4.2 種子錄製排序決定（已定）

- **cuRobo 可延後**：只在 SkillGen 生成（步驟 3）需要；錄種子（步驟 1）+ 標註（步驟 2）用不到。
- teleop 方式：**joint teleop + FK 轉 IK-Abs**（handoff §4 原案）→ 需寫 FK + HDF5 組裝步驟。
- 下一步建置：(a) 基礎 IK-Abs 任務環境（繼承既有 bimanual reach，把 action 換成雙臂 DifferentialIK-Abs + 雙夾爪），(b) joint-teleop 錄製 + FK→IK-Abs HDF5 組裝腳本。

---

## 5. 檔案總覽

| 檔案 | 角色 |
|---|---|
| `follower_data_collect_lerobot_gui.py` | 真機雙臂收集 → LeRobotDataset（lerobot API 版） |
| `dual_arm_leader_follower_bridge_fixed.py` | Leader→Follower 橋接；新增發布控制器目標 topic |
| `leader_dual_arm_ros2_publisher.py` | Leader 端遙操作，發 `/joint_command` |
| `skillgen_recorders.py` | SkillGen sim 側錄（RecorderTerm） |
| `convert_to_lerobot_v2.py` | （舊）單臂自訂格式→LeRobot 轉換器，已被 lerobot API 版取代 |
| `follower_data_collect_gui.py` | （舊）真機收集，自訂 JSON/mp4 格式 |
| `openarm_vla_project_handoff.md` | 專案交接（目標 + §1–§10 約束） |
| `PROGRESS.md` | 本文 |
