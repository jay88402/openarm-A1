"""openpi TrainConfig 與 DataConfig for openarm pi0.5 LoRA —— 要「貼進」openpi 的 config.py。

openpi 用 `_config.get_config(name)` 從 `src/openpi/training/config.py` 的 `_CONFIGS` list 查
設定，所以自訂設定必須註冊進那份檔案。安裝步驟（訓練 Colab 與部署 server 都要做同一份）：

  1) 複製 openarm_policy.py  →  openpi/src/openpi/policies/openarm_policy.py
  2) 編輯 openpi/src/openpi/training/config.py：
     (a) 檔案上方 import 區加一行：
             from openpi.policies import openarm_policy
     (b) 把本檔「A) LeRobotOpenarmDataConfig」整段類別，貼到其他 DataConfig 類別旁邊
         （例如 LeRobotLiberoDataConfig 後面）。
     (c) 把本檔「B) TrainConfig(...)」那一項，加進 `_CONFIGS = [ ... ]` list 裡
         （放在其他 pi05_* 設定旁）。

之後：
  訓練    ：uv run scripts/compute_norm_stats.py --config-name pi05_openarm_lora
            XLA_PYTHON_CLIENT_MEM_FRACTION=0.9 uv run scripts/train.py pi05_openarm_lora --exp-name=<名字> --overwrite
  部署    ：用同一個設定名 pi05_openarm_lora 載 checkpoint（見 openpi_openarm_server.py）——
            LoRA 不需 merge，server 用同一份 lora 設定重建模型直接載 checkpoint。

以下程式碼「不是」獨立可執行檔，只是要貼進 config.py 的兩段內容（依賴 config.py 內既有的
DataConfigFactory / DataConfig / _transforms / pi0_config / weight_loaders / ModelTransformFactory）。
"""

# =============================================================================
# A) 貼到 config.py 的 DataConfig 類別區（LeRobotLiberoDataConfig 附近）
# =============================================================================
"""
@dataclasses.dataclass(frozen=True)
class LeRobotOpenarmDataConfig(DataConfigFactory):
    # 是否把手臂關節轉成相對當前 state 的 delta（夾爪維持絕對值）。
    # pi0.5 base 以 delta 臂 + 絕對夾爪訓練；openarm 資料集存的是「絕對關節角」，
    # 故訓練時 DeltaActions 轉 delta、推論時 AbsoluteActions 用當下 state 加回絕對角。
    use_delta_joint_actions: bool = True
    # "prompt" 不存在時的預設語言指令。
    default_prompt: str | None = None

    @override
    def create(self, assets_dirs: pathlib.Path, model_config: _model.BaseModelConfig) -> DataConfig:
        # repack「只在訓練」把資料集 dotted 鍵改名成推論時 client 送的鍵；推論不套 repack。
        # 相機對映：side→cam_high(第三人稱)、left/right_gripper→左右腕。與 openarm_io.py 一致。
        repack_transform = _transforms.Group(
            inputs=[
                _transforms.RepackTransform(
                    {
                        "images": {
                            "cam_high": "observation.images.side",
                            "cam_left_wrist": "observation.images.left_gripper",
                            "cam_right_wrist": "observation.images.right_gripper",
                        },
                        "state": "observation.state",
                        "actions": "action",
                    }
                )
            ]
        )

        data_transforms = _transforms.Group(
            inputs=[openarm_policy.OpenarmInputs(model_type=model_config.model_type)],
            outputs=[openarm_policy.OpenarmOutputs()],
        )

        if self.use_delta_joint_actions:
            # canonical 16 維 = [L1..L7 臂, L夾, R1..R7 臂, R夾]
            # → 7 臂 delta、1 夾爪絕對、7 臂 delta、1 夾爪絕對
            delta_action_mask = _transforms.make_bool_mask(7, -1, 7, -1)
            data_transforms = data_transforms.push(
                inputs=[_transforms.DeltaActions(delta_action_mask)],
                outputs=[_transforms.AbsoluteActions(delta_action_mask)],
            )

        model_transforms = ModelTransformFactory(default_prompt=self.default_prompt)(model_config)

        return dataclasses.replace(
            self.create_base_config(assets_dirs, model_config),
            repack_transforms=repack_transform,
            data_transforms=data_transforms,
            model_transforms=model_transforms,
        )
"""

# =============================================================================
# B) 加進 config.py 的 `_CONFIGS = [ ... ]` list
# =============================================================================
"""
    TrainConfig(
        name="pi05_openarm_lora",
        # pi0.5 + LoRA（paligemma 2B + action expert 300M 都走 lora 變體）。
        model=pi0_config.Pi0Config(
            pi05=True,
            paligemma_variant="gemma_2b_lora",
            action_expert_variant="gemma_300m_lora",
        ),
        data=LeRobotOpenarmDataConfig(
            repo_id="freshpapaa/iclab_openarm_pick_up_greenpipper",
            base_config=DataConfig(prompt_from_task=True),
            default_prompt="pick up the green pepper and place it in the black basket",
        ),
        weight_loader=weight_loaders.CheckpointWeightLoader(
            "gs://openpi-assets/checkpoints/pi05_base/params"
        ),
        num_train_steps=30_000,
        # A100 40GB 從 16 起步；OOM 就往下調 16→8→4。A100 80GB 可到 32+。
        batch_size=16,
        # LoRA：凍結非 lora 參數（filter 要和上面 model 的 lora 變體一致）。
        freeze_filter=pi0_config.Pi0Config(
            pi05=True,
            paligemma_variant="gemma_2b_lora",
            action_expert_variant="gemma_300m_lora",
        ).get_freeze_filter(),
        # LoRA 關掉 EMA。
        ema_decay=None,
    ),
"""
