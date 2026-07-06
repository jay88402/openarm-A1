#!/usr/bin/env python3
"""把 openarm 的 pi0.5 LoRA 設定裝進一份 openpi checkout（idempotent，可重複執行）。

做三件事：
  1) 複製 openarm_policy.py → <openpi>/src/openpi/policies/openarm_policy.py
  2) 在 config.py import 區加 `import openpi.policies.openarm_policy as openarm_policy`
  3) 在 config.py 插入 LeRobotOpenarmDataConfig 類別 + pi05_openarm_lora 的 TrainConfig

用法：
  python apply_openarm_config.py --openpi /path/to/openpi
（訓練 Colab、部署 server 兩邊都要對各自的 openpi checkout 跑一次。）
"""
import argparse
import pathlib
import shutil
import sys

DATASET_REPO = "freshpapaa/iclab_openarm_pick_up_greenpipper"
DEFAULT_PROMPT = "pick up the green pepper and place it in the black basket"

IMPORT_LINE = "import openpi.policies.openarm_policy as openarm_policy\n"
IMPORT_ANCHOR = "import openpi.policies.aloha_policy as aloha_policy\n"

DATA_CONFIG_CLASS = '''

@dataclasses.dataclass(frozen=True)
class LeRobotOpenarmDataConfig(DataConfigFactory):
    """openarm_dual（16 維、3 相機）pi0.5 微調的資料設定。見 openarm_pi05_openpi_deploy/。"""

    # 手臂關節轉 delta（夾爪維持絕對）。pi0.5 base 以此表示訓練；openarm 資料存絕對角，
    # 故訓練 DeltaActions→delta、推論 AbsoluteActions 用當下 state 加回絕對角。
    use_delta_joint_actions: bool = True
    default_prompt: str | None = None

    @override
    def create(self, assets_dirs: pathlib.Path, model_config: _model.BaseModelConfig) -> DataConfig:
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
            # canonical 16 = [L1..L7 臂, L夾, R1..R7 臂, R夾] → 7 delta,1 abs,7 delta,1 abs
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
'''

TRAIN_CONFIG_ENTRY = f'''    TrainConfig(
        name="pi05_openarm_lora",
        model=pi0_config.Pi0Config(
            pi05=True,
            paligemma_variant="gemma_2b_lora",
            action_expert_variant="gemma_300m_lora",
        ),
        data=LeRobotOpenarmDataConfig(
            repo_id="{DATASET_REPO}",
            base_config=DataConfig(prompt_from_task=True),
            default_prompt="{DEFAULT_PROMPT}",
        ),
        weight_loader=weight_loaders.CheckpointWeightLoader(
            "gs://openpi-assets/checkpoints/pi05_base/params"
        ),
        num_train_steps=30_000,
        batch_size=16,  # A100 40GB 起步；OOM 就 16→8→4。80GB 可到 32+
        freeze_filter=pi0_config.Pi0Config(
            pi05=True,
            paligemma_variant="gemma_2b_lora",
            action_expert_variant="gemma_300m_lora",
        ).get_freeze_filter(),
        ema_decay=None,
    ),
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--openpi", required=True, help="openpi checkout 根目錄")
    args = ap.parse_args()

    root = pathlib.Path(args.openpi).resolve()
    here = pathlib.Path(__file__).resolve().parent
    policies_dir = root / "src" / "openpi" / "policies"
    config_path = root / "src" / "openpi" / "training" / "config.py"
    if not config_path.exists():
        sys.exit(f"找不到 {config_path}，--openpi 路徑對嗎？")

    # 1) 複製 transforms
    shutil.copy2(here / "openarm_policy.py", policies_dir / "openarm_policy.py")
    print("✓ 複製 openarm_policy.py →", policies_dir / "openarm_policy.py")

    text = config_path.read_text()

    if "pi05_openarm_lora" in text:
        print("✓ config.py 已含 pi05_openarm_lora，略過注入（idempotent）")
        return

    # 2) import
    if IMPORT_LINE not in text:
        if IMPORT_ANCHOR not in text:
            sys.exit("找不到 aloha_policy import 錨點，openpi 版本結構有變，請手動注入。")
        text = text.replace(IMPORT_ANCHOR, IMPORT_ANCHOR + IMPORT_LINE, 1)

    # 3) 類別（插在 `_CONFIGS = [` 之前）
    marker = "_CONFIGS = ["
    if marker not in text:
        sys.exit("找不到 `_CONFIGS = [`，openpi 版本結構有變，請手動注入。")
    text = text.replace(marker, DATA_CONFIG_CLASS + "\n\n" + marker, 1)

    # 4) TrainConfig（插在 `_CONFIGS = [` 之後）
    text = text.replace(marker, marker + "\n" + TRAIN_CONFIG_ENTRY, 1)

    config_path.write_text(text)
    print("✓ 已注入 LeRobotOpenarmDataConfig + pi05_openarm_lora 到 config.py")
    print("  驗證：python -c \"from openpi.training import config as c; c.get_config('pi05_openarm_lora'); print('ok')\"")


if __name__ == "__main__":
    main()
