"""OpenArm dual-arm (openarm_dual) input/output transforms for openpi pi0.5.

放進 openpi 套件裡使用：複製到 `openpi/src/openpi/policies/openarm_policy.py`
（訓練 Colab 與部署 server 都要有這支——見 openarm_config_entry.py 的安裝說明）。

改編自 openpi 官方 `libero_policy.py` / `aloha_policy.py` 的範本，改成 openarm_dual：
  - canonical 16 維 state/action = [左7臂, 左夾, 右7臂, 右夾]
  - 三個相機：side → 第三人稱(base)、left_gripper / right_gripper → 左右腕
與 openarm_smolvla_deploy/openarm_io.py 的 canonical 順序、相機鍵完全一致。
"""

import dataclasses

import einops
import numpy as np

from openpi import transforms
from openpi.models import model as _model


def make_openarm_example() -> dict:
    """給 compute_norm_stats / 測試用的一筆假輸入（推論時 client 送的格式）。"""
    return {
        "state": np.zeros(16, dtype=np.float32),
        "images": {
            "cam_high": np.random.randint(256, size=(480, 640, 3), dtype=np.uint8),
            "cam_left_wrist": np.random.randint(256, size=(480, 640, 3), dtype=np.uint8),
            "cam_right_wrist": np.random.randint(256, size=(480, 640, 3), dtype=np.uint8),
        },
        "prompt": "pick up the green pepper and place it in the black basket",
    }


def _parse_image(image) -> np.ndarray:
    """轉成 uint8 (H,W,C)。LeRobot 會以 float32 (C,H,W) 存，推論時 client 已送 uint8 (H,W,C)。"""
    image = np.asarray(image)
    if np.issubdtype(image.dtype, np.floating):
        image = (255 * image).astype(np.uint8)
    if image.shape[0] == 3:
        image = einops.rearrange(image, "c h w -> h w c")
    return image


@dataclasses.dataclass(frozen=True)
class OpenarmInputs(transforms.DataTransformFn):
    """把 openarm 觀測轉成 pi0.5 模型輸入格式。訓練與推論共用。"""

    # 決定用哪個模型（pi0 / pi0-FAST）。不要為自己的資料集改這個。
    model_type: _model.ModelType

    def __call__(self, data: dict) -> dict:
        # 三個相機 → base / 左腕 / 右腕。openarm 三個都是實體相機，mask 全 True。
        base_image = _parse_image(data["images"]["cam_high"])          # side（第三人稱）
        left_wrist = _parse_image(data["images"]["cam_left_wrist"])    # left_gripper
        right_wrist = _parse_image(data["images"]["cam_right_wrist"])  # right_gripper

        inputs = {
            # state 16 維直接傳；模型內部會 pad 到 action_dim(=32)。不要在這裡 pad。
            "state": data["state"],
            "image": {
                "base_0_rgb": base_image,
                "left_wrist_0_rgb": left_wrist,
                "right_wrist_0_rgb": right_wrist,
            },
            "image_mask": {
                "base_0_rgb": np.True_,
                "left_wrist_0_rgb": np.True_,
                "right_wrist_0_rgb": np.True_,
            },
        }

        # actions 只在訓練時存在（16 維；模型內部 pad 到 32）。
        if "actions" in data:
            inputs["actions"] = data["actions"]

        # 語言指令。base_config.prompt_from_task=True 時，訓練資料的 task 會被塞進 "prompt"。
        if "prompt" in data:
            inputs["prompt"] = data["prompt"]

        return inputs


@dataclasses.dataclass(frozen=True)
class OpenarmOutputs(transforms.DataTransformFn):
    """把模型輸出切回 openarm 的 16 維動作。僅推論用。"""

    def __call__(self, data: dict) -> dict:
        # 模型輸出被 pad 到 32 維，取前 16 維（openarm 真實動作維度）。
        return {"actions": np.asarray(data["actions"][..., :16])}
