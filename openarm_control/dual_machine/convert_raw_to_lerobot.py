#!/usr/bin/env python3
"""convert_raw_to_lerobot.py - 把單機收的 raw episodes 批次轉成 LeRobotDataset。

搭配 follower_data_collect_lerobot_gui.py --local（LocalEpisodeSink）使用：
收資料時只落地 raw JPEG + npz（零編碼），事後在有 lerobot + GPU 的機器跑本腳本
慢慢做影片編碼。可安全重跑：成功轉完的 episode 目錄會移到 <raw>/converted/。

用法：
  conda activate /home/hungyu/miniconda3/envs/lerobot310
  python convert_raw_to_lerobot.py                 # 用預設目錄
  python convert_raw_to_lerobot.py --raw ~/follower_raw_episodes \
      --root ~/follower_lerobot_dataset --repo-id openarm/follower_dual
  # 只訓右臂：state/action 只留右臂 8 維、拿掉 left_gripper 相機；--task 可補漏設的任務描述
  python convert_raw_to_lerobot.py --right-only --task "pick up ..." \
      --raw ~/dataset_raw/red_can --root ~/follower_lerobot_dataset/xxx_right --repo-id openarm/xxx_right

雙機情境：筆電收完後把 raw 目錄 rsync 到桌機再跑本腳本，例如
  rsync -av 筆電:~/follower_raw_episodes/ ~/follower_raw_episodes/
"""

import argparse
import json
import shutil
import time
from pathlib import Path

import numpy as np

from follower_lerobot_common import Config, LeRobotWriter, jpeg_decode

_CAM_FIELD = {
    Config.LEFT_GRIPPER_CAM_KEY: 'left_gripper_images',
    Config.RIGHT_GRIPPER_CAM_KEY: 'right_gripper_images',
    Config.SIDE_CAM_KEY: 'side_images',
}


def split_mjpeg(path, lens):
    """依每格 byte 長度把串接的 mjpeg 檔切回 JPEG bytes list（len 0 → None 缺格）。"""
    path = Path(path)
    blob = path.read_bytes() if path.exists() else b""
    out, off = [], 0
    for n in lens:
        if n == 0:
            out.append(None)
        else:
            out.append(blob[off:off + n])
            off += n
    return out


def decode_stream(jpgs):
    """JPEG bytes list → RGB array list，缺格先向前補、開頭缺格向後補。
    整路全缺則維持 None（LeRobotWriter 會補黑格）。"""
    imgs = [jpeg_decode(b) if b else None for b in jpgs]
    last = None
    for i, im in enumerate(imgs):
        if im is None:
            imgs[i] = last
        else:
            last = im
    nxt = None
    for i in range(len(imgs) - 1, -1, -1):
        if imgs[i] is None:
            imgs[i] = nxt
        else:
            nxt = imgs[i]
    return imgs


def convert_all(raw_dir, dataset_root, repo_id,
                right_only=False, task_override=None, no_move=False):
    raw = Path(raw_dir).expanduser()
    episodes = sorted(d for d in raw.glob("ep_*") if d.is_dir())
    if not episodes:
        print(f"{raw} 沒有待轉的 episode（ep_*）")
        return 0, 0

    done_dir = raw / "converted"
    if not no_move:
        done_dir.mkdir(exist_ok=True)

    meta0 = json.loads((episodes[0] / "meta.json").read_text())
    cam_keys = list(meta0["camera_keys"])
    joint_names = None
    if right_only:
        # 只留右臂：state/action 取後 8 維，左夾爪相機（裝在停放的左手上）一併拿掉
        joint_names = Config.RIGHT_JOINT_NAMES
        if Config.LEFT_GRIPPER_CAM_KEY in cam_keys:
            cam_keys.remove(Config.LEFT_GRIPPER_CAM_KEY)
        print(f"[convert] right-only：state/action 8 維（右臂），相機 {cam_keys}")
    writer = LeRobotWriter(dataset_root, repo_id, cam_keys,
                           joint_names=joint_names, fps=meta0.get("fps"))

    ok = fail = 0
    for d in episodes:
        try:
            t0 = time.time()
            meta = json.loads((d / "meta.json").read_text())
            data = np.load(d / "data.npz")
            states, actions = data['states'], data['actions']
            if right_only:
                states = states[:, Config.NUM_JOINTS_PER_ARM:]
                actions = actions[:, Config.NUM_JOINTS_PER_ARM:]
            episode = {
                'states': list(states),
                'actions': list(actions),
                'left_gripper_images': [],
                'right_gripper_images': [],
                'side_images': [],
            }
            for key in meta["camera_keys"]:
                if key not in writer.camera_keys:
                    continue  # right-only 拿掉的相機不必解碼
                lens = data[f"jpg_lens_{key}"].tolist()
                jpgs = split_mjpeg(d / f"{key}.mjpeg", lens)
                episode[_CAM_FIELD[key]] = decode_stream(jpgs)
            n = writer.save_episode(
                episode, task_override or meta.get("task") or Config.DEFAULT_TASK)
            if not no_move:
                shutil.move(str(d), str(done_dir / d.name))
            ok += 1
            print(f"[convert] {d.name}: {n} frames dt={time.time() - t0:.1f}s"
                  f"（{ok}/{len(episodes)}）")
        except Exception as e:  # noqa: BLE001  單段失敗不擋整批，留在原地待查
            import traceback
            traceback.print_exc()
            fail += 1
            print(f"[convert] {d.name} 失敗，保留原地：{e}")

    writer.finalize()
    print(f"完成：成功 {ok}，失敗 {fail}，資料集 episodes={writer.num_episodes}")
    return ok, fail


def main():
    ap = argparse.ArgumentParser(description="raw episodes → LeRobotDataset 批次轉檔")
    ap.add_argument("--raw", default=Config.RAW_EPISODES_DIR,
                    help=f"raw episodes 目錄（預設 {Config.RAW_EPISODES_DIR}）")
    ap.add_argument("--root", default=Config.DATASET_DIR,
                    help=f"LeRobot 資料集根目錄（預設 {Config.DATASET_DIR}）")
    ap.add_argument("--repo-id", default=Config.REPO_ID,
                    help=f"LeRobot repo_id（預設 {Config.REPO_ID}）")
    ap.add_argument("--right-only", action="store_true",
                    help="只保留右臂：state/action 取右臂 8 維，並拿掉 left_gripper 相機")
    ap.add_argument("--task", default=None,
                    help="覆寫任務描述（例如 raw meta 忘了設 task 時）")
    ap.add_argument("--no-move", action="store_true",
                    help="轉完不搬到 converted/（重轉已轉過的資料用；小心重跑會重複寫入）")
    args = ap.parse_args()
    convert_all(args.raw, args.root, args.repo_id,
                right_only=args.right_only, task_override=args.task,
                no_move=args.no_move)


if __name__ == "__main__":
    main()
