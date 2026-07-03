#!/usr/bin/env python3
"""local_episode_sink.py - 單機收資料：episode 直接落地本機磁碟（raw JPEG + npz）。

與 EpisodeSender 同介面（duck-type），follower_data_collect_lerobot_gui.py 加
--local 時把「邊錄邊送」的目的地從桌機 ZMQ 換成本機磁碟：
  - 錄製中 append 的 JPEG bytes 直接串寫進 <ep>/<cam>.mjpeg（零編碼、零網路）
  - 「儲存」= 寫 data.npz + meta.json + rename 目錄，毫秒級完成
  - 「丟棄」= 刪掉暫存目錄
之後用 convert_raw_to_lerobot.py（桌機或任何有 lerobot 的機器）批次轉成 LeRobotDataset。

raw episode 目錄格式：
  ep_YYYYmmdd_HHMMSS_ffffff/
    left_gripper.mjpeg 等      # 該相機所有 JPEG frames 依序串接
    data.npz                   # states[N,16]、actions[N,16]、
                               # jpg_lens_<cam>[N]（每格 JPEG byte 數，0 = 缺格）
    meta.json                  # task / fps / camera_keys / num_frames / 解析度
_tmp_* 開頭 = 尚未 commit 的暫存（程式異常殘留可直接刪）。
"""

import json
import os
import shutil
from datetime import datetime
from pathlib import Path

import numpy as np

from follower_lerobot_common import Config, JPEG_QUALITY

_CAM_FIELD = {
    Config.LEFT_GRIPPER_CAM_KEY: 'left_gripper_images',
    Config.RIGHT_GRIPPER_CAM_KEY: 'right_gripper_images',
    Config.SIDE_CAM_KEY: 'side_images',
}


class LocalEpisodeSink:
    """與 EpisodeSender 同介面的本機磁碟落地端（begin/append_slice/commit/abort…）。

    磁碟寫入不會像網路一樣中斷，所以 ping 恆 True、queued 恆 0；
    GUI 的串流/重試機制原封不動地跑在上面，只是永遠走順路。
    """

    def __init__(self, root_dir, camera_keys):
        self.root = Path(os.path.expanduser(root_dir))
        self.root.mkdir(parents=True, exist_ok=True)
        self.camera_keys = list(camera_keys)
        self._sessions = {}  # sid -> {"dir", "task", "files", "lens", "states", "actions"}
        self.written = len([d for d in self.root.glob("ep_*") if d.is_dir()])
        self.queued = 0
        print(f"[sink] 單機模式：raw episodes → {self.root}（已存 {self.written} 段，"
              f"轉檔請跑 convert_raw_to_lerobot.py）")

    def cam_fields(self):
        return {k: _CAM_FIELD[k] for k in self.camera_keys if k in _CAM_FIELD}

    def ping(self):
        return True

    def status(self):
        return self.written, 0

    def begin(self, task):
        sid = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        d = self.root / f"_tmp_{sid}"
        d.mkdir(parents=True, exist_ok=True)
        self._sessions[sid] = {
            "dir": d,
            "task": task,
            "files": {k: open(d / f"{k}.mjpeg", "wb") for k in self.cam_fields()},
            "lens": {k: [] for k in self.cam_fields()},
            "states": [],
            "actions": [],
        }
        return sid

    def append_slice(self, sid, episode_data, start, end):
        s = self._sessions[sid]
        s["states"].extend(episode_data['states'][start:end])
        s["actions"].extend(episode_data['actions'][start:end])
        for key, field in self.cam_fields().items():
            buf = episode_data.get(field, [])
            f = s["files"][key]
            lens = s["lens"][key]
            for i in range(start, end):
                jpg = buf[i] if i < len(buf) else None
                if jpg is None:
                    lens.append(0)  # 缺格：轉檔時補相鄰格
                else:
                    f.write(jpg)
                    lens.append(len(jpg))

    def commit(self, sid, task):
        s = self._sessions.pop(sid)
        for f in s["files"].values():
            f.close()
        n = len(s["states"])
        np.savez(
            s["dir"] / "data.npz",
            states=np.asarray(s["states"], dtype=np.float32),
            actions=np.asarray(s["actions"], dtype=np.float32),
            **{f"jpg_lens_{k}": np.asarray(v, dtype=np.int64)
               for k, v in s["lens"].items()},
        )
        meta = {
            "task": task or s["task"],
            "fps": Config.TARGET_FPS,
            "camera_keys": list(self.cam_fields()),
            "num_frames": n,
            "jpeg_quality": JPEG_QUALITY,
            "width": Config.IMAGE_WIDTH,
            "height": Config.IMAGE_HEIGHT,
        }
        (s["dir"] / "meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=2))
        os.replace(s["dir"], self.root / f"ep_{sid}")  # rename = commit（原子）
        self.written += 1
        return n, self.written, 0

    def abort(self, sid):
        s = self._sessions.pop(sid, None)
        if s is None:
            return
        for f in s["files"].values():
            try:
                f.close()
            except Exception:  # noqa: BLE001
                pass
        shutil.rmtree(s["dir"], ignore_errors=True)

    def send_episode(self, episode_data, task, progress_cb=None):
        """整段落地（與 EpisodeSender.send_episode 同介面）。回傳 (frames, written, queued)。"""
        num_frames = len(episode_data['states'])
        if num_frames == 0:
            return 0, self.written, 0
        sid = self.begin(task)
        try:
            self.append_slice(sid, episode_data, 0, num_frames)
            if progress_cb:
                progress_cb(num_frames, num_frames)
            return self.commit(sid, task)
        except Exception:
            self.abort(sid)
            raise

    def close(self):
        for sid in list(self._sessions):
            self.abort(sid)
