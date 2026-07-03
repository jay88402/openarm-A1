











#!/usr/bin/env python3
"""
follower_dataset_writer_server.py - 桌機端 LeRobot 資料集寫入服務（雙機收集）。

搭配筆電端 follower_data_collect_lerobot_gui.py 使用：
  筆電只管收資料（ROS2 + 相機 + GUI），按「儲存」時把整段 episode（影像 JPEG 壓縮）
  透過 ZMQ 送到這台桌機；桌機把 episode 排進佇列，由背景 worker 逐一用 GPU 硬體編碼
  （NVENC，vcodec="auto" 自動選）寫進 LeRobotDataset。

  - 桌機不需要 ROS2；只需要 lerobot（+ pyzmq）與有 nvenc 的 ffmpeg（沒有也能軟編 fallback）。
  - 這台是「唯一持有 LeRobotDataset」的一方（避免雙寫）；資料集累積在 --root。

線路協定（ZMQ REP，pickle）：
  hello  {camera_keys}          → 建立/載入 dataset，回權威 camera_keys + written/queued
  begin  {task}                 → 開一個 staging，回 sid
  append {sid, states, actions, images{cam:[jpg,...]}}  → 累積一批 frames
  commit {sid, task?}           → 整段丟進佇列（立即回），回 written/queued；
                                   可帶 task 覆蓋 begin 時的任務文字（邊錄邊送時
                                   begin 發生在錄製開始，使用者可能事後才改文字）
  abort  {sid}                  → 丟棄 staging
  status {}                     → 回 written/queued
  ping   {}                     → 存活檢查

啟動：
  conda activate lerobot310
  python follower_dataset_writer_server.py --bind 0.0.0.0:5556
"""

import argparse
import queue
import threading
import time
import uuid

from follower_lerobot_common import (
    Config,
    LeRobotWriter,
    jpeg_decode,
    recv_obj,
    send_obj,
)


# 桌機端用來組 episode 的空緩衝（欄位語義同筆電，但影像先存 JPEG bytes，commit 後由 worker 解碼）
def _empty_episode(task):
    return {
        'task': task,
        'states': [],
        'actions': [],
        'left_gripper_images': [],
        'right_gripper_images': [],
        'side_images': [],
    }


_CAM_FIELD = {
    Config.LEFT_GRIPPER_CAM_KEY: 'left_gripper_images',
    Config.RIGHT_GRIPPER_CAM_KEY: 'right_gripper_images',
    Config.SIDE_CAM_KEY: 'side_images',
}

# 超過這麼久沒有任何 append/commit 的 staging 視為孤兒（筆電斷線後 abort 不到的遺留），
# 在下一次 begin 時清掉，避免整段 JPEG 永久佔記憶體。邊錄邊送的正常 staging
# 每 ~0.5s 就有 append，不會誤殺。
STAGING_STALE_S = 600


class WriterService:
    def __init__(self, bind, root, repo_id):
        self.bind = bind
        self.root = root
        self.repo_id = repo_id

        self.writer = None                 # 首次 hello 才依 camera_keys 建立
        self._writer_lock = threading.Lock()
        self.staging = {}                  # sid -> {"ep": episode dict, "ts": 最後活動時間}

        self.q = queue.Queue()             # 待寫入佇列（decoded 前的 episode dict）
        self._counter_lock = threading.Lock()
        self.written = 0                   # 已成功寫入資料集的 episode 數
        self.pending = 0                   # 已 commit、尚未寫完的 episode 數（佇列中+處理中）

        self._run = True
        self.worker = threading.Thread(target=self._worker_loop, daemon=True)
        self.worker.start()

    # ---------- ZMQ 主迴圈（單執行緒，處理來自筆電的請求）----------
    def serve(self):
        import zmq
        ctx = zmq.Context()
        sock = ctx.socket(zmq.REP)
        sock.bind(f"tcp://{self.bind}")
        print(f"[writer] listening on tcp://{self.bind}")
        print(f"[writer] dataset root = {self.root}  repo_id = {self.repo_id}")
        try:
            while self._run:
                try:
                    req = recv_obj(sock)
                    resp = self._handle(req)
                except Exception as e:  # noqa: BLE001  單一請求失敗不該讓 server 掛掉
                    import traceback
                    traceback.print_exc()
                    resp = {"ok": False, "error": repr(e)}
                try:
                    send_obj(sock, resp)
                except Exception:  # noqa: BLE001
                    pass
        finally:
            sock.close(0)
            ctx.term()

    def _counts(self):
        with self._counter_lock:
            return {"written": self.written, "queued": self.pending}

    def _ensure_writer(self, camera_keys):
        with self._writer_lock:
            if self.writer is None:
                print(f"[writer] 建立/載入資料集，camera_keys={camera_keys}")
                self.writer = LeRobotWriter(self.root, self.repo_id, camera_keys)
                with self._counter_lock:
                    self.written = self.writer.num_episodes
            return self.writer.camera_keys

    def _handle(self, req):
        cmd = req.get("cmd")

        if cmd == "ping":
            return {"ok": True, **self._counts()}

        if cmd == "status":
            return {"ok": True, **self._counts()}

        if cmd == "hello":
            cam_keys = self._ensure_writer(req.get("camera_keys", []))
            return {"ok": True, "camera_keys": list(cam_keys), **self._counts()}

        if cmd == "begin":
            if self.writer is None:
                return {"ok": False, "error": "尚未 hello（dataset 未建立）"}
            self._sweep_stale_staging()
            sid = uuid.uuid4().hex
            self.staging[sid] = {"ep": _empty_episode(req.get("task", Config.DEFAULT_TASK)),
                                 "ts": time.time()}
            return {"ok": True, "sid": sid}

        if cmd == "append":
            sid = req.get("sid")
            entry = self.staging.get(sid)
            if entry is None:
                return {"ok": False, "error": f"未知 sid={sid}（可能已逾時/abort）"}
            entry["ts"] = time.time()
            ep = entry["ep"]
            ep['states'].extend(req.get("states", []))
            ep['actions'].extend(req.get("actions", []))
            for cam_key, jpgs in req.get("images", {}).items():
                field = _CAM_FIELD.get(cam_key)
                if field is not None:
                    ep[field].extend(jpgs)
            return {"ok": True, "received": len(ep['states'])}

        if cmd == "commit":
            sid = req.get("sid")
            entry = self.staging.pop(sid, None)
            if entry is None:
                return {"ok": False, "error": f"未知 sid={sid}"}
            ep = entry["ep"]
            if req.get("task"):
                ep['task'] = req["task"]
            n = len(ep['states'])
            with self._counter_lock:
                self.pending += 1
            self.q.put(ep)
            print(f"[writer] queued episode sid={sid[:8]} frames={n} "
                  f"(pending={self.pending})")
            return {"ok": True, "frames": n, **self._counts()}

        if cmd == "abort":
            self.staging.pop(req.get("sid"), None)
            return {"ok": True}

        return {"ok": False, "error": f"未知 cmd={cmd}"}

    def _sweep_stale_staging(self):
        """清掉久未活動的孤兒 staging（筆電斷線後 abort 不到的遺留）。"""
        now = time.time()
        for sid in [s for s, e in self.staging.items()
                    if now - e["ts"] > STAGING_STALE_S]:
            n = len(self.staging.pop(sid)["ep"]["states"])
            print(f"[writer] 清除孤兒 staging sid={sid[:8]}（frames={n}，"
                  f"超過 {STAGING_STALE_S}s 無活動）")

    # ---------- 背景 worker：解 JPEG → 用 GPU 編碼寫入 ----------
    def _worker_loop(self):
        while self._run or not self.q.empty():
            try:
                ep = self.q.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                t0 = time.time()
                decoded = {
                    'states': ep['states'],
                    'actions': ep['actions'],
                    'left_gripper_images': [jpeg_decode(b) for b in ep['left_gripper_images']],
                    'right_gripper_images': [jpeg_decode(b) for b in ep['right_gripper_images']],
                    'side_images': [jpeg_decode(b) for b in ep['side_images']],
                }
                with self._writer_lock:
                    n = self.writer.save_episode(decoded, ep['task'])
                    total = self.writer.num_episodes
                with self._counter_lock:
                    self.written = total
                    self.pending = max(0, self.pending - 1)
                print(f"[writer] wrote episode frames={n} dt={time.time()-t0:.1f}s "
                      f"(total={total}, pending={self.pending})")
            except Exception as e:  # noqa: BLE001
                import traceback
                traceback.print_exc()
                with self._counter_lock:
                    self.pending = max(0, self.pending - 1)
                print(f"[writer] 寫入失敗，跳過此 episode：{e}")
            finally:
                self.q.task_done()

    def shutdown(self):
        print("[writer] 收到結束訊號，等佇列排空後 finalize …")
        self._run = False
        self.q.join()  # 等 worker 把佇列寫完
        if self.writer is not None:
            with self._writer_lock:
                try:
                    self.writer.finalize()
                    print(f"[writer] finalize 完成，total_episodes={self.writer.num_episodes}")
                except Exception as e:  # noqa: BLE001
                    print(f"[writer] finalize 略過：{e}")


def main():
    ap = argparse.ArgumentParser(description="桌機端 LeRobot 資料集寫入服務（雙機收集）")
    ap.add_argument("--bind", default=None,
                    help=f"ZMQ REP bind（預設 0.0.0.0:{Config.REMOTE_WRITER.split(':')[-1]}）")
    ap.add_argument("--root", default=Config.DATASET_DIR, help="LeRobot 資料集根目錄")
    ap.add_argument("--repo-id", default=Config.REPO_ID, help="LeRobot repo_id")
    args = ap.parse_args()

    bind = args.bind or f"0.0.0.0:{Config.REMOTE_WRITER.split(':')[-1]}"

    print("=" * 70)
    print("  Follower Dataset Writer Service（桌機端，GPU 編碼）")
    print("=" * 70)
    svc = WriterService(bind=bind, root=args.root, repo_id=args.repo_id)
    try:
        svc.serve()
    except KeyboardInterrupt:
        print()
    finally:
        svc.shutdown()


if __name__ == "__main__":
    main()
