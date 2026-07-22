#!/usr/bin/env python3
"""
OpenArm 分段取放 — ROS2 action server（右臂-only 8 維 ckpt）。

一個 goal = 一段：

    PICK goal ──偵測到夾住+抬升──▶ succeed ──▶ idle（凍結指令、夾爪抓著物件）
                                                 │ 上層決策：放置？重夾？換任務？
                                    PLACE goal ◀─┘
    PLACE goal ──偵測到放掉+回正──▶ succeed ──▶ idle

「HOLD」在這裡不是一個階段，而是「沒有 goal 在跑」的自然狀態：控制迴圈持續以
Cfg.CONTROL_HZ 送出最後一筆關節指令，手臂與夾爪就停在原位抓著物件，直到下一個 goal。
所以兩個 goal 之間可以隔任意久，上層要先跑視覺確認、要問人、要排程都行。

與 console 互動版（smolvla_pickplace_client）共用 openarm_deploy.pickplace_core 的偵測器與
RTC 排程——完成判定的閾值與依據見該模組檔頭。console 版保留給手動除錯用。

  # server 端（單機就在本機，跨機則在 GPU 機）
  ros2 run openarm_server smolvla_policy_server --ckpt <8維ckpt> --host 0.0.0.0 --port 5555
  # Jetson（先 dry-run 只印不發）
  ros2 run openarm_deploy pickplace_action_server --ros-args -p server:=<GPU機IP>:5555
  # 接馬達：節點參數與 goal 都要開（雙保險）
  ros2 run openarm_deploy pickplace_action_server --ros-args -p server:=<IP>:5555 -p execute:=true

  # 送 goal（segment: 1=PICK, 2=PLACE）
  ros2 action send_goal /pickplace_segment openarm_interfaces/action/PickPlaceSegment \\
      "{task_key: yarn, segment: 1, execute: true}" --feedback
"""
import threading
import time

import numpy as np

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from openarm_interfaces.action import PickPlaceSegment

from openarm_deploy.arm_io import Cfg, USBCameras, OpenArmIO, CameraMonitor
from openarm_deploy.pickplace_core import (
    AGGREGATE_FUNCTIONS, DetectorParams, PickDetector, PickPlaceRuntime, PlaceDetector,
    ZMQLink, load_tasks,
)


class PickPlaceActionServer(Node):
    def __init__(self, io):
        super().__init__("pickplace_action_server")
        self.io = io

        # ---- 節點參數（預設值與 console 版的 argparse 一致）----
        p = self.declare_parameter
        p("server", "")                       # ZMQ policy server host:port（必填）
        p("execute", False)                   # 節點層總開關；與 goal.execute 取 AND
        p("actions_per_chunk", 50)
        p("max_step_rad", 0.15)               # 安全：單步每關節相對上一筆指令的最大變化
        p("aggregate_fn", "weighted_average")  # RTC 重疊 timestep 的融合函式
        p("chunk_threshold", 0.5)             # 佇列剩餘比例 <= 此值才送新觀測
        p("monitor", False)                   # tkinter 即時預覽相機
        p("default_timeout_sec", 120.0)       # goal.timeout_sec <= 0 時採用
        # 偵測閾值（依據見 pickplace_core 檔頭；夾爪 0 rad = 全合，越負越開）
        d = DetectorParams()
        for name in DetectorParams.__dataclass_fields__:
            p(name, getattr(d, name))

        self.server_addr = self.get_parameter("server").value
        if not self.server_addr:
            raise SystemExit("✗ 必須指定 policy server：--ros-args -p server:=<host>:<port>")
        agg = self.get_parameter("aggregate_fn").value
        if agg not in AGGREGATE_FUNCTIONS:
            raise SystemExit(f"✗ aggregate_fn={agg!r} 無效，可選 {list(AGGREGATE_FUNCTIONS)}")
        self.node_execute = self.get_parameter("execute").value
        self.default_timeout = self.get_parameter("default_timeout_sec").value
        self.det_params = DetectorParams(
            **{name: self.get_parameter(name).value
               for name in DetectorParams.__dataclass_fields__})

        # ---- 任務表（語言指令的唯一真實來源 = 收資料端 TASKS）----
        self.tasks = {k: (pick, place) for k, pick, place in load_tasks()}
        self.get_logger().info(f"可用任務：{', '.join(self.tasks)}")

        self.rt = None                        # bring_up() 之後才有
        self.cams = self.link = self.monitor = None
        self._busy = threading.Lock()         # 一次只跑一個 goal
        self._ctrl_run = True
        self._ctrl_thread = None

        # execute_callback 會阻塞整段動作（可能數十秒），取消請求與 goal 請求必須能同時
        # 被服務 → ReentrantCallbackGroup + MultiThreadedExecutor，缺一則取消會沒反應。
        self._action = ActionServer(
            self, PickPlaceSegment, "pickplace_segment",
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=ReentrantCallbackGroup(),
        )

    # =====================================================================
    # 啟動：相機 + ZMQ + runtime + 控制迴圈
    # =====================================================================
    def bring_up(self):
        log = self.get_logger()
        self.cams = USBCameras(Cfg.RIGHT_CAM_KEYS)
        missing = [k for k in Cfg.RIGHT_CAM_KEYS if k not in self.cams.keys]
        if missing:
            raise SystemExit(f"✗ 缺相機 {missing}（ckpt 需要 {Cfg.RIGHT_CAM_KEYS}）")

        log.info("等 /follower_*_state + /follower_gripper_state 與相機 …")
        while rclpy.ok() and not (self.io.ready()
                                  and all(self.cams.get(k) is not None
                                          for k in self.cams.keys)):
            time.sleep(0.1)
        if not rclpy.ok():
            return

        if self.get_parameter("monitor").value:
            self.monitor = CameraMonitor(self.cams)
        self.link = ZMQLink(self.server_addr)
        self.rt = PickPlaceRuntime(
            self.io, self.cams, self.link,
            actions_per_chunk=self.get_parameter("actions_per_chunk").value,
            max_step_rad=self.get_parameter("max_step_rad").value,
            aggregate_fn=self.get_parameter("aggregate_fn").value,
            chunk_threshold=self.get_parameter("chunk_threshold").value,
            execute=False,                    # 每個 goal 開始時才依 goal.execute 設定
            log=log.info,
        )
        self.rt.start()
        self._ctrl_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._ctrl_thread.start()
        log.info(f"就緒：action /pickplace_segment，節點 execute={self.node_execute}"
                 f"{'' if self.node_execute else '（dry-run，不會發關節命令）'}")

    def _control_loop(self):
        """永遠以 Cfg.CONTROL_HZ 跑，不管有沒有 goal。

        沒有 goal 時 runtime 是 idle：不推論、每拍重送最後一筆指令——這就是原 console 版
        HOLD 的行為（夾爪維持閉合抓著物件）。停掉這個迴圈手臂就會失去命令來源。
        """
        while self._ctrl_run and rclpy.ok():
            t0 = time.time()
            try:
                self.rt.step()
            except Exception as e:  # noqa: BLE001  單拍失敗不該讓控制迴圈死掉
                self.get_logger().error(f"control step error: {e!r}")
            dt = self.rt.period - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)

    # =====================================================================
    # Action 回呼
    # =====================================================================
    def _on_goal(self, goal):
        log = self.get_logger()
        if self.rt is None:
            log.warn("拒絕 goal：runtime 尚未就緒（相機/state 還沒到齊）")
            return GoalResponse.REJECT
        if goal.task_key not in self.tasks:
            log.warn(f"拒絕 goal：未知任務 {goal.task_key!r}，可用 {list(self.tasks)}")
            return GoalResponse.REJECT
        G = PickPlaceSegment.Goal
        if goal.segment not in (G.SEGMENT_PICK, G.SEGMENT_PLACE):
            log.warn(f"拒絕 goal：segment={goal.segment} 無效"
                     f"（{G.SEGMENT_PICK}=PICK, {G.SEGMENT_PLACE}=PLACE）")
            return GoalResponse.REJECT
        # 手臂只有一支：同時跑兩段沒有意義，且兩個 goal 會互相搶佇列
        if not self._busy.acquire(blocking=False):
            log.warn("拒絕 goal：已有一段在執行中（先取消現有 goal）")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        self.get_logger().info("收到取消請求")
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        R = PickPlaceSegment.Result
        req = goal_handle.request
        log = self.get_logger()
        is_pick = req.segment == PickPlaceSegment.Goal.SEGMENT_PICK
        pick_str, place_str = self.tasks[req.task_key]
        instruction = pick_str if is_pick else place_str
        det = (PickDetector if is_pick else PlaceDetector)(self.det_params, log=log.info)
        timeout = req.timeout_sec if req.timeout_sec > 0 else self.default_timeout
        # 雙保險：節點參數與 goal 都得開才真的動手臂
        execute = self.node_execute and req.execute

        seg_name = "PICK" if is_pick else "PLACE"
        log.info(f"[{seg_name}] {req.task_key}：「{instruction}」"
                 f"（timeout {timeout:.0f}s，execute={execute}）")
        self.rt.set_execute(execute)
        self.rt.set_phase("pick" if is_pick else "place", instruction)

        t0 = time.time()
        tick = 0
        try:
            while rclpy.ok():
                s = self.rt.obs_state()
                elapsed = time.time() - t0

                if goal_handle.is_cancel_requested:
                    log.info(f"[{seg_name}] 已取消，凍結在最後一筆指令")
                    goal_handle.canceled()
                    return self._result(R.RESULT_CANCELED, False, s, elapsed,
                                        f"{seg_name} 被取消")
                if det.update(s):
                    goal_handle.succeed()
                    return self._result(R.RESULT_DETECTED, True, s, elapsed,
                                        f"{seg_name} 完成")
                if elapsed > timeout:
                    stage, detail, _ = det.describe(s)
                    log.warn(f"[{seg_name}] 逾時 {timeout:.0f}s，停在：{detail}")
                    goal_handle.abort()
                    return self._result(R.RESULT_TIMEOUT, False, s, elapsed,
                                        f"{seg_name} 逾時：{detail}")

                if tick % 4 == 0:              # feedback 降到 5Hz，不跟著控制拍洗版
                    stage, detail, lift_delta = det.describe(s)
                    fb = PickPlaceSegment.Feedback()
                    fb.stage = stage
                    fb.detail = detail
                    fb.grip_rad = float(s[7])
                    fb.lift_delta = float(lift_delta)
                    fb.home_dist = float(np.linalg.norm(s[:7]))
                    fb.elapsed_sec = elapsed
                    goal_handle.publish_feedback(fb)
                tick += 1
                time.sleep(self.rt.period)

            goal_handle.abort()               # rclpy 關閉中
            return self._result(R.RESULT_CANCELED, False, self.rt.obs_state(),
                                time.time() - t0, "節點關閉")
        finally:
            # 不論結局都回 idle：停推論、凍結最後一筆指令（夾爪維持現狀）
            self.rt.set_phase("idle")
            self._busy.release()

    def _result(self, code, success, state, elapsed, message):
        r = PickPlaceSegment.Result()
        r.result_code = code
        r.success = success
        r.message = message
        r.final_state = [float(v) for v in np.asarray(state).reshape(-1)[:8]]
        r.elapsed_sec = float(elapsed)
        return r

    # =====================================================================
    def shutdown(self):
        self._ctrl_run = False
        if self._ctrl_thread is not None:
            self._ctrl_thread.join(timeout=1.0)
        if self.rt is not None:
            self.rt.stop()
        if self.monitor is not None:
            self.monitor.stop()
        if self.cams is not None:
            self.cams.stop()
        if self.link is not None:
            self.link.close()


def main():
    rclpy.init()
    io = OpenArmIO("openarm_pickplace_io")
    node = PickPlaceActionServer(io)

    # 兩個節點同一個 executor；execute_callback 長時間阻塞，必須 MultiThreaded 才能
    # 同時服務取消請求與 io 的 state 訂閱
    executor = MultiThreadedExecutor()
    executor.add_node(io)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.bring_up()
        while rclpy.ok():
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        io.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
