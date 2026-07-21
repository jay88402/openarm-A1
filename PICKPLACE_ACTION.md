# PickPlaceSegment Action 交接文件

分段取放的 ROS 2 action。**一個 goal = 一段動作**（PICK 或 PLACE），不是一整個取放任務。

- Action 名稱：`/pickplace_segment`
- 型別：`openarm_interfaces/action/PickPlaceSegment`
- Server：`openarm_deploy/openarm_deploy/pickplace_action_server.py`

PICK succeed 後 server 進 idle，夾爪維持閉合抓著物件、手臂凍結在最後一筆指令，直到你送出 PLACE goal。兩個 goal 之間可以隔任意久。

---

## 輸入（Goal）

| 欄位 | 型別 | 說明 |
|---|---|---|
| `task_key` | `string` | `openarm_data.common.TASKS` 的鍵（`yarn` / `red_can` / `greenpepper` / …）。語言指令由 server 查表，確保與訓練資料一字不差 |
| `segment` | `uint8` | `SEGMENT_PICK = 1` / `SEGMENT_PLACE = 2` |
| `execute` | `bool` | true 才真的發 `/arm_command` + `/gripper_command` |
| `timeout_sec` | `float64` | 這一段的最長時間；`<= 0` 用節點參數 `default_timeout_sec`（預設 120s） |

**⚠️ `execute` 是雙保險**：節點參數 `execute` 與 goal 的 `execute` 取 AND，**兩邊都是 true** 才會動手臂。預設 dry-run。

**goal 被 REJECT 的情況**：runtime 未就緒（相機 / state 沒到齊）、`task_key` 不在 `TASKS`、`segment` 不是 1 或 2、已有一段在執行中（手臂只有一支，一次只跑一個 goal）。

---

## Feedback

5 Hz 發送（控制迴圈 20Hz，每 4 拍發一次）。

| 欄位 | 型別 | 說明 |
|---|---|---|
| `stage` | `uint8` | 見下表 |
| `detail` | `string` | 人看的階段說明，可直接印 |
| `grip_rad` | `float64` | 夾爪角。**0 = 全合，越負越開** |
| `lift_delta` | `float64` | pick：j4 相對「夾住當下」的抬升量；未夾住時為 0 |
| `home_dist` | `float64` | 七關節距 home（全 0）的 L2 |
| `elapsed_sec` | `float64` | 這一段已經過的秒數 |

| stage | 值 | 段別 | 含義 |
|---|---|---|---|
| `STAGE_OPENING` | 0 | pick | 等夾爪張開 |
| `STAGE_GRASPED` | 1 | pick | 已夾住物件，等 j4 抬升 |
| `STAGE_LIFTING` | 2 | pick | 抬升條件成立中，確認秒數倒數 |
| `STAGE_CARRYING` | 3 | place | 搬運中，等夾爪張開放掉物件 |
| `STAGE_RELEASED` | 4 | place | 已放掉，等手臂收回 home |
| `STAGE_HOMING` | 5 | place | home 條件成立中，確認秒數倒數 |

進度大致對應：pick 走 `OPENING → GRASPED → LIFTING → succeed`，place 走 `CARRYING → RELEASED → HOMING → succeed`。偵測到夾空或中途放掉時 pick 會退回 `OPENING` 重來。

卡住時看哪個欄位：停在 `OPENING` → 看 `grip_rad` 有沒有到 -0.30；停在 `GRASPED` → 看 `lift_delta` 離門檻 0.40 還差多少；place 停在 `RELEASED` → 看 `home_dist` 是否 <= 0.50。

---

## CLI 範例

```bash
# PICK
ros2 action send_goal /pickplace_segment openarm_interfaces/action/PickPlaceSegment \
    "{task_key: yarn, segment: 1, execute: true}" --feedback

# PLACE
ros2 action send_goal /pickplace_segment openarm_interfaces/action/PickPlaceSegment \
    "{task_key: yarn, segment: 2, execute: true}" --feedback
```

> YAML goal 裡**不能**寫 `segment: SEGMENT_PICK`，只能填 `1` / `2`——ROS 2 的常數是編譯期產生的 class attribute，CLI 的 YAML 解析不認得。

---

## Python 範例

```python
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from openarm_interfaces.action import PickPlaceSegment

STAGE_NAMES = {
    0: "OPENING", 1: "GRASPED", 2: "LIFTING",
    3: "CARRYING", 4: "RELEASED", 5: "HOMING",
}


class PickPlaceCaller(Node):
    def __init__(self):
        super().__init__("pickplace_caller")
        self.client = ActionClient(self, PickPlaceSegment, "pickplace_segment")

    def run_segment(self, task_key, segment, timeout_sec=0.0):
        """跑完一段，回 Result。server 一次只收一個 goal，所以要序列呼叫。"""
        self.client.wait_for_server()

        goal = PickPlaceSegment.Goal()
        goal.task_key = task_key
        goal.segment = segment          # 用常數，不要寫裸數字
        goal.execute = True             # 仍需節點參數 execute:=true 才會真的動
        goal.timeout_sec = timeout_sec  # 0 = 用節點預設

        send_future = self.client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()

        if not handle.accepted:
            raise RuntimeError(f"goal 被拒絕：{task_key} segment={segment}")

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().result

    def _on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"[{STAGE_NAMES.get(fb.stage, fb.stage)}] {fb.detail} "
            f"grip={fb.grip_rad:.2f} lift={fb.lift_delta:+.2f} "
            f"home={fb.home_dist:.2f} t={fb.elapsed_sec:.1f}s")


def main():
    rclpy.init()
    node = PickPlaceCaller()
    G, R = PickPlaceSegment.Goal, PickPlaceSegment.Result

    try:
        res = node.run_segment("yarn", G.SEGMENT_PICK)
        if not res.success:
            # RESULT_TIMEOUT 時 message 會寫停在哪個階段
            node.get_logger().error(f"PICK 失敗（code={res.result_code}）：{res.message}")
            return

        node.get_logger().info(f"PICK 完成，耗時 {res.elapsed_sec:.1f}s")
        # ── 這裡是 idle：夾爪抓著物件不動，可以慢慢跑視覺確認 / 問人 / 排程 ──

        res = node.run_segment("yarn", G.SEGMENT_PLACE)
        node.get_logger().info(f"PLACE {'完成' if res.success else '失敗'}：{res.message}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
```

Result 欄位：`success`、`result_code`（`RESULT_DETECTED = 0` / `RESULT_CANCELED = 1` / `RESULT_TIMEOUT = 2`）、`message`、`final_state`（右臂 8 維 `[j1..j7, grip]`）、`elapsed_sec`。逾時的 goal 是 `abort()`，不是 succeed。

要中途停止就對 handle 呼叫 `cancel_goal_async()`——server 會凍結在最後一筆指令（夾爪維持現狀），回 `RESULT_CANCELED`。
