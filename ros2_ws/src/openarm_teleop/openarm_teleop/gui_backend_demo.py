#!/usr/bin/env python3
"""
gui_backend_demo.py - openarm_gui --demo 用的假後端

不碰 ROS、不碰硬體、不開子程序。用途是在筆電上檢查兩頁式流程的版面、
步驟解鎖邏輯、緊急停止互動，然後才拿到 Orin 上接真硬體。

介面刻意與 gui_backend.SystemMonitorNode 完全一致（snapshot / set_estop /
set_leader_enabled / request_leader_zero / latest_frame），額外多幾個
demo_* 方法給精靈的假步驟呼叫。
"""

import math
import random
import time


class DemoMonitor:

    def __init__(self):
        self.t0 = time.monotonic()
        self._estop = False
        self._leader_enabled = False
        self._flags = {'leader': False, 'arm': False, 'gripper': False,
                       'engaged': False, 'recovered': True}
        # 開場故意讓兩顆偏離零位，用來看安全閘門會不會擋下來
        self._zero_offsets = {m: 0.0 for m in range(1, 17)}
        self._zero_offsets[3] = 24.0
        self._zero_offsets[8] = -17.5

    # ---- 精靈用 ----

    def demo_set(self, key, value):
        self._flags[key] = value

    def demo_zero_ok(self):
        return all(abs(v) <= 8.0 for v in self._zero_offsets.values())

    def demo_zero_reset(self):
        self._zero_offsets = {m: 0.0 for m in range(1, 17)}

    # ---- 與真後端相同的介面 ----

    def set_estop(self, active, announce=True):
        self._estop = bool(active)
        if active:
            self._flags['engaged'] = False

    def set_leader_enabled(self, enabled, announce=True):
        self._leader_enabled = bool(enabled)

    def request_leader_zero(self):
        self.demo_zero_reset()

    def request_arm_recover(self):
        self._flags['recovered'] = True

    def beat(self):
        pass

    def set_fill(self, arms, gripper_used):
        self._fill = (tuple(arms), bool(gripper_used))

    def arm_effort(self):
        t = time.monotonic() - self.t0
        if not self._flags['arm']:
            return {}
        return {(s, j): 2.5 * math.sin(t * 1.1 + j + (0 if s == 'L' else 1.6))
                for s in ('L', 'R') for j in range(1, 8)}

    def latest_extras(self):
        grip_used = getattr(self, '_fill', (None, True))[1]
        if not self._flags['arm'] or (grip_used and not self._flags['gripper']):
            return None
        t = time.monotonic() - self.t0
        return {
            'observation.effort': [2.5 * math.sin(t + i) for i in range(16)],
            'observation.velocity': [0.4 * math.cos(t + i) for i in range(14)],
            'observation.follower_target': [0.3 * math.sin(t + i) for i in range(14)],
            'observation.gripper_overcurrent': [0.0, 0.0],
        }

    def latest_frame(self):
        t = time.monotonic() - self.t0
        state = [0.3 * math.sin(t + i) for i in range(16)]
        action = [v * 1.02 for v in state]
        return state, action

    def snapshot(self):
        t = time.monotonic() - self.t0
        f = self._flags

        angles = {}
        for m in range(1, 17):
            base = self._zero_offsets[m]
            jitter = 0.15 * math.sin(t * 2 + m)
            drift = 12.0 * math.sin(t * 0.8 + m) if f['engaged'] else 0.0
            angles[m] = base + jitter + drift

        leader = {
            'online': f['leader'],
            'angles_deg': angles if f['leader'] else {},
            'found': {m: True for m in range(1, 17)} if f['leader'] else {},
            'motor_count': 16 if f['leader'] else 0,
            'expected': 16,
            'publishing': self._leader_enabled and not self._estop,
            'read_hz': 118.0 if f['leader'] else None,
            'age': 0.05 if f['leader'] else None,
            'zero_ok': self.demo_zero_ok(),
            'worst_zero_id': None,
            'worst_zero_deg': None,
        }

        joints = {}
        if f['arm']:
            hot = 30.0 < t % 90.0 < 55.0
            for side in ('L', 'R'):
                for j in range(1, 8):
                    phase = t * 1.1 + j + (0 if side == 'L' else 1.6)
                    pos = 20.0 * math.sin(phase) if f['engaged'] else 0.0
                    temp = 41
                    if hot and side == 'L' and j == 2:
                        temp = int(64 + 22 * min(1.0, (t % 90.0 - 30.0) / 20.0))
                    joints[(side, j)] = {
                        'pos_deg': pos,
                        'target_deg': pos + (1.2 if f['engaged'] else 0.0),
                        'temp_mos': temp,
                        'temp_rotor': max(30, temp - 4),
                        'status': 1.0,
                        'driving': True,
                    }

        if not f.get('recovered', True):
            state_name = 'RECOVER'
        elif self._estop:
            state_name = 'ESTOP'
        elif f['engaged']:
            state_name = 'ENGAGED'
        elif f['arm']:
            state_name = 'HOLD'
        else:
            state_name = '—'

        arm = {
            'online': f['arm'],
            'joints': joints,
            'state': state_name,
            'init_done': f['arm'],
            'estop': self._estop,
            'needs_recovery': not f.get('recovered', True),
            'match_tol_deg': 15.0,
            'match_required': True,
            'mismatched': [],
            'cmd_age_ms': 5.0 if f['engaged'] else 9999.0,
            'loop': {'hz': 98.5 if f['arm'] else None, 'target_hz': 100.0,
                     'worst_ms': 13.2, 'work_ms': 2.1, 'overrun_pct': 0.4},
            'tx_drop': (0.0, 0.0),
            'all_driving': bool(joints),
            'count': len(joints),
            'expected': 14,
            'max_temp': max((max(j['temp_mos'], j['temp_rotor'])
                             for j in joints.values()), default=None),
            'age': 0.1 if f['arm'] else None,
        }

        gripper = {'online': f['gripper'], 'sides': {}, 'both_online': f['gripper']}
        for side in ('left', 'right'):
            gripper['sides'][side] = {
                'online': f['gripper'],
                'temp_c': 46 + (14 if side == 'right' and t % 90 > 60 else 0)
                          if f['gripper'] else None,
                'load_raw': random.randint(120, 480) if f['gripper'] else None,
                'current_raw': random.randint(120, 480) if f['gripper'] else None,
                'target_deg': -20.0 if f['gripper'] else None,
                'hw_error': 0,
                'overcurrent': False,
            }
        gripper['pwm_limit'] = 885.0 if f['gripper'] else None
        gripper['load_threshold'] = 350.0 if f['gripper'] else None
        gripper['oc_enabled'] = True
        gripper['load_fullscale'] = 1000.0
        gripper['max_temp'] = max(
            (s['temp_c'] for s in gripper['sides'].values() if s['temp_c']),
            default=None)

        return {
            'estop': self._estop,
            'estop_confirmed': self._estop and f['arm'],
            'estop_confirms': {'arm': self._estop if f['arm'] else None,
                               'gripper': self._estop if f['gripper'] else None,
                               'leader': self._estop if f['leader'] else None},
            'leader_enabled': self._leader_enabled,
            'leader': leader,
            'arm': arm,
            'gripper': gripper,
            'zero_tolerance_deg': 8.0,
            'ages': {},
        }
