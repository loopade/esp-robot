"""臂的 UDP 客户端：一份代码同时伺候真机与孪生。

只有 host 不同：127.0.0.1 → 孪生，192.168.x.x → 真机。协议是固件的紧凑 JSON，
100 ms 续发一次（固件 400 ms 收不到目标就原地冻结），使能一次后一直有效。

这个类故意不关心「目标从哪来」：IK、遥操作、RUA 工具层都可以往上接。
"""
from __future__ import annotations

import json
import socket
import threading
import time

import numpy as np

GOAL_REFRESH_S = 0.1          # 固件 GOAL_TIMEOUT 是 400 ms，留 4 倍余量
SETTLE_TOL_DEG = 0.3
TELEMETRY_STALE_S = 0.5       # 遥测 100 ms 一包，超过 5 个周期没包就当链路断了


def _compact(kind, extra=None):
    body = '{"type":"%s"' % kind
    for key, value in (extra or []):
        body += ',"%s":%s' % (key, value)
    return (body + '}').encode('utf-8')


class ArmLink:
    def __init__(self, host='127.0.0.1', port=8888, speed_scale=1.0, refresh_s=GOAL_REFRESH_S):
        self.address = (host, port)
        self.speed_scale = speed_scale
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('0.0.0.0', 0))
        self.socket.setblocking(False)
        self._target = None            # 弧度，6 个
        self._enabled = False
        self._telemetry = None
        self._last_rx = 0.0
        self.commands_sent = 0          # 只用于核对「到底发出去几包」
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # ---- 内部：100 ms 续发 + 收遥测 ----
    def _loop(self):
        while self._running:
            with self._lock:
                target, enabled = self._target, self._enabled
            if enabled and target is not None:
                payload = ('{"type":"joint_goal","position":[%s],"speed_scale":%.2f}'
                           % (','.join('%.6f' % v for v in target), self.speed_scale)).encode('utf-8')
                try:
                    self.socket.sendto(payload, self.address)
                    self.commands_sent += 1
                except OSError:
                    pass
            self._drain()
            time.sleep(GOAL_REFRESH_S / 2)

    def _drain(self):
        while True:
            try:
                payload, _ = self.socket.recvfrom(4096)
            except BlockingIOError:
                return
            try:
                message = json.loads(payload)
            except ValueError:
                continue
            if message.get('type') == 'joint_state':
                with self._lock:
                    self._telemetry = message
                    self._last_rx = time.monotonic()

    # ---- 命令 ----
    def enable(self, timeout_s=2.0):
        for _ in range(int(timeout_s / 0.05)):
            self.socket.sendto(_compact('enable'), self.address)
            time.sleep(0.05)
            with self._lock:
                if self._telemetry and self._telemetry.get('output_enabled'):
                    self._enabled = True
                    return True
        return False

    def set_joint_target(self, radians):
        with self._lock:
            self._target = [float(v) for v in radians]

    def telemetry(self):
        with self._lock:
            return dict(self._telemetry) if self._telemetry else None

    def stop(self):
        self.socket.sendto(_compact('stop'), self.address)

    def release(self):
        with self._lock:
            self._enabled = False
            self._target = None
        self.socket.sendto(_compact('release'), self.address)

    def deficits_deg(self):
        """遥测的 current_deg 本身就是度；_target 是弧度。只在边界换算一次。"""
        state = self.telemetry()
        if not state or self._target is None:
            return None
        current = np.array(state['current_deg'], dtype=float)
        target = np.degrees(np.array(self._target, dtype=float))
        return float(np.max(np.abs(current - target)))

    def telemetry_age_s(self):
        with self._lock:
            return None if self._last_rx == 0.0 else time.monotonic() - self._last_rx

    def move_to(self, radians, timeout_s=25.0):
        """下发目标并等到位。返回 (是否到位, 耗时秒)。到不了就停下并如实返回 False。"""
        self.set_joint_target(radians)
        started = time.monotonic()
        while time.monotonic() - started < timeout_s:
            age = self.telemetry_age_s()
            if age is not None and age > TELEMETRY_STALE_S:
                # 遥测断了就无从判断执行结果，停下并交回给调用方标 unknown。
                self.stop()
                return False, time.monotonic() - started
            state = self.telemetry()
            if state and state.get('plan_steps_left', 1) == 0:
                deficit = self.deficits_deg()
                if deficit is not None and deficit < SETTLE_TOL_DEG:
                    return True, time.monotonic() - started
            time.sleep(0.02)
        self.stop()
        return False, time.monotonic() - started

    def close(self):
        try:
            self.stop()
        except OSError:
            pass
        self._running = False
        self._thread.join(timeout=1.0)
        self.socket.close()
