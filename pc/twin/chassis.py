"""底盘固件语义克隆：AUT1 包、会话新鲜度、slew 与差速车速。

出处：`chassis/src/main.rs`（帧格式/序号/300 ms/slew/极性）、`chassis/README.md`
（上层正数=前进）、`.workbuddy/memory/2026-12-06.md`（V_MAX 与 TRACK 实测）。
速度是开环量，不含履带打滑；它只说明孪生“收到了正常底盘指令并据此运动”。
"""
from __future__ import annotations

import struct

PACKET_LEN = 11
MAGIC = b'AUT1'
DEFAULT_SPEC = dict(control_period_s=0.02, failsafe_ms=300, slew_per_tick=45,
                    max_duty_per_mille=850, v_max_m_s=0.078, track_m=0.13, deadband=30)
# 实车接线把左右驱动器对调且两路反相，固件用 -1 极性抵消；上层仍是正数前进。
POLARITY = -1


class Command:
    __slots__ = ('sequence', 'left', 'right', 'armed')

    def __init__(self, sequence, left, right, armed):
        self.sequence = sequence
        self.left = left
        self.right = right
        self.armed = armed

    def __repr__(self):
        return 'AUT1(seq=%d,left=%d,right=%d,armed=%s)' % (
            self.sequence, self.left, self.right, self.armed)


def decode_packet(payload):
    """与 parse_packet 逐条一致；无效包返回 None。"""
    if len(payload) != PACKET_LEN or payload[:4] != MAGIC:
        return None
    sequence = struct.unpack_from('<H', payload, 4)[0]
    left, right = struct.unpack_from('<hh', payload, 6)
    return Command(sequence, max(-1000, min(1000, left)),
                   max(-1000, min(1000, right)), bool(payload[10] & 1))


def encode_packet(sequence, left, right, armed=True):
    return (MAGIC + struct.pack('<HhhB', sequence & 0xffff, left, right, int(bool(armed))))


def sequence_is_new(new, old):
    delta = (new - old) & 0xffff
    return delta != 0 and delta < 0x8000


def slew(current, target, step):
    return current + max(-step, min(step, target - current))


class ChassisPlant:
    def __init__(self, spec=None, now_ms=0.0):
        self.spec = dict(DEFAULT_SPEC)
        if spec:
            unknown = set(spec) - set(self.spec) - {'source'}
            if unknown:
                raise ValueError('未知底盘参数 %s' % sorted(unknown))
            self.spec.update({k: v for k, v in spec.items() if k in self.spec})
        self.sequence = None
        self.left = 0
        self.right = 0
        self.armed = False
        self.last_valid_ms = None
        self.actual_left = 0
        self.actual_right = 0
        self.max_cycle_ms = 0.0
        self.last_tick_ms = now_ms

    def tick(self, now_ms, packets=()):
        """跑一个 20 ms 周期；packets 里的每个字节串都要和真机收到的一样。"""
        for payload in packets:
            command = decode_packet(payload)
            if command is None:
                continue
            expired = (self.last_valid_ms is None or
                       now_ms - self.last_valid_ms > self.spec['failsafe_ms'])
            fresh = expired or sequence_is_new(command.sequence, self.sequence) \
                if self.sequence is not None else True
            if fresh:
                self.sequence = command.sequence
                self.last_valid_ms = now_ms
                self.left, self.right, self.armed = command.left, command.right, command.armed
        age = -1 if self.last_valid_ms is None else now_ms - self.last_valid_ms
        active = self.armed and 0 <= age <= self.spec['failsafe_ms']
        deadband = self.spec['deadband']
        raw_left = self.left if abs(self.left) >= deadband else 0
        raw_right = self.right if abs(self.right) >= deadband else 0
        limit = self.spec['max_duty_per_mille']
        target_left = -raw_left * limit // 1000 if active else 0
        target_right = -raw_right * limit // 1000 if active else 0
        step = self.spec['slew_per_tick']
        self.actual_left = slew(self.actual_left, target_left, step)
        self.actual_right = slew(self.actual_right, target_right, step)
        if active:
            state = 'armed'
        elif self.armed:
            state = 'failsafe'
        elif self.sequence is not None:
            state = 'disarmed'
        else:
            state = 'idle'
        self.last_tick_ms = now_ms
        return dict(state=state, cmd_age_ms=age, target_left=target_left,
                    target_right=target_right)

    def wheel_velocities(self):
        """把固件极性还原成上层语义：正数指令 = 履带向车头方向转动。"""
        limit = self.spec['max_duty_per_mille']
        v_max = self.spec['v_max_m_s']
        return (-self.actual_left / limit * v_max,
                -self.actual_right / limit * v_max)

    def body_twist(self):
        """车头 +X、左侧 +Y：v=(vL+vR)/2，yaw_rate=(vR-vL)/TRACK。"""
        left, right = self.wheel_velocities()
        return ((left + right) / 2.0,
                (right - left) / self.spec['track_m'])

    def note_cycle(self, elapsed_ms):
        self.max_cycle_ms = max(self.max_cycle_ms, float(elapsed_ms))

    def telemetry(self):
        age = -1 if self.last_valid_ms is None else self.last_tick_ms - self.last_valid_ms
        state = ('armed' if self.armed and 0 <= age <= self.spec['failsafe_ms']
                 else 'failsafe' if self.armed
                 else 'disarmed' if self.sequence is not None else 'idle')
        return dict(v=1, state=state, cmd_age_ms=int(age),
                    max_cycle_ms=int(self.max_cycle_ms), auto=True,
                    target_left=self.actual_left, target_right=self.actual_right,
                    source='computer' if state == 'armed' else 'stop')
