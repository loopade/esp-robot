"""底盘的 UDP 客户端：和 ArmLink 同一套设计，一份代码同时伺候真机与孪生。

协议：AUT1 紧凑二进制包（见 ``pc/twin/chassis.py``），300 ms 固件 failsafe，
持续续发（这里用 80 ms 周期，留出余量）。只有 host 不同：127.0.0.1 → 孪生，
真机履带车填它的 IP → 真机，协议、极性、failsafe 语义完全一致。

契约边界（刻意保持诚实，不冒充能力）：底盘没有里程计/定位反馈，这个类不
提供、也不该提供"走到了哪里"的判断——真实履带车目前没有建立这类反馈，
仿真里虽然有物理真值（``base_pose``），但按 FACTS.md「只读观测」与「反馈
纠错」的既有纪律，工具层不得把仿真真值偷递给策略冒充感知结果。这里只负责
"把开环驱动指令可靠地发出去、按固件语义正确收尾"，位置必须由上层策略在
停车后用 look()/locate() 重新观测确认——和项目已有的 ``reachability.
propose_stance``/``park_by_text`` 停靠纪律完全一致，只是这次通过标准工具
接口表达，而不是测试脚本直接发包。
"""
from __future__ import annotations

import os
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TWIN_DIR = os.path.normpath(os.path.join(HERE, '..', 'twin'))
sys.path.insert(0, TWIN_DIR)
from chassis import encode_packet  # noqa: E402  （pc/twin/chassis.py，固件语义克隆，唯一来源）

GOAL_REFRESH_S = 0.08          # 固件 failsafe 300 ms，留出近 4 倍余量


class ChassisLink:
    def __init__(self, host='127.0.0.1', port=4210, refresh_s=GOAL_REFRESH_S):
        self.address = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('0.0.0.0', 0))
        self._sequence = 0
        self._left = 0
        self._right = 0
        self._armed = False
        self._lock = threading.Lock()
        self._running = True
        self.commands_sent = 0
        self._refresh_s = refresh_s
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while self._running:
            with self._lock:
                left, right, armed = self._left, self._right, self._armed
                self._sequence = (self._sequence + 1) & 0xffff
                seq = self._sequence
            try:
                self.socket.sendto(encode_packet(seq, left, right, armed), self.address)
                self.commands_sent += 1
            except OSError:
                pass
            time.sleep(self._refresh_s)

    def set_duty(self, left, right, armed=True):
        """设置本周期起持续下发的左右履带占空比（千分比，-1000..1000）。"""
        with self._lock:
            self._left = int(max(-1000, min(1000, left)))
            self._right = int(max(-1000, min(1000, right)))
            self._armed = bool(armed)

    def drive(self, left, right, duration_s):
        """以给定占空比驱动 duration_s 秒，然后显式停车（armed=False）。

        开环指令，不读取、不依赖任何位置反馈。返回实际下发的包数，供回执记录
        "确实持续发了多久的指令"，不代表、也不声称到达了某个位置——停车后
        必须由调用方用观测接口重新定位，这是本类故意不做的那一半。
        """
        self.set_duty(left, right, armed=True)
        started = time.monotonic()
        sent_before = self.commands_sent
        time.sleep(max(0.0, float(duration_s)))
        self.set_duty(0, 0, armed=False)
        time.sleep(self._refresh_s * 2)  # 留出至少一个续发周期，确保停车包真的发出去了
        return dict(elapsed_s=time.monotonic() - started,
                    packets_sent=self.commands_sent - sent_before)

    def stop(self):
        self.set_duty(0, 0, armed=False)

    def close(self):
        self.stop()
        time.sleep(self._refresh_s * 2)
        self._running = False
        self._thread.join(timeout=1.0)
        self.socket.close()
