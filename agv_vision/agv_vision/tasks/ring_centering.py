"""以 MCU 的 0x29 确认进站参考对齐，件数只由 0x43 推进。"""

import threading
import time
from functools import wraps


CENTER_RING = 2
DUPLICATE_SECONDS = 0.050


def serialized(method):
    """串口回调和主循环共享工位状态，同一事件只能消费一次。"""
    @wraps(method)
    def locked(self, *args, **kwargs):
        with self.centering.lock:
            return method(self, *args, **kwargs)
    return locked


class RingCentering:
    def __init__(self, station):
        self.station = station
        self.lock = threading.RLock()
        self.reset()

    def reset(self):
        self.active = True
        self.last_state_ns = time.monotonic_ns()
        self.last_done_at = float('-inf')
        self.state = None

    def record_state(self, state):
        if state.station != self.station or state.error:
            return False
        if state.rx_time_ns:
            if state.rx_time_ns <= self.last_state_ns:
                return False
            self.last_state_ns = state.rx_time_ns
        self.state = state
        return True

    def update(self, state):
        if not self.record_state(state):
            return False
        # P1 已取消。码垛只在 S1 开始第一件示教，后续换件仍等 0x43。
        cases = (1,) if self.station == 5 else (2, 3, 4)
        if self.active and state.case in cases and state.job in (0, 1) and state.done == 0:
            self.active = False
            return True
        return False

    def accept_crane_done(self, completed):
        now = time.monotonic()
        done_known = self.state is not None and self.state.done > completed
        # 0x43 本身没有件号，紧邻重复帧只有在 MCU 已确认新完成数时才放行。
        if now - self.last_done_at < DUPLICATE_SECONDS and not done_known:
            return False
        self.last_done_at = now
        return True

    def accept_placement(self, completed):
        if self.active:
            return False
        return self.accept_crane_done(completed)
