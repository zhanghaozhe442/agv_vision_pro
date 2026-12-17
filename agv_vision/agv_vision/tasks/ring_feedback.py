"""圆环放置的串口反馈去重。0x29 仅辅助判断重复的 0x43。"""

import threading
import time
from functools import wraps


DUPLICATE_SECONDS = 0.050


def serialized(method):
    """串口回调和主循环共享工位状态，同一事件只能消费一次。"""
    @wraps(method)
    def locked(self, *args, **kwargs):
        with self.feedback.lock:
            return method(self, *args, **kwargs)
    return locked


class RingFeedback:
    def __init__(self, station):
        self.station = station
        self.lock = threading.RLock()
        self.reset()

    def reset(self):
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

    def accept_crane_done(self, completed):
        now = time.monotonic()
        done_known = self.state is not None and self.state.done > completed
        # 0x43 本身没有件号，紧邻重复帧只有在 MCU 已确认新完成数时才放行。
        if now - self.last_done_at < DUPLICATE_SECONDS and not done_known:
            return False
        self.last_done_at = now
        return True
