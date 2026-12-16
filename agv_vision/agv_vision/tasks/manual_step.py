"""手动推进与串口反馈共用作业锁，短时间内同一件只认一个来源。"""

import time


STEP_KEYS = (ord('c'), ord('C'), ord(' '))
RESTART_KEYS = (ord('r'), ord('R'))


class StepGuard:
    """0x43 不含件号，仅对人工与自动两种来源切换时做时间去重。"""

    def __init__(self):
        self._manual = None
        self._last_ns = 0

    def accept(self, *, manual):
        now = time.monotonic_ns()
        if (self._manual is not None and self._manual != manual
                and now - self._last_ns < 250_000_000):
            if manual:
                print('刚收到自动反馈，忽略本次手动推进', flush=True)
            return False
        self._manual, self._last_ns = manual, now
        return True
