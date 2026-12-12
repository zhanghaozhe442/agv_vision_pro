"""Bounded constant-velocity extrapolation from confirmed measurements."""

import math

from agv_vision.detection_filter import KalmanFilter


class TimedKalmanFilter(KalmanFilter):
    def __init__(self, jump_mm, horizon_sec, *, nominal_fps=30, min_samples=1):
        self.jump_mm = jump_mm
        self.horizon_sec = horizon_sec
        self.nominal_fps = nominal_fps
        self.min_samples = min_samples
        super().__init__(moving=True)

    def reset(self):
        super().reset()
        self._measured_at = None
        self._measurement = None
        self._samples = 0

    def expired(self, now):
        return self._measured_at is not None and now >= self._measured_at + self.horizon_sec

    def observe(self, measurement, now):
        jumped = (self._measurement is not None
                  and math.dist(measurement, self._measurement) > self.jump_mm)
        if self.expired(now) or jumped:
            self.reset()
        frames = 1 if self._measured_at is None else (now - self._measured_at) * self.nominal_fps
        self._measured_at = now
        self._measurement = measurement
        self._samples += 1
        return super().update(measurement, frames)

    def predict(self, now):
        if self._samples < self.min_samples or self.expired(now):
            return None
        frames = (now - self._measured_at) * self.nominal_fps
        return tuple(x + frames * v for x, v in zip(self.value, self._velocity))
