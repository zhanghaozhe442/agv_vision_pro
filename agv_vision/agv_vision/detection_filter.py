"""发送前的 Kalman 滤波与检测消抖。"""

import math

from agv_vision.runtime_config import get_section


class KalmanFilter:
    """独立坐标轴共享协方差，静态目标用随机游走，转盘物料用匀速模型。"""

    def __init__(self, process_noise=0.2, *, moving=False, period=None):
        self.process_noise = process_noise  # 以测量方差为单位
        self.moving = moving
        self.period = period
        self.reset()

    def reset(self):
        self.value = None
        self._velocity = None
        self._position_var = 1.0
        self._cross_var = 0.0
        self._velocity_var = 1.0

    def _wrap(self, value):
        return (value + self.period / 2) % self.period - self.period / 2

    def update(self, measurement, frames=1):
        if self.value is None:
            self.value = measurement
            self._velocity = (0.0,) * len(measurement)
            return self.value

        predicted = self.value
        position_var = self._position_var + self.process_noise * frames
        if self.moving:
            dt = frames
            predicted = tuple(x + dt * v for x, v in zip(self.value, self._velocity))
            # 帧间白噪声加速度，状态为位置与速度。
            q = self.process_noise
            position_var = (self._position_var + 2 * dt * self._cross_var
                            + dt**2 * self._velocity_var + q * dt**3 / 3)
            cross_var = self._cross_var + dt * self._velocity_var + q * dt**2 / 2
            velocity_var = self._velocity_var + q * dt

        residual = tuple(raw - estimate for raw, estimate in zip(measurement, predicted))
        if self.period is not None:
            residual = tuple(self._wrap(error) for error in residual)

        uncertainty = position_var + 1.0  # 测量方差已归一为 1
        gain = position_var / uncertainty
        self.value = tuple(estimate + gain * error for estimate, error in zip(predicted, residual))
        self._position_var = gain
        if self.moving:
            velocity_gain = cross_var / uncertainty
            self._velocity = tuple(v + velocity_gain * error
                                   for v, error in zip(self._velocity, residual))
            self._cross_var = cross_var / uncertainty
            self._velocity_var = velocity_var - velocity_gain * cross_var
        if self.period is not None:
            self.value = tuple(self._wrap(angle) for angle in self.value)
        return self.value


class DetectionFilter:
    """连续命中后提供当前帧坐标，短时缺测只保留内部状态。"""

    def __init__(self, *, moving=False, response=None):
        config = get_section('detection_filter')
        self.confirm_frames = config['confirm_frames']
        self.lost_frames = config['lost_frames']
        self.jump_mm = config['jump_mm']
        if (type(self.confirm_frames) is not int or self.confirm_frames < 1
                or type(self.lost_frames) is not int or self.lost_frames < 1
                or type(self.jump_mm) not in (int, float)
                or not math.isfinite(self.jump_mm) or self.jump_mm <= 0):
            raise ValueError('detection_filter 需要正整数帧数和有限正数 jump_mm')
        # 兼容转盘 --smooth-alpha：越大越灵敏，1.0 直通滤波但仍做检测消抖。
        process_noise = response**2 / (1.0 - response) if response is not None and response < 1 else 0.2
        self.kalman = None if response == 1 else KalmanFilter(process_noise, moving=moving)
        self.reset()

    def reset(self):
        self._last = self._candidate = None
        self._hits = self._misses = 0
        if self.kalman is not None:
            self.kalman.reset()

    def update(self, measurement):
        if measurement is None or not all(math.isfinite(value) for value in measurement):
            self._candidate, self._hits = None, 0
            self._misses += 1
            if self._misses >= self.lost_frames:
                self.reset()
            return None

        measurement = tuple(measurement)
        if self._last is None or math.dist(measurement, self._last) > self.jump_mm:
            continuous = (self._candidate is not None
                          and math.dist(measurement, self._candidate) <= self.jump_mm)
            self._hits = self._hits + 1 if continuous else 1
            self._candidate = measurement
            if self._hits < self.confirm_frames:
                self._misses += 1
                if self._misses >= self.lost_frames:
                    self._last = None
                    if self.kalman is not None:
                        self.kalman.reset()
                return None
            self.reset()  # 新目标或持续位置变化，从当前测量重新初始化。

        self._last = measurement
        self._candidate, self._hits = None, 0
        frames, self._misses = self._misses + 1, 0
        if self.kalman is None:
            return measurement
        return self.kalman.update(measurement, frames)


class RingYawFilter:
    """仅使用至少两个圆环计算出的角度，按最短角差更新；无法计算时返回 None。"""

    def __init__(self):
        self.kalman = KalmanFilter(period=360.0)

    def reset(self):
        self.kalman.reset()

    @property
    def value(self):
        return None if self.kalman.value is None else self.kalman.value[0]

    def update(self, result):
        angle = result.get('yaw_angle')
        # 单个地面环的 ring_count 也可能大于 1，因为它包含多个同心轮廓。
        ring_count = result.get('ring_count', 0)
        if 'centers_2' in result or 'centers_3' in result:
            ring_count = max(len(result.get('centers_2', ())), len(result.get('centers_3', ())))
        if ring_count < 2 or angle is None or not math.isfinite(angle):
            self.reset()
            return None
        angle = (angle + 180.0) % 360.0 - 180.0
        return self.kalman.update((angle,))[0]
