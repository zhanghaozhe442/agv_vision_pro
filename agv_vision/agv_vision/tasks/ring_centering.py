"""2 号参考目标的进站对中判定。"""

from agv_vision.runtime_config import ring_deadzone_size


CENTER_RING = 2
CENTER_FRAMES = 3


class RingCentering:
    def __init__(self):
        self.half_width, self.half_height = (size / 2 for size in ring_deadzone_size())
        self.reset()

    def reset(self):
        self.frames = 0
        self.last_seq = None

    @property
    def active(self):
        return self.frames < CENTER_FRAMES

    def update(self, seq, point, reference):
        if seq != self.last_seq:
            self.last_seq = seq
            centered = (point is not None
                        and abs(point[0] - reference[0]) <= self.half_width
                        and abs(point[1] - reference[1]) <= self.half_height)
            self.frames = self.frames + 1 if centered else 0
        return f'ring{CENTER_RING} centering {self.frames}/{CENTER_FRAMES}'
