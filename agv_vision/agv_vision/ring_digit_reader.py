"""读取环内印刷数字；只接受完整的1/2/3，不从左右位置推断身份。"""

from pathlib import Path

from agv_vision.light_ring_digit_reader import LightRingDigitReader


def default_model_dir():
    """Return the shipped digit CNN model directory."""
    from agv_vision.paths import package_share
    return package_share() / 'models' / 'ring_digit_cnn_v5'


class RingDigitReader:
    def __init__(self, model_dir=None, min_confidence=0.92, **_ignored):
        self.model_dir = Path(model_dir or default_model_dir())
        self.min_confidence = float(min_confidence)
        self._light_reader = LightRingDigitReader(self.model_dir, self.min_confidence)
        self.backend_info = f'LightRingDigitReader({self.model_dir.name})'

    def load(self):
        self._light_reader.load()

    def read(self, frame, cx, cy, radius):
        return self._light_reader.read(frame, cx, cy, radius)

    def annotate(self, frame, detections, result):
        return self._light_reader.annotate(frame, detections, result)
