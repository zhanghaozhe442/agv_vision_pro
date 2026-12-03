import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

from agv_vision.coord_converter import CoordConverter
from agv_vision.hsv_tuner import save_color_to_runtime_config
from agv_vision.material_detector import (
    MaterialDetector,
    create_material_detector,
    get_material_detector_mode,
)


class MaterialHsvModeTests(unittest.TestCase):
    def test_default_mode_is_yolo(self):
        self.assertEqual(get_material_detector_mode(), 'yolo')
        with self.assertRaises(ValueError):
            get_material_detector_mode('invalid')

    def test_hsv_detector_matches_yolo_interface(self):
        detector = create_material_detector(mode='hsv', center_x=160, center_y=120, min_area=400)
        self.assertIsInstance(detector, MaterialDetector)

        frame = np.zeros((240, 320, 3), dtype=np.uint8)
        # BGR blue square: B=255, G=0, R=0 -> HSV H=120, S=255, V=255 (within lightblue or custom blue)
        frame[80:160, 120:200] = (255, 0, 0)
        detector.hsv_ranges[3] = [(np.array([110, 150, 150]), np.array([130, 255, 255]))]
        detector.hsv_ranges.pop(6, None)

        dets = detector.detect_all(frame)
        self.assertEqual(len(dets), 1)
        self.assertEqual(dets[0]['color_id'], 3)
        self.assertIn('box', dets[0])
        self.assertEqual(dets[0]['conf'], 1.0)

        converter = CoordConverter(fx=500.0, fy=500.0, cx=160.0, cy=120.0, material_diameter_mm=50.0)
        xyz = detector.box_width_to_mm(dets[0]['box'], converter)
        self.assertIsNotNone(xyz)
        self.assertGreater(xyz[2], 0.0)

    def test_save_color_to_runtime_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg_path = Path(tmp) / 'agv_runtime.yaml'
            cfg_path.write_text('material_vision:\n  detector_mode: yolo\n', encoding='utf-8')
            save_color_to_runtime_config(
                'blue', [90, 120, 50], [120, 255, 255], 2, 3, 7, config_path=cfg_path
            )
            saved = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))
            self.assertEqual(saved['material_vision']['detector_mode'], 'yolo')
            self.assertEqual(
                saved['material_vision']['hsv_ranges']['blue'],
                [[[90, 120, 50], [120, 255, 255]]],
            )
            self.assertEqual(
                saved['material_vision']['hsv_morph']['blue'],
                {'open': 2, 'close': 3, 'kernel': 7},
            )


if __name__ == '__main__':
    unittest.main()
