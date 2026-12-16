import unittest
from unittest.mock import patch

import numpy as np

from agv_vision.qr_detector import QRDetector
from agv_vision.task_qr_match import _templates, match_task_qr

CODE = '645+213+456+132'


class TaskQRMatchTests(unittest.TestCase):
    def setUp(self):
        self.det = QRDetector(enable_hw_antiglare=False)
        self.det.start_scan()
        self.frame = np.zeros((200, 200), np.uint8)

    def test_masks_rotations_and_invalid_codes(self):
        try:
            from tools.build_task_qr_basis import encode
        except ImportError:
            self.skipTest('offline encoder needs qrcode')
        codes = _templates()[0]
        self.assertEqual(len(set(codes)), 25920)
        for code in [CODE, '123+123+321+321', '123+123+456+321', '123+111+321+321']:
            for mask in range(8):
                image = np.kron(~encode(code, mask), np.ones((6, 6), np.uint8)) * 255
                image[64:76, 50:75] = 255
                image = np.pad(np.rot90(image, mask % 4), 32, constant_values=255)
                self.assertEqual(match_task_qr(image), code if code in codes else None)

    def test_dark_paper_and_specular_streak(self):
        try:
            from tools.build_task_qr_basis import encode
        except ImportError:
            self.skipTest('offline encoder needs qrcode')
        for pitch in (5, 12, 17):
            cells = np.where(encode(CODE, 4), 7, 42).astype(np.uint8)
            image = np.repeat(np.repeat(cells, pitch, axis=0), pitch, axis=1)
            image[7*pitch:8*pitch, 4*pitch:12*pitch] = 255
            image = np.pad(image, 6*pitch, constant_values=42)
            self.assertEqual(match_task_qr(image), CODE)

    def test_preload_and_template_from_first_frame(self):
        _templates.cache_clear()
        det = QRDetector(enable_hw_antiglare=False)
        self.assertEqual(_templates.cache_info().currsize, 1)
        det.start_scan()
        with patch.object(det, '_decode_standard') as standard, patch(
                'agv_vision.qr_detector.match_task_qr', return_value=CODE) as match:
            self.assertEqual(det.process_frame(self.frame), (False, CODE))
            self.assertEqual(det.process_frame(self.frame), (True, CODE))
            self.assertEqual(match.call_count, 2)
            standard.assert_not_called()
            self.assertEqual(det.last_source, 'template')

    def test_standard_at_half_second_intervals_and_independent_votes(self):
        with patch('agv_vision.qr_detector.time.monotonic') as clock, patch.object(
                self.det, '_decode_standard', return_value=CODE) as standard, patch(
                'agv_vision.qr_detector.match_task_qr', return_value=None):
            clock.return_value = 10.
            self.det.start_scan()
            for ms in range(0, 1001, 20):
                clock.return_value = 10 + ms / 1000
                ok, code = self.det.process_frame(self.frame)
                self.assertEqual(ok, ms == 1000)
                self.assertEqual(code, CODE if ms in (500, 1000) else None)
            self.assertEqual([call.args[1] for call in standard.call_args_list], [0, 1])

    def test_hit_and_restart_reset_fallback_deadline(self):
        with patch('agv_vision.qr_detector.time.monotonic') as clock, patch.object(
                self.det, '_decode_standard', return_value='123+123+456+321') as standard, patch(
                'agv_vision.qr_detector.match_task_qr', side_effect=[CODE, None, None, None]):
            clock.return_value = 10.
            self.det.start_scan()
            clock.return_value = 10.4
            self.assertEqual(self.det.process_frame(self.frame), (False, CODE))
            clock.return_value = 10.899
            self.assertEqual(self.det.process_frame(self.frame), (False, None))
            standard.assert_not_called()
            clock.return_value = 10.9
            self.assertEqual(self.det.process_frame(self.frame), (False, None))
            standard.assert_called_once()
            clock.return_value = 11.5
            self.det.start_scan()
            self.assertEqual(self.det.process_frame(self.frame), (False, None))
            standard.assert_called_once()

    def test_no_evidence_and_timeout_reset(self):
        self.assertIsNone(match_task_qr(self.frame))
        self.det._scan_start_time -= 7
        self.assertEqual(self.det.process_frame(self.frame), (False, None))
        self.assertTrue(self.det.is_timeout)
        self.assertFalse(self.det.is_scanning)
        self.det.start_scan()
        self.assertFalse(self.det.is_timeout)
