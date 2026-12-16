#!/usr/bin/env python3
"""
WeChatQRCode 集成测试与实测脚本

1. 单元测试（默认）：
   python3 -m unittest agv_vision/test/test_wechat_qr.py -v
2. 单张图片测试：
   python3 agv_vision/test/test_wechat_qr.py --image path/to/qr.jpg
3. 摄像头实时测试：
   python3 agv_vision/test/test_wechat_qr.py --camera 0
"""

import argparse
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import cv2
import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from agv_vision.qr_detector import QRDetector


class WeChatQRTests(unittest.TestCase):
    @unittest.skipUnless(hasattr(cv2, 'wechat_qrcode_WeChatQRCode'),
                         '当前 OpenCV 未提供 WeChatQRCode contrib 模块')
    def test_default_loads_wechat_model(self):
        det = QRDetector()
        self.assertIsNotNone(det.wechat_detector)

    def test_missing_model_dir_falls_back_gracefully(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            det = QRDetector(wechat_model_dir=tmpdir)
            self.assertIsNone(det.wechat_detector)

    def test_process_frame_uses_wechat_detector(self):
        det = QRDetector(min_consecutive=1, confirm_window=3)
        det.start_scan()
        det.qr_detector = MagicMock()
        det.qr_detector.detectAndDecode.return_value = ('', None, None)
        det.wechat_detector = MagicMock()
        det.wechat_detector.detectAndDecode.return_value = (('412+321+214+312',), [])

        frame = np.zeros((120, 120, 3), dtype=np.uint8)
        det._next_standard -= 0.5  # 到达原版解码时间点
        ok, data = det.process_frame(frame)

        self.assertTrue(ok)
        self.assertEqual(data, '412+321+214+312')
        det.wechat_detector.detectAndDecode.assert_called_once()

    def test_zero_timeout_disables_timeout(self):
        det = QRDetector(timeout_sec=0.0, min_consecutive=1)
        det.start_scan()
        time.sleep(0.01)
        self.assertFalse(det.is_timeout)
        det.wechat_detector = MagicMock()
        det.wechat_detector.detectAndDecode.return_value = (('412+321+214+312',), [])
        det._next_standard -= 0.5  # 到达原版解码时间点
        ok, data = det.process_frame(np.zeros((60, 60, 3), dtype=np.uint8))
        self.assertTrue(ok)
        self.assertEqual(data, '412+321+214+312')


def run_image_test(image_path: str):
    img = cv2.imread(image_path)
    if img is None:
        print(f'无法读取图片: {image_path}')
        return 1

    det = QRDetector(min_consecutive=1, confirm_window=1)
    det.start_scan()
    t0 = time.perf_counter()
    ok, data = det.process_frame(img)
    if not ok and det.is_scanning:
        time.sleep(0.5)
        ok, data = det.process_frame(img)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    parsed = QRDetector.parse_qr_data(data) if data else None
    print(f'耗时: {dt_ms:.1f} ms | 识别={ok} | 内容={data} | 任务码解析={parsed}')
    return 0 if ok else 2


def _open_camera(camera_idx: int, width: int = 640, height: int = 480, fps: int = 30):
    """参考 capture_usb_camera.py：依次尝试 MJPG 与默认格式，并做预热读帧。"""
    backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_ANY
    for use_mjpg in (True, False):
        cap = cv2.VideoCapture(camera_idx, backend)
        if not cap.isOpened():
            cap.release()
            continue
        if use_mjpg:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        time.sleep(0.3)
        for _ in range(5):
            ok, frame = cap.read()
            if ok and frame is not None and frame.size > 0:
                fmt = 'MJPG' if use_mjpg else '默认格式'
                print(f'已打开摄像头 /dev/video{camera_idx} ({fmt}, shape={frame.shape}, max={int(frame.max())})')
                return cap
        cap.release()
    return None


class OriginalQRDetector(QRDetector):
    """复现实测脚本原来的解码和确认顺序，仅用于对照。"""

    def process_frame(self, frame):
        if not self.is_scanning or self.is_timeout:
            self.stop_scan()
            return False, None
        idx = self._frame_idx
        self._frame_idx += 1
        data = self._decode_standard(frame, idx, time.monotonic() - self._scan_start_time)
        if data:
            return self._confirm(data), data
        self._recent_results.append(None)
        return False, None


class Comparison:
    def __init__(self):
        # 两个实例独立缓存，关闭主动调曝光，避免改动对方的输入。
        self.detectors = {
            name: cls(timeout_sec=0, min_consecutive=2, confirm_window=5,
                      enable_hw_antiglare=False)
            for name, cls in [('OLD', OriginalQRDetector), ('NEW', QRDetector)]
        }
        self.reset()

    def reset(self):
        self.results = {}
        self.cost = dict.fromkeys(self.detectors, 0.)
        self.frames = 0
        for detector in self.detectors.values():
            detector.start_scan()
        self.start = None

    def step(self, frame):
        now = time.perf_counter()
        if self.start is None:
            self.start = now
        self.frames += 1
        lines = []
        for name, detector in self.detectors.items():
            if name in self.results:
                lines.append(self.results[name])
                continue
            if now - self.start >= 6:
                line = f'{name} TIMEOUT 6s ({self.frames-1} frames)'
                done = True
            else:
                before = time.perf_counter()
                done, code = detector.process_frame(frame)
                self.cost[name] += (time.perf_counter() - before) * 1000
                status = 'OK' if done else ('CANDIDATE' if code else 'SCAN')
                src = detector.last_source or ('standard' if code else '')
                line = (f'{name} #{self.frames} {status} {code or ""} {src} '
                        f'{self.cost[name]/self.frames:.1f}ms/frame')
            if done:
                self.results[name] = line
                print(line, flush=True)
            lines.append(line)
        return lines


def run_camera_test(camera_idx: int, mode='new'):
    cap = _open_camera(camera_idx)
    if cap is None:
        print(f'无法打开或读取 /dev/video{camera_idx}，请检查设备编号（可用 ls /dev/video* 查看）')
        return 1

    comparison = Comparison() if mode == 'compare' else None
    if comparison is None:
        cls = OriginalQRDetector if mode == 'old' else QRDetector
        det = cls(timeout_sec=0.0, min_consecutive=2, confirm_window=5)
        det.start_scan()
    print('按 q 退出，按 r 重置扫码状态')
    cv2.namedWindow('WeChatQR Test', cv2.WINDOW_NORMAL)

    empty_count = 0
    black_warned = False
    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None or frame.size == 0:
                empty_count += 1
                if empty_count >= 30:
                    print(f'连续 {empty_count} 次未能读取到图像帧，请尝试更换 --camera 编号（如 1 / 2）')
                    return 2
                if (cv2.waitKey(10) & 0xFF) == ord('q'):
                    break
                continue
            empty_count = 0

            if not black_warned and int(frame.max()) == 0:
                black_warned = True
                print('警告: 摄像头返回全黑帧 (max=0)，请检查笔记本物理摄像头开关/镜头遮挡/相机权限或换用 --camera 1/2')

            if comparison:
                lines = comparison.step(frame)
                scale = min(.65, frame.shape[1] / 1250)
                for i, line in enumerate(lines):
                    cv2.putText(frame, line, (5, 24 + 28*i), cv2.FONT_HERSHEY_SIMPLEX,
                                scale, (0, 255, 0) if ' OK ' in line else (0, 220, 255), 1)
                cv2.imshow('WeChatQR Test', frame)
            else:
                if not det.is_scanning:
                    det.start_scan()
                t0 = time.perf_counter()
                ok, data = det.process_frame(frame)
                dt_ms = (time.perf_counter() - t0) * 1000.0

                label = f'{mode} {det.last_source or ""} {dt_ms:.1f}ms | ' + (f'OK: {data}' if ok else (f'CANDIDATE: {data}' if data else 'SCANNING...'))
                cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0) if ok else (0, 220, 255), 2)
                cv2.imshow('WeChatQR Test', frame)
                if ok:
                    print(f'[{dt_ms:.1f} ms] 扫码成功: {data} | 解析: {QRDetector.parse_qr_data(data)}')

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            if key == ord('r'):
                if comparison:
                    comparison.reset()
                else:
                    det.start_scan()
    finally:
        cap.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='WeChatQRCode 测试脚本')
    parser.add_argument('--image', type=str, default=None, help='测试单张二维码图片路径')
    parser.add_argument('--camera', type=int, default=None, help='实时摄像头索引，例如 0')
    parser.add_argument('--mode', choices=('old', 'new', 'compare'), default='new',
                        help='摄像头模式：原逻辑、新版、同帧对比（6秒一轮，r重测）')
    args, remaining = parser.parse_known_args()

    if args.image is not None:
        sys.exit(run_image_test(args.image))
    if args.camera is not None:
        sys.exit(run_camera_test(args.camera, args.mode))

    unittest.main(argv=[sys.argv[0], *remaining])
