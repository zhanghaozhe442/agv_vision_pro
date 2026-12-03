#!/usr/bin/env python3
"""HSV 实时调参工具：参考 upper_machine/hsv_tuner.py，支持读写 config/agv_runtime.yaml。

用法:
  ros2 run agv_vision hsv_tuner --camera 2 --color blue
  python3 -m agv_vision.hsv_tuner --image /path/to/frame.jpg --color red

快捷键:
  1~6 : 切换当前颜色 (1=red, 2=yellow, 3=blue, 4=green, 5=black, 6=lightblue)
  p   : 在终端打印当前 HSV 与形态学参数
  s   : 将当前颜色的 HSV 与形态学参数写回 config/agv_runtime.yaml
  ESC/q: 退出
"""

import argparse
import os
import sys

os.environ.setdefault('OPENCV_LOG_LEVEL', 'SILENT')

import cv2
import numpy as np
import yaml

from agv_vision.material_detector import COLOR_NAMES, NAME_TO_ID
from agv_vision.runtime_config import find_runtime_config_path, get_section

WIN_ORIG = 'Original'
WIN_HSV = 'HSV'
WIN_MASK = 'Mask'
WIN_RESULT = 'Result'


def _nothing(_):
    pass


def _load_color_defaults(color_name):
    cfg = get_section('material_vision')
    ranges = (cfg.get('hsv_ranges') or {}).get(color_name) or [[[0, 0, 0], [179, 255, 255]]]
    lo, hi = ranges[0]
    morph = (cfg.get('hsv_morph') or {}).get(color_name) or {}
    return (
        int(lo[0]), int(hi[0]),
        int(lo[1]), int(hi[1]),
        int(lo[2]), int(hi[2]),
        int(morph.get('open', 2)),
        int(morph.get('close', 2)),
        int(morph.get('kernel', 5)),
    )


def _apply_trackbars(color_name):
    h_min, h_max, s_min, s_max, v_min, v_max, op, cl, k = _load_color_defaults(color_name)
    cv2.setTrackbarPos('H min', WIN_HSV, min(179, max(0, h_min)))
    cv2.setTrackbarPos('H max', WIN_HSV, min(179, max(0, h_max)))
    cv2.setTrackbarPos('S min', WIN_HSV, min(255, max(0, s_min)))
    cv2.setTrackbarPos('S max', WIN_HSV, min(255, max(0, s_max)))
    cv2.setTrackbarPos('V min', WIN_HSV, min(255, max(0, v_min)))
    cv2.setTrackbarPos('V max', WIN_HSV, min(255, max(0, v_max)))
    cv2.setTrackbarPos('Open ite', WIN_ORIG, min(10, max(0, op)))
    cv2.setTrackbarPos('Close ite', WIN_ORIG, min(10, max(0, cl)))
    cv2.setTrackbarPos('Kernel', WIN_ORIG, min(21, max(1, k)))


def save_color_to_runtime_config(color_name, lower, upper, open_ite, close_ite, kernel_size, config_path=None):
    """把当前颜色的 HSV 范围和形态学参数写回 config/agv_runtime.yaml。"""
    path = config_path or find_runtime_config_path()
    if path is None:
        raise FileNotFoundError('未找到 config/agv_runtime.yaml')
    data = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    mv = data.setdefault('material_vision', {})
    mv.setdefault('detector_mode', 'yolo')
    ranges = mv.setdefault('hsv_ranges', {})
    ranges[color_name] = [[list(map(int, lower)), list(map(int, upper))]]
    morph = mv.setdefault('hsv_morph', {})
    morph[color_name] = {
        'open': int(open_ite),
        'close': int(close_ite),
        'kernel': int(kernel_size),
    }
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding='utf-8')
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description='HSV 实时调参工具')
    parser.add_argument('--camera', type=int, default=2, help='相机索引 (默认 2)')
    parser.add_argument('--image', type=str, help='使用静态图片代替相机')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--color', default='blue', choices=tuple(NAME_TO_ID.keys()),
                        help='初始调试颜色 (默认 blue)')
    args = parser.parse_args(argv)

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            print(f'无法读取图片: {args.image}', file=sys.stderr)
            sys.exit(1)
        cap = None
    else:
        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            print(f'无法打开相机 {args.camera}', file=sys.stderr)
            sys.exit(1)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    cv2.namedWindow(WIN_ORIG)
    cv2.namedWindow(WIN_HSV)
    cv2.namedWindow(WIN_MASK)
    cv2.namedWindow(WIN_RESULT)

    cv2.createTrackbar('H min', WIN_HSV, 0, 179, _nothing)
    cv2.createTrackbar('H max', WIN_HSV, 179, 179, _nothing)
    cv2.createTrackbar('S min', WIN_HSV, 0, 255, _nothing)
    cv2.createTrackbar('S max', WIN_HSV, 255, 255, _nothing)
    cv2.createTrackbar('V min', WIN_HSV, 0, 255, _nothing)
    cv2.createTrackbar('V max', WIN_HSV, 255, 255, _nothing)
    cv2.createTrackbar('Open ite', WIN_ORIG, 2, 10, _nothing)
    cv2.createTrackbar('Close ite', WIN_ORIG, 2, 10, _nothing)
    cv2.createTrackbar('Kernel', WIN_ORIG, 5, 21, _nothing)

    current_color = args.color
    _apply_trackbars(current_color)
    print('操作: [1-6]切换颜色  [p]打印参数  [s]保存到 agv_runtime.yaml  [ESC/q]退出')

    try:
        while True:
            if cap is not None:
                ret, frame = cap.read()
                if not ret:
                    break
            display = frame.copy()
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

            h_min = cv2.getTrackbarPos('H min', WIN_HSV)
            h_max = cv2.getTrackbarPos('H max', WIN_HSV)
            s_min = cv2.getTrackbarPos('S min', WIN_HSV)
            s_max = cv2.getTrackbarPos('S max', WIN_HSV)
            v_min = cv2.getTrackbarPos('V min', WIN_HSV)
            v_max = cv2.getTrackbarPos('V max', WIN_HSV)

            lower = np.array([h_min, s_min, v_min], dtype=np.uint8)
            upper = np.array([h_max, s_max, v_max], dtype=np.uint8)
            mask = cv2.inRange(hsv, lower, upper)

            k = max(1, cv2.getTrackbarPos('Kernel', WIN_ORIG))
            if k % 2 == 0:
                k += 1
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
            open_ite = cv2.getTrackbarPos('Open ite', WIN_ORIG)
            close_ite = cv2.getTrackbarPos('Close ite', WIN_ORIG)
            if open_ite > 0:
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=open_ite)
            if close_ite > 0:
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=close_ite)

            result = cv2.bitwise_and(frame, frame, mask=mask)
            cv2.putText(display, f'Color: {current_color}  H:{h_min}-{h_max} S:{s_min}-{s_max} V:{v_min}-{v_max}',
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            cv2.putText(display, f'Kernel:{k} Open:{open_ite} Close:{close_ite}  [1-6]Color [s]Save [p]Print',
                        (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)

            cv2.imshow(WIN_ORIG, display)
            cv2.imshow(WIN_HSV, hsv)
            cv2.imshow(WIN_MASK, mask)
            cv2.imshow(WIN_RESULT, result)

            key = cv2.waitKey(15) & 0xFF
            if key in (27, ord('q')):
                break
            elif key in (ord('1'), ord('2'), ord('3'), ord('4'), ord('5'), ord('6')):
                current_color = COLOR_NAMES[int(chr(key))]
                _apply_trackbars(current_color)
                print(f'切换到颜色: {current_color}')
            elif key == ord('p'):
                print(f'{current_color}: [[[{h_min}, {s_min}, {v_min}], [{h_max}, {s_max}, {v_max}]]]')
                print(f'morph: {{open: {open_ite}, close: {close_ite}, kernel: {k}}}')
            elif key == ord('s'):
                saved = save_color_to_runtime_config(
                    current_color, lower, upper, open_ite, close_ite, k)
                print(f'已保存 {current_color} HSV 参数到 {saved}')
    finally:
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
