"""Shared camera helpers used by standalone task entry points."""
import os
import sys
import time

import cv2

INT16_MIN = -32768
INT16_MAX = 32767
RESOLUTION = (320, 240)


def clamp_int16(v):
    return max(INT16_MIN, min(INT16_MAX, int(round(v))))


def list_video_indices():
    """列出当前 /dev/video* 的索引 (升序)"""
    idxs = []
    try:
        for name in os.listdir('/sys/class/video4linux'):
            if name.startswith('video'):
                idxs.append(int(name[len('video'):]))
    except OSError:
        pass
    return sorted(idxs)


def _is_integrated(idx):
    """该 video 节点是否内置摄像头 (Integrated)"""
    try:
        with open(f'/sys/class/video4linux/video{idx}/name') as f:
            return 'integrated' in f.read().lower()
    except OSError:
        return False


def find_usb_camera_indices():
    """从 /dev/v4l/by-id 找 USB 摄像头采集节点 (video-index0) 的索引"""
    idxs = []
    try:
        entries = os.listdir('/dev/v4l/by-id')
    except OSError:
        return idxs
    for name in sorted(entries):
        if name.startswith('usb') and name.endswith('-video-index0'):
            try:
                target = os.readlink(os.path.join('/dev/v4l/by-id', name))
                idxs.append(int(os.path.basename(target)[len('video'):]))
            except Exception:
                continue
    return idxs


def set_camera_resolution(cap, w=640, h=480):
    """
    把摄像头设成指定分辨率 (默认 640x480, 由 RESOLUTION 传入实际值)。

    很多 USB 相机只有 MJPEG 才支持较高分辨率, 先指定 MJPG 格式再设宽高,
    等驱动生效后返回实际分辨率。

    :return: (实际w, 实际h)
    """
    try:
        cap.set(cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
    except Exception:
        pass
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    time.sleep(0.3)

    rw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or w
    rh = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or h
    return rw, rh


def open_camera(preferred=None):
    """
    自动打开能真正出图的摄像头 (Linux V4L2)。

    候选顺序: 指定索引 -> 外接USB摄像头 -> 内置摄像头 -> 其余 /dev/video*。
    每个候选都做 VideoCapture + 真正 read 一帧验证
    (有些节点能 open 但取不到帧, 如 metadata 子设备, 直接跳过)。

    :param preferred: 用户指定的首选索引 (可 None)
    :return: (cap, used_index) 或 (None, -1)
    """
    if sys.platform.startswith('win'):
        for idx in (([preferred] if preferred is not None else []) + [1, 0]):
            cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
            if cap.isOpened():
                return cap, idx
        return None, -1

    usb_idxs = find_usb_camera_indices()
    external = [i for i in usb_idxs if not _is_integrated(i)]
    builtin = [i for i in usb_idxs if _is_integrated(i)]
    others = [i for i in list_video_indices()
              if i not in usb_idxs and i != preferred]

    candidates = []
    for idx in ([preferred] if preferred is not None else []) \
            + external + builtin + others:
        if idx not in candidates:
            candidates.append(idx)

    for idx in candidates:
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if not cap.isOpened():
            print(f'  - /dev/video{idx}: 无法打开')
            continue

        cap.set(cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
        set_camera_resolution(cap, *RESOLUTION)

        # 真正取一帧验证 (metadata 子设备能 open 但取不到帧)
        got = False
        for _ in range(3):
            ok, frame = cap.read()
            if ok and frame is not None and frame.size > 0:
                got = True
                break
        if got:
            print(f'  - /dev/video{idx}: ✅ 可用')
            return cap, idx

        cap.release()
        print(f'  - /dev/video{idx}: 能打开但取不到帧, 跳过')

    return None, -1

